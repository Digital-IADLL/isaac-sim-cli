"""在执行前持久写入请求。服务中断时不猜测动作是否生效。"""

from contextlib import closing
from pathlib import Path
import sqlite3
from threading import RLock
import time

from simctl.protocol import Fault, decode, encode, intent, success


class Journal:
    def __init__(self, path: Path):
        self.path = path
        self.lock = RLock()
        with closing(self._connect()) as db, db:
            db.execute("""CREATE TABLE IF NOT EXISTS requests
                (id TEXT PRIMARY KEY, owner TEXT NOT NULL, digest TEXT NOT NULL,
                 operation TEXT NOT NULL, started REAL, reply BLOB)""")
            db.execute("""CREATE TABLE IF NOT EXISTS events
                (seq INTEGER PRIMARY KEY AUTOINCREMENT, recorded_ns INTEGER NOT NULL, data BLOB NOT NULL)""")
            # 进程可能在物理动作之后、写回之前崩溃，必须保留这条记录。
            for rid, op in db.execute("SELECT id, operation FROM requests WHERE reply IS NULL").fetchall():
                ans = Fault("RESULT_UNKNOWN", "服务曾重启，请核对现场，禁止自动重放").result(rid)
                db.execute("UPDATE requests SET reply=? WHERE id=?", (encode(ans), rid))
                self._append(db, "host", "failed", op=op, request_id=rid, code="RESULT_UNKNOWN")

    def _connect(self):
        return sqlite3.connect(self.path, timeout=5)

    @staticmethod
    def _append(db, source, event, **fields):
        # 只保存稀疏事件。图像、系数矩阵、逐步原始值和鉴权材料都不写入事件表。
        payload = encode(dict(source=source, event=event, **fields))
        db.execute("INSERT INTO events(recorded_ns,data) VALUES (?,?)", (time.time_ns(), payload))

    def record(self, source, event, **fields):
        with self.lock, closing(self._connect()) as db, db:
            self._append(db, source, event, **fields)

    def events(self, after, limit):
        """按服务器分配的序号续读，用游标判断遗漏，避免依赖跨机时钟。"""
        with self.lock, closing(self._connect()) as db:
            rows = db.execute("SELECT seq,recorded_ns,data FROM events WHERE seq>? ORDER BY seq LIMIT ?",
                              (after, limit + 1)).fetchall()
            end = db.execute("SELECT COALESCE(MAX(seq),0) FROM events").fetchone()[0]
        items = [dict(decode(row), sequence=seq, recorded_ns=ts) for seq, ts, row in rows[:limit]]
        gap = after > end or any(item["sequence"] != after + i for i, item in enumerate(items, 1))
        return dict(events=items, cursor=items[-1]["sequence"] if items else after, latest=end,
                    more=len(rows) > limit, gap=gap)

    def lookup(self, rid, owner, req=None):
        with self.lock, closing(self._connect()) as db:
            row = db.execute("SELECT owner, digest, operation, reply FROM requests WHERE id=?",
                             (rid,)).fetchone()
            if not row:
                return None
            if row[0] != owner or (req is not None and row[1] != intent(req)):
                raise Fault("ID_CONFLICT", "编号已用于其他请求或控制方，未再次执行")
            if row[3] is None:
                ans = success(rid, state="pending", op=row[2])
            else:
                ans = decode(row[3])
            if req is not None:
                ans["replayed"] = True
            return ans

    def begin(self, req):
        """并发重复提交只允许首次进入队列，其他调用返回同一结果或等待状态。"""
        with self.lock:
            existing = self.lookup(req["request_id"], req["client_id"], req)
            if existing is not None:
                return existing
            with closing(self._connect()) as db, db:
                db.execute("INSERT INTO requests VALUES (?,?,?,?,?,NULL)",
                           (req["request_id"], req["client_id"], intent(req), req["op"], time.time()))
                self._append(db, "host", "accepted", request_id=req["request_id"], op=req["op"])
        return None

    def finish(self, reply):
        with self.lock, closing(self._connect()) as db, db:
            # 首个终态不可覆盖，迟到的旧实例回执不会复活已撤销的任务。
            rid = reply["request_id"]
            updated = db.execute("UPDATE requests SET reply=? WHERE id=? AND reply IS NULL",
                                 (encode(reply), rid)).rowcount
            if updated:
                op = db.execute("SELECT operation FROM requests WHERE id=?", (rid,)).fetchone()[0]
                result, error = reply.get("result", {}), reply.get("error", {})
                fields = {k: result[k] for k in ("instance_id", "epoch", "revision", "physics_step", "plan_id")
                          if k in result}
                if "verification" in result:
                    fields["verdict"] = result["verification"]["verdict"]
                if "solution" in result:
                    fields["solver_status"] = result["solution"]["status"]
                if error:
                    fields["code"] = error["code"]
                self._append(db, "host", "completed" if reply["ok"] else "failed", request_id=rid,
                             op=op, **fields)
            return bool(updated)
