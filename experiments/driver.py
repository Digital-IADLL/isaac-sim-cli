"""面向本机智能体的实验编排器。每步重新观察远端，任何复位、改道和复验都须通过服务的状态机。"""

from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from pathlib import Path
import threading
import time

from simctl import __version__
from simctl.media import capture
from simctl.protocol import Fault, new_id, request, valid_id

from . import WORKFLOW_ID, archive, workflow_id
from .review import publish
from .catalog import contract
from .proposals import challenge


def result(answer):
    if not answer["ok"]:
        error = answer["error"]
        raise Fault(error["code"], error["message"], operation_id=answer.get("request_id"),
                    field=error.get("field"), detail=error.get("detail"))
    return answer["result"]


def guard(host, *, moving=False):
    v = host["view"]
    g = dict(instance_id=host["instance_id"], lease=host["control"]["lease"], epoch=v["epoch"], revision=v["revision"])
    if host.get("study"):
        g["study_id"] = host["study"]["id"]
    if not moving:
        g["physics_step"] = v["physics_step"]
    return g


@contextmanager
def recording(client, directory, host, enabled):
    """第一帧之前不移动。订阅和执行彼此独立，记录结束只关闭本次视频连接。"""
    if not enabled:
        yield
        return
    source = guard(host, moving=True)
    stream = request("stream", dict(seconds=300, fps=6), client.client_id, guard=source)
    stop, ready = threading.Event(), threading.Event()
    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(capture, client, stream, directory, True, False, stop=stop, ready=ready)
        try:
            until = time.monotonic()+18
            while not ready.wait(.1) and not future.done() and time.monotonic() < until:
                pass
            if future.done():
                future.result()
            if not ready.is_set():
                raise Fault("NO_FRAME", "未收到录像首帧，未执行确认")
            yield
        finally:
            stop.set()
            summary = result(future.result())
            archive.write(directory/"media.json", {k: summary[k] for k in
                          ("instance_id", "frames", "skipped_local", "received_fps", "first_frame_wait_s")})


class Runner:
    def __init__(self, client, root, meta):
        self.client = client
        self.root = Path(root).resolve()
        self.meta = meta
        self.cfg = meta["policy"]["settings"]

    @classmethod
    def begin(cls, client, root, cfg, iid, rid=None, expected=None):
        """只在调用方点名的、已暂停的专用初态开新运行，不为后台实验更换或复位当前前台。"""
        rid = rid or new_id()
        if not valid_id(rid) or not valid_id(iid):
            raise Fault("BAD_ID", "请用 --if-instance 指定专用的受管实例")
        policy = contract(cfg)
        host = result(client.call("doctor"))
        if host.get("instance_id") != iid or host["state"] != "ready" or not host.get("view"):
            raise Fault("STALE_STATE", "目标实例尚未就绪或实例编号已改变")
        if (host.get("version") != __version__ or host.get("workflow_sha256") != WORKFLOW_ID
                or workflow_id() != WORKFLOW_ID):
            raise Fault("WORKFLOW_CHANGED", "服务与本机的实验版本不一致，请核对部署包")
        if host.get("study") or host["pending"] or host["view"].get("preview_id") or host["view"].get("manual"):
            raise Fault("BUSY", "有实验、预览、在途操作或人工接管，保留原现场")
        if not host["capabilities"].get("loaded_dynamic" if cfg["task"] == "relay" else policy["rule"]["scene"]):
            raise Fault("MISSING_CAPABILITY", "主机当前没有对应任务能力，先检查 doctor")
        from validation.study import compare_start
        compare_start(host["view"], host["view"])
        if cfg["video"] and not host["view"].get("viewport"):
            raise Fault("NO_VIEWPORT", "当前实例不能录制视频，请使用可渲染实例或去掉 --video")
        g = guard(host)
        if expected and any(g.get(k) != v for k, v in expected.items()):
            raise Fault("STALE_STATE", "指定的起点或授权已过期")
        if host["control"]["held"] and not host["control"]["mine"]:
            raise Fault("CONTROL_TAKEN", "请等待控制者交还")
        root = Path(root).resolve()
        try:
            root.mkdir(parents=True)
        except FileExistsError as exc:
            raise Fault("EXISTS", "运行目录已存在，请另选新目录") from exc
        archive.require_space(root, cfg["video"])
        meta = dict(id=rid, owner=archive.identity(client), policy=policy, instance_id=iid, session_id=host["session_id"],
                    release=host["release"], display=host.get("display"), version=__version__, build=host["host"]["build"],
                    host_mode=host.get("host_mode"), workflow_sha256=WORKFLOW_ID, created_ns=time.time_ns())
        with archive.writer(root):
            archive.write(root/"doctor.json", host)
            claimed = result(archive.transact(client, root/"claim", "control.claim", {}, g))
            meta["lease"] = claimed["control"]["lease"]
            archive.write(root/"run.json", meta)
            opened = result(archive.transact(client, root/"open", "experiment.open", {"settings": cfg},
                                            guard(claimed), rid=rid))
            if opened["policy"] != policy:
                raise Fault("RULE_CHANGED", "服务端验收规则与本机不符，禁止执行")
            return cls(client, root, meta).advance()

    @classmethod
    def attach(cls, client, root):
        root = Path(root).resolve()
        meta = archive.connect(root, client)
        if contract(meta["policy"]["settings"]) != meta["policy"]:
            raise Fault("RULE_CHANGED", "冻结的规则已经变化")
        return cls(client, root, meta)

    def state(self):
        h = result(self.client.call("status"))
        meta = self.meta
        if (h["state"] != "ready" or any(h.get(k) != meta[k] for k in ("instance_id", "session_id", "release"))
                or not h["control"]["mine"] or h["control"]["lease"] != meta["lease"] or h["view"]["manual"]):
            raise Fault("STALE_STATE", "实例、控制代次或操作人已改变，不再推进")
        study = h.get("study") or {}
        if study.get("id") != meta["id"] or study.get("policy_sha256") != meta["policy"]["sha256"]:
            raise Fault("STUDY_UNKNOWN", "实验编号或冻结规则不匹配")
        return h

    def _call(self, path, op, args, h, **opts):
        return result(archive.transact(self.client, path, op, args, guard(h), **opts))

    def _motion(self, h, folder, leg):
        job = h["study"]
        moving_post = job["task"] == "relay" and leg == 2
        path = folder/f"action-{leg}"
        plan = job["plan_id"]
        if plan != h["view"].get("preview_id") or not plan:
            raise Fault("PLAN_INVALID", "预览已失效，禁止自动补确认")
        # 先保存授权来源，再写确认意图。协作模式每一个新编号都要重新等待。
        approval = folder/f"approval-{leg}.json"
        intent = {"plan_id": plan, "mode": job["mode"], "guard": guard(h)}
        if approval.exists():
            # 首帧到达前断线可以在同一现场重试。已有动作意图时只允许查回，绝不再次启动动作。
            original = archive.load(approval)
            if path.with_suffix(".intent.json").exists() or any(original.get(k) != v for k, v in intent.items()):
                raise Fault("INTENT_CONFLICT", "已有确认意图或授权不匹配，须先找回原请求")
        else:
            archive.write(approval, {**intent, "approved_ns": time.time_ns()})
        with recording(self.client, folder/f"video-{leg}", h, self.cfg["video"]):
            with ThreadPoolExecutor(max_workers=1) as pool:
                future = pool.submit(archive.transact, self.client, path, "robot.confirm",
                                     {"plan_id": plan}, guard(h), wait=555 if job["task"] == "pour" else 115)
                if moving_post:
                    # 带载移动由远端逐物理步保护。此处按实时阶段注入受限挑战，不能依墙钟猜测。
                    while not future.done():
                        live = self.state()
                        v, active = live["view"], live["study"]
                        tracking, progress = v.get("tracking") or {}, v.get("progress") or {}
                        if (active["phase"] == "executing" and v.get("running_plan_id") == plan
                                and tracking.get("phase") == "carry" and progress.get("steps", 0) >= 40):
                            args = {"plan_id": plan, **challenge(job["role"])}
                            moved = archive.transact(self.client, folder/"slide", "obstacle.slide",
                                                     args, guard(live, moving=True))
                            if not moved["ok"]:
                                # 挑战失败不能以原始直达成功代替受阻复验。
                                self.client.call("sim.pause", guard=guard(live, moving=True), wait=15)
                            break
                        time.sleep(.08)
                receipt = future.result()
        payload = receipt.get("result", receipt.get("error", {}).get("evidence", {}))
        if payload.get("image"):
            self.client.fetch(payload["image"], folder/f"after-{leg}.png")

    def advance(self, confirmed=None):
        """预算可能恰好在两次通信间耗尽。只结束已停止的实验，不在出错后尝试补发动作。"""
        try:
            return self._advance(confirmed)
        except Fault as exc:
            if exc.code not in {"WALL_BUDGET", "ATTEMPT_BUDGET", "STUDY_TIMEOUT", "PAUSED", "STUDY_MISMATCH"}:
                raise
            h = self.state()
            if h["study"]["phase"] != "stopped" or h["pending"] or h["view"]["timeline"] != "paused":
                raise
            ended = self._call(self.root/"end", "experiment.end", {}, h)
            return self.seal(ended["report"])

    def _advance(self, confirmed):
        """根据远端状态只推进下一段。崩溃重连后必须显式使用 resume。"""
        while True:
            h = self.state()
            if (self.meta.get("workflow_sha256") != WORKFLOW_ID or h.get("workflow_sha256") != WORKFLOW_ID
                    or workflow_id() != WORKFLOW_ID):
                raise Fault("WORKFLOW_CHANGED", "本机程序或实验版本已改变，保留回执并停止新增动作")
            study = h["study"]
            phase, n = study["phase"], study["attempt"]
            if h["pending"] or phase in ("previewing", "executing", "resetting"):
                raise Fault("IN_PROGRESS", "原操作仍在处理，请查询原运行，不再签发动作")
            if confirmed is not None and (not valid_id(confirmed) or phase != "review" or confirmed != study["plan_id"]):
                raise Fault("PLAN_INVALID", "确认必须对应当前唯一待审计划")
            if phase == "stopped" or (phase == "assessed" and study["next"] not in ("candidate", "repeat")):
                ended = self._call(self.root/"end", "experiment.end", {}, h)
                return self.seal(ended["report"])
            if phase == "assessed":
                archive.require_space(self.root, self.cfg["video"])
                self._call(archive.trial(self.root, n+1)/"reset", "sim.reset", {}, h)
                continue
            if phase == "ready":
                path = archive.trial(self.root, n+1)
                self._call(path/"start", "experiment.next", {}, h)
                continue
            folder = archive.trial(self.root, n)
            leg = study["segment"]+1
            if phase == "modeling":
                start = archive.load(folder/"start.json")["result"]
                spec = start["proposal"]["spec"]
                solved = archive.transact(self.client, folder/"model", "model.solve",
                                          {"spec": spec, "solver": self.cfg["solver"]}, guard(h))
                result(solved)
                fresh = self.state()
                if fresh["study"]["phase"] == "stopped":
                    continue
                self._call(folder/"bind", "experiment.bind", {"model_id": solved["request_id"]}, fresh)
            elif phase == "planning":
                op, args = study["command"]
                self._call(folder/f"preview-{leg}", op, args, h)
            elif phase == "review":
                preview = archive.load(folder/f"preview-{leg}.json")["result"]
                if not study["plan_id"] or preview["plan_id"] != study["plan_id"] or h["view"]["preview_id"] != study["plan_id"]:
                    raise Fault("PLAN_INVALID", "预览编号不一致、超时或场景已改变")
                picture = folder/f"before-{leg}.png"
                if h["view"].get("viewport") and not picture.exists():
                    image = self._call(folder/f"frame-{leg}", "screenshot", {}, h)["image"]
                    self.client.fetch(image, picture)
                if self.cfg["mode"] == "collaborative" and confirmed is None:
                    return {"state": "review", "run_id": self.meta["id"], "directory": str(self.root),
                            "study": study, "plan_id": study["plan_id"], "target": preview["trajectory"]["request"],
                            "profile": preview["trajectory"]["profile"], "image_path": str(picture) if picture.exists() else None}
                self._motion(h, folder, leg)
                confirmed = None
            else:
                raise Fault("STUDY_PHASE", "未识别的实验阶段，禁止推进")

    def cancel(self, reason, plan_id=None):
        h = self.state()
        if reason == "rejected" and (h["study"]["phase"] != "review" or h["study"]["plan_id"] != plan_id):
            raise Fault("PLAN_INVALID", "驳回的计划已失效")
        g = guard(h) if reason == "rejected" else {"instance_id": h["instance_id"], "lease": h["control"]["lease"],
                                                   "study_id": self.meta["id"]}
        body = {"reason": reason}
        if reason == "rejected":
            body["plan_id"] = plan_id
        end = result(archive.transact(self.client, self.root/"cancel", "experiment.cancel", body, g))
        until = time.monotonic()+25
        while time.monotonic() < until:
            v = result(self.client.call("status"))
            if (v.get("instance_id") == self.meta["instance_id"] and not v.get("pending")
                    and v.get("view", {}).get("timeline") == "paused" and not v["view"].get("preview_id")):
                report = end["report"]
                report.update(paused_at_step=v["view"]["physics_step"])
                archive.write(self.root/"cancelled.json", report)
                return {"state": "cancelled", "report": report, "directory": str(self.root)}
            time.sleep(.15)
        raise Fault("PAUSE_UNKNOWN", "已撤销实验，未拿到原实例的暂停读数")

    def seal(self, report):
        if self.meta.get("workflow_sha256") != WORKFLOW_ID or workflow_id() != WORKFLOW_ID:
            raise Fault("WORKFLOW_CHANGED", "原始记录已保留，请用原版本在此目录恢复封存")
        return publish(self.root, report)
