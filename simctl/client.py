"""智能体与命令行共用的 Python 客户端，无本地仿真依赖。"""

import hashlib
import os
from pathlib import Path
import tempfile
import time

from .protocol import STARTS, TASKS, Fault, new_id, request, valid_id
from .transport import Transport


def _client_identity():
    """为同一控制机上的独立 CLI 调用保留标识，不使用用户名或主机名。"""
    root = Path(os.environ.get("LOCALAPPDATA", Path.home())) / "SimCtl"
    root.mkdir(parents=True, exist_ok=True)
    path = root / "client-id"
    if not path.exists():
        try:
            with path.open("x", encoding="ascii") as f:
                f.write(new_id())
        except FileExistsError:
            pass
    value = path.read_text("ascii").strip()
    if not valid_id(value):
        raise Fault("BAD_CLIENT_ID", "本机控制方编号损坏，请检查 SimCtl/client-id")
    return value


def save_exclusive(output, data, sha256):
    """截图经长度和摘要校验后落地。重试可复用原图，不能覆盖用户的其他文件。"""
    dest = Path(output).resolve()
    if hashlib.sha256(data).hexdigest() != sha256 or not data.startswith(b"\x89PNG\r\n\x1a\n"):
        raise Fault("CORRUPT_IMAGE", "文件摘要或图像格式不匹配")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as path:
        file = Path(path) / "download"
        file.write_bytes(data)
        try:
            os.link(file, dest)
        except FileExistsError:
            if not dest.is_file() or hashlib.sha256(dest.read_bytes()).hexdigest() != sha256:
                raise Fault("EXISTS", "本机同名文件内容不同，已保留原文件", path=str(dest))
    return str(dest)


class Client:
    """call 返回完整 JSON 回执。超时后保留 request_id，使用 request.get 恢复结果。"""

    def __init__(self, target="isaac-lan", client_id=None, transport=None):
        self.transport = transport if transport is not None else Transport(target)
        self.client_id = _client_identity() if client_id is None else client_id

    def call(self, op, args=None, *, request_id=None, guard=None, wait=0, out=None, download=True):
        req = request(op, args if args is not None else {}, self.client_id, request_id, guard)
        rid = req["request_id"]
        try:
            if op == "stream":
                raise Fault("USE_FRAMES", "连续订阅请使用 Client.frames()")
            timeout = 85 if op in TASKS or op in {"model.solve", "model.check", "solve.qp", "robot.plan", "robot.plan7", "robot.refine", "robot.replan"} else 25
            answer, _ = self.transport.call(req, timeout=timeout)
            if wait and answer["ok"]:
                answer = self._wait(req, answer, wait)
            # 显式查回的终态只代表该动作发生时的现场。内部等待轮询不改变原始动作的语义。
            if (op == "request.get" and answer.get("request_id") == req["args"]["id"]
                    and answer.get("result", {}).get("state") != "pending"):
                answer["retrieved"] = True
            if not answer["ok"]:
                return answer
            info = answer.get("result", {}).get("image")
            if info and download:
                dest = out or Path(".out") / (info["artifact_id"] + ".png")
                try:
                    info["local_path"] = self.fetch(info, dest)
                except (Fault, OSError) as exc:
                    answer["download_error"] = {"message": str(exc), "artifact_id": info["artifact_id"]}
            return answer
        except Fault as exc:
            return exc.result(rid)

    def fetch(self, info, dest):
        req = request("artifact.get", {"id": info["artifact_id"]}, self.client_id)
        ans, blob = self.transport.call(req)
        if not ans["ok"]:
            raise Fault(ans["error"]["code"], ans["error"]["message"])
        if len(blob) != info["size"] or ans["result"]["sha256"] != info["sha256"]:
            raise Fault("CORRUPT_IMAGE", "下载的图像与原请求不符")
        return save_exclusive(dest, blob, info["sha256"])

    def _wait(self, req, answer, wait):
        """重连只轮询已登记操作或已分配的实例，绝不重发原动作。"""
        end = time.monotonic() + wait
        session_op = req["op"] in STARTS or req["op"] == "session.close"
        original = answer
        while answer["ok"]:
            result = answer["result"]
            state = result.get("state")
            if session_op and state != "pending":
                if req["op"] in STARTS:
                    if result.get("instance_id") != original["result"].get("instance_id"):
                        raise Fault("INSTANCE_CHANGED", "等待期间目标实例变化，请重新观察")
                    if state == "ready":
                        break
                    if state in {"exited", "error", "bridge_missing", "incompatible"}:
                        raise Fault("START_FAILED", "仿真启动未就绪", observed=result)
                elif result.get("instance_id") != original["result"].get("instance_id"):
                    raise Fault("INSTANCE_CHANGED", "关闭期间实例已更换，请核对原始回执")
                elif state == "exited":
                    break
                poll = request("status", {}, self.client_id)
            elif state == "pending":
                poll = request("request.get", {"id": answer["request_id"]}, self.client_id)
            else:
                break
            remaining = end - time.monotonic()
            if remaining <= 0:
                raise Fault("WAIT_TIMEOUT", "停止等待，远端任务未被取消", last_state=state,
                            operation_id=original["request_id"])
            time.sleep(min(1.5 if session_op else 0.25, remaining))
            try:
                # 着色器初次编译可能使一条 SSH 查询超时。只在用户给的等待预算内重查同一实例或原编号。
                polled, _ = self.transport.call(poll, timeout=min(12, max(2, remaining)))
            except Fault as exc:
                if exc.code not in ("TRANSPORT_TIMEOUT", "SSH_FAILED", "CONNECTION_LOST"):
                    raise
                continue
            if polled.get("error", {}).get("code") == "CONNECTION_LOST" and polled.get("request_id") == poll["request_id"]:
                continue
            answer = polled
        if session_op and answer["ok"]:
            answer["request_id"] = original["request_id"]
            if "reused" in original["result"]:
                answer["result"]["reused"] = original["result"]["reused"]
            if original.get("replayed"):
                answer["replayed"] = True
        return answer

    def frames(self, seconds=10, fps=5, *, request_id=None, guard=None):
        """逐帧迭代 (元数据, JPEG 字节)，便于智能体在视频结束前取样。"""
        req = request("stream", {"seconds": seconds, "fps": fps}, self.client_id, request_id, guard)
        return self.transport.frames(req)
