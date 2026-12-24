"""每个 SSH 会话只做一次受限转发。只在 service start 时请求登录桌面启动宿主。"""

from pathlib import Path
import subprocess
import sys
import time

from simctl.protocol import Fault, MAX_IMAGE, MAX_REQUEST, decode, encode, success, validate
from .instance import diagnostics
from .ipc import ENDPOINT, connect, receive, send


def write(result, blob=b""):
    target = sys.stdout.buffer
    target.write(encode(result) + b"\n")
    if blob:
        target.write(blob)
    target.flush()


def _online():
    if ENDPOINT.is_file():
        try:
            with connect():
                return True
        except Fault:
            return False
    return False


def start(req):
    if _online():
        return success(req["request_id"], service="online", reused=True)
    script = Path(__file__).resolve().parents[1] / "scripts" / "start-desktop.ps1"
    # 固定随包脚本只负责将进程放入交互桌面。命令行不拼入请求中的任何字符串。
    proc = subprocess.run(["powershell.exe", "-NoLogo", "-NonInteractive", "-NoProfile",
                           "-Command", script.read_text(encoding="utf-8")],
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=15)
    if b"NO_DESKTOP" in proc.stdout:
        raise Fault("NO_DESKTOP", "远端需有同一用户登录的桌面")
    if proc.returncode:
        raise Fault("DESKTOP_START_FAILED", "未能在用户会话启动服务", exit_code=proc.returncode)
    for _ in range(50):
        if _online():
            return success(req["request_id"], service="online", reused=False)
        time.sleep(0.1)
    raise Fault("SERVICE_START_FAILED", "启动超时，请检查 state/service.log")


def main(mode):
    rid = None
    try:
        req = validate(decode(sys.stdin.buffer.readline(MAX_REQUEST + 2).strip(), MAX_REQUEST))
        rid = req["request_id"]
        op = req["op"]
        if mode == "start" and op == "service.start":
            write(start(req))
            return
        if mode != "relay" or op == "service.start":
            raise Fault("BAD_OPERATION", "入口与请求不一致")
        try:
            conn = connect()
        except Fault:
            if op == "doctor":
                write(success(rid, service="offline", state="unavailable", host=diagnostics()))
                return
            raise
        with conn:
            send(conn, req)
            while True:
                ans = receive(conn)
                if not ans.get("ok"):
                    write(ans)
                    return
                stream_frame = op == "stream" and ans["result"].get("state") != "end"
                data = conn.recv_bytes(MAX_IMAGE) if stream_frame or op == "artifact.get" else b""
                write(ans, data)
                if not stream_frame:
                    return
    except Fault as exc:
        write(exc.result(rid))
    except (OSError, EOFError, subprocess.TimeoutExpired):
        write(Fault("CONNECTION_LOST", "服务连接中断，按请求编号查询执行结果").result(rid))
