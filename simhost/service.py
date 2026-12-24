"""独立用户会话常驻宿主。仅提供本机命名管道，SSH 不转发 Kit 调试口。"""

import hashlib
import logging
from logging.handlers import RotatingFileHandler
import multiprocessing
from multiprocessing.connection import Listener
import os
import secrets
import threading

from simctl.protocol import Fault, MAX_IMAGE, encode, new_id, success, validate
from .broker import Broker
from .ipc import ARTIFACTS, ENDPOINT, STATE, receive, send
from .live import stream


def _artifact(broker, req):
    """只允许读取本控制方已完成请求所引用的截图，拒绝用户路径和目录穿越。"""
    ident = req["args"]["id"]
    ans = broker.db.lookup(ident, req["client_id"])
    info = (ans or {}).get("result", {}).get("image")
    # 动作完成但未通过入杯门槛时，也应能按原请求领取这次失败的末帧。
    if ans and not info and ans.get("error", {}).get("code") == "VERIFICATION_FAILED":
        info = ans["error"].get("evidence", {}).get("image")
    if not info or info.get("artifact_id") != ident:
        raise Fault("NO_ARTIFACT", "没有可领取的截图")
    path = ARTIFACTS / (ident + ".png")
    try:
        with path.open("rb") as f:
            data = f.read(MAX_IMAGE + 1)
    except OSError as exc:
        raise Fault("NO_ARTIFACT", "截图文件已缺失") from exc
    if (len(data) > MAX_IMAGE or hashlib.sha256(data).hexdigest() != info["sha256"]
            or len(data) != info["size"]):
        raise Fault("ARTIFACT_CHANGED", "截图摘要不一致")
    return info, data


def handle(broker, conn):
    token = None
    rid = None
    with conn:
        try:
            message = receive(conn)
            if message.get("kind") == "worker":
                token = new_id()
                iid = broker.register(message, token)
                send(conn, {"instance_id": iid})
                while not broker.stopping.is_set():
                    if not conn.poll(6):
                        return
                    packet = receive(conn)
                    # 在进入调度锁前读完媒体包。即便偶发断帧，也不让查询和暂停困在锁里。
                    data = conn.recv_bytes(MAX_IMAGE) if packet.get("frame") else None
                    send(conn, broker.pulse(token, packet, data))
                return
            req = validate(message)
            rid = req["request_id"]
            if req["op"] == "stream":
                stream(broker, conn, req)
                return
            if req["op"] == "artifact.get":
                info, data = _artifact(broker, req)
                send(conn, success(rid, **info))
                conn.send_bytes(data)
                return
            send(conn, broker.dispatch(req))
        except (OSError, EOFError):
            # 客户端离开不代表动作取消，结果仍由请求表保存。
            pass
        except Fault as exc:
            try:
                send(conn, exc.result(rid))
            except OSError:
                pass
        except Exception:
            logging.exception("request %s", rid)
            try:
                send(conn, Fault("INTERNAL", "服务处理异常，请查询服务日志").result(rid))
            except OSError:
                pass
        finally:
            if token is not None:
                broker.detach(token)


def _accept(listener, broker):
    while not broker.stopping.is_set():
        try:
            pipe = listener.accept()
        except (OSError, EOFError, multiprocessing.AuthenticationError):
            if broker.stopping.is_set():
                return
            logging.warning("pipe connection rejected")
            continue
        threading.Thread(target=handle, args=(broker, pipe), daemon=True).start()


def serve():
    """独占服务锁。意外退出后由操作系统释放，不依赖旧 PID 文件来判定是否可启动。"""
    import msvcrt

    STATE.mkdir(parents=True, exist_ok=True)
    ARTIFACTS.mkdir(exist_ok=True)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s",
                        handlers=[RotatingFileHandler(STATE / "service.log", maxBytes=2_000_000,
                                                      backupCount=2, encoding="utf-8")])
    with (STATE / "service.lock").open("a+b") as lock:
        lock.seek(0)
        try:
            msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
        except OSError:
            return
        try:
            broker = Broker()
            pipe = r"\\.\pipe\SimCtl-" + new_id()
            key = secrets.token_bytes(32)
            with Listener(pipe, family="AF_PIPE", authkey=key) as listener:
                temp = ENDPOINT.with_suffix(".tmp")
                temp.write_bytes(encode({"pid": os.getpid(), "pipe": pipe, "auth": key.hex()}))
                os.replace(temp, ENDPOINT)
                logging.info("service started pid=%s release=%s", os.getpid(), os.environ["SIMCTL_RELEASE"])
                thread = threading.Thread(target=_accept, args=(listener, broker), daemon=True)
                thread.start()
                while not broker.stopping.wait(0.2):
                    if not thread.is_alive():
                        raise RuntimeError("命名管道监听已结束")
                    broker.monitor()
                # 让负责 stop 请求的线程有机会先把回执交给管道客户端。
                threading.Event().wait(0.25)
        except Exception:
            logging.exception("service terminated abnormally")
        finally:
            ENDPOINT.unlink(missing_ok=True)
            logging.info("service stopped")
    return True
