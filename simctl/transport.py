"""通过用户已校验的 SSH 别名调用固定远端入口。业务输入一律放 stdin。"""

import os
from pathlib import Path
import re
import subprocess
import threading

from .protocol import Fault, MAX_IMAGE, MAX_RESULT, decode, encode


ENTRY = r"C:\SimCtl\runtime\python.exe -I -B -X utf8 C:\SimCtl\entry.py"
OPTIONS = ["-T", "-o", "BatchMode=yes", "-o", "ConnectionAttempts=1", "-o", "ConnectTimeout=8",
           "-o", "StrictHostKeyChecking=yes", "-o", "UpdateHostKeys=no", "-o", "ClearAllForwardings=yes",
           "-o", "ForwardAgent=no", "-o", "PermitLocalCommand=no", "-o", "IdentityAgent=none",
           "-o", "PreferredAuthentications=publickey"]


def host_name(target):
    if not isinstance(target, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]{0,127}", target):
        raise Fault("BAD_TARGET", "请使用 SSH 配置中的主机别名，不可附加命令或选项")
    return target


def ssh_command(target, command):
    ssh = "ssh"
    if os.name == "nt":
        ssh = str(Path(os.environ["SystemRoot"]) / "System32" / "OpenSSH" / "ssh.exe")
    return [ssh, *OPTIONS, host_name(target), command]


def _connect_error(rc):
    if rc == 255:
        return Fault("SSH_FAILED", "无法完成 SSH 连接，请检查网络、主机密钥和登录权限")
    return Fault("ENTRY_FAILED", "远端入口未正常响应，请核对部署版本和服务日志", exit_code=rc)


def foreground(target, rid):
    """为没有 explorer 登录桌面的主机保留一条 SSH 服务连接。停机前先关闭专用实例。"""
    from .protocol import success
    try:
        # 命令固定在受控入口。前台服务不接收 stdin 指令，也不需要额外的系统服务或开机项。
        proc = subprocess.run(ssh_command(target, ENTRY+" serve-headless"), stdin=subprocess.DEVNULL,
                              stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    except OSError as exc:
        raise Fault("SSH_MISSING", "无法启动宿主连接") from exc
    if proc.returncode:
        raise _connect_error(proc.returncode)
    return success(rid, service="host_connection_closed", state="closed")


class Transport:
    """短请求、文件和实时帧使用独立 SSH 连接，视频拥塞不会占住控制命令。"""

    def __init__(self, target):
        self.target = host_name(target)

    def call(self, req, timeout=15):
        entry = "start" if req["op"] == "service.start" else "relay"
        try:
            proc = subprocess.run(ssh_command(self.target, ENTRY + " " + entry),
                                  input=encode(req) + b"\n", stdout=subprocess.PIPE,
                                  stderr=subprocess.PIPE, timeout=timeout)
        except subprocess.TimeoutExpired as exc:
            raise Fault("TRANSPORT_TIMEOUT", "本机等待超时，先用 request get 核对原请求",
                        result_unknown=True) from exc
        except OSError as exc:
            raise Fault("SSH_MISSING", "未能启动本机 OpenSSH 客户端") from exc
        if proc.returncode:
            raise _connect_error(proc.returncode)
        header, sep, blob = proc.stdout.partition(b"\n")
        if not sep:
            raise Fault("BAD_RESPONSE", "远端没有返回完整的消息头")
        ans = decode(header)
        if ans.get("protocol") != req["protocol"] or type(ans.get("ok")) is not bool:
            raise Fault("BAD_RESPONSE", "远端协议版本或回应类型不匹配")
        expected = req["args"]["id"] if req["op"] == "request.get" else req["request_id"]
        if ans.get("request_id") not in {expected, req["request_id"]}:
            raise Fault("BAD_RESPONSE", "响应请求编号不匹配")
        if len(blob) > MAX_IMAGE or (blob and req["op"] != "artifact.get"):
            raise Fault("BAD_RESPONSE", "响应附带未知或超限的二进制数据")
        return ans, blob

    @staticmethod
    def _read_frame(proc, req):
        """按消息头声明的长度读取并校验一个 JPEG，结束消息没有图像。"""
        line = proc.stdout.readline(MAX_RESULT + 1)
        if not line:
            raise Fault("STREAM_LOST", "视频连接提前结束，仍可单独查询仿真状态")
        packet = decode(line)
        if packet.get("request_id") != req["request_id"] or packet.get("protocol") != req["protocol"]:
            raise Fault("BAD_RESPONSE", "视频响应与订阅不匹配")
        if not packet.get("ok"):
            raise Fault(packet["error"]["code"], packet["error"]["message"])
        meta = packet["result"]
        if meta.get("state") == "end":
            return None
        n = meta.get("size")
        if type(n) is not int or not 0 < n <= MAX_IMAGE:
            raise Fault("BAD_FRAME", "视频帧长度异常")
        frame = proc.stdout.read(n)
        if len(frame) != n or not frame.startswith(b"\xff\xd8") or not frame.endswith(b"\xff\xd9"):
            raise Fault("BAD_FRAME", "收到不完整的 JPEG 帧")
        return meta, frame

    def frames(self, req):
        """持续排空 SSH 管道，消费端始终取最近帧。主动退订只结束本地这一条连接。"""
        args = ssh_command(self.target, ENTRY + " relay")
        with subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=subprocess.DEVNULL) as proc:
            cv = threading.Condition()
            latest = error = None
            skipped = 0
            done = False

            def receive():
                nonlocal latest, skipped, error, done
                try:
                    while True:
                        result = self._read_frame(proc, req)
                        if result is None:
                            break
                        with cv:
                            if latest is not None:
                                skipped += 1
                            latest = result
                            cv.notify_all()
                except Fault as exc:
                    error = exc
                except (OSError, KeyError, TypeError, ValueError):
                    error = Fault("STREAM_LOST", "无法继续获取视口帧")
                finally:
                    with cv:
                        done = True
                        cv.notify_all()

            watchdog = threading.Timer(req["args"]["seconds"] + 20, proc.kill)
            watchdog.daemon = True
            reader = threading.Thread(target=receive, name="simctl-latest", daemon=True)
            watchdog.start()
            try:
                proc.stdin.write(encode(req) + b"\n")
                proc.stdin.close()
                reader.start()
                while True:
                    with cv:
                        cv.wait_for(lambda: done or latest is not None)
                        if latest is None:
                            if error:
                                raise error
                            return
                        (meta, frame), missed = latest, skipped
                        latest, skipped = None, 0
                    yield {**meta, "skipped_local": missed}, frame
            finally:
                watchdog.cancel()
                if proc.poll() is None:
                    proc.terminate()
                if reader.ident is not None:
                    reader.join(timeout=3)
