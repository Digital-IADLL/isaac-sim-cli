"""仅登录用户可读的端点文件和一次性进程密钥。管道上只收发有长度上限的 JSON 字节。"""

import os
from pathlib import Path
from multiprocessing.connection import Client

from simctl.protocol import Fault, MAX_RESULT, decode, encode


HOME = Path(os.environ.get("SIMCTL_HOST_DIR", r"C:\SimCtl"))
STATE = HOME / "state"
ENDPOINT = STATE / "endpoint.json"
ARTIFACTS = STATE / "artifacts"


def connect():
    try:
        info = decode(ENDPOINT.read_bytes())
        return Client(info["pipe"], family="AF_PIPE", authkey=bytes.fromhex(info["auth"]))
    except (OSError, KeyError, ValueError) as exc:
        raise Fault("SERVICE_OFFLINE", "未连接到服务，请执行 simctl service start") from exc


def send(conn, value):
    conn.send_bytes(encode(value))


def receive(conn, limit=MAX_RESULT):
    return decode(conn.recv_bytes(limit), limit)
