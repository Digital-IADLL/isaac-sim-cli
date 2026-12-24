"""视频的单帧缓冲。慢订阅者只会漏掉中间画面，不会让仿真主线程排队。"""

import time

from simctl.protocol import Fault, MAX_IMAGE, new_id, success
from .ipc import send


def read_frame(iid, meta, data):
    """视频字节以有长度上限的二进制消息传入，不能根据远端字段拼接本机文件名。"""
    number = meta["sequence"]
    if type(number) is not int or number < 0:
        raise Fault("BAD_FRAME", "视频帧标识无效")
    if (not isinstance(data, bytes) or len(data) > MAX_IMAGE
            or not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9")):
        raise Fault("BAD_FRAME", "渲染器没有返回完整 JPEG")
    return {**meta, "instance_id": iid, "size": len(data)}, data


def stream(broker, conn, req):
    """每个连接独立等待最新帧。先登记订阅，再等待新序号，拒绝上次或上轮的缓存。"""
    rid, sub = req["request_id"], new_id()
    fps = req["args"]["fps"]
    with broker.cv:
        inst = broker.ready(req)
        if not inst.view.get("viewport"):
            raise Fault("NO_VIEWPORT", "没有可用视口")
        broker.subscribers[sub] = (inst.id, fps)
        last = inst.last_frame[0]["sequence"] if inst.last_frame else -1
    first_deadline = time.monotonic() + 12
    end = None
    due = 0.0
    try:
        while True:
            with broker.cv:
                now = time.monotonic()
                if inst is not broker.instance or inst.status(now) != "ready":
                    raise Fault("STREAM_LOST", "源实例已经失联或切换")
                if end is not None and now >= end:
                    break
                if now > first_deadline:
                    raise Fault("NO_NEW_FRAME", "未收到新画面，请检查视口状态")
                current = inst.last_frame
                if not current or current[0]["sequence"] <= last or now < due:
                    broker.cv.wait(timeout=0.05)
                    continue
                meta, data = current
                last = meta["sequence"]
                if end is None:
                    end = now + req["args"]["seconds"]
                first_deadline = now + 4
                due = now + 0.8 / fps
            # 发送图片时不持有控制锁。积压只影响该订阅，服务端仅保存最后一帧。
            send(conn, success(rid, **meta))
            conn.send_bytes(data)
        send(conn, success(rid, state="end"))
    finally:
        with broker.cv:
            broker.subscribers.pop(sub, None)
