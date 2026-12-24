"""后台线程只处理字节和队列。主线程通过不可变快照交接数据，绝不在线程里访问 USD。"""

import os
from queue import Empty, SimpleQueue
import threading
import time

from simhost.ipc import connect, receive, send


class Link:
    def __init__(self):
        self.iid = os.environ["SIMCTL_INSTANCE"]
        self.key = os.environ.pop("SIMCTL_WORKER_KEY")
        self.orders = SimpleQueue()
        self.replies = SimpleQueue()
        self.ready_frame = None
        self.frame_lock = threading.Lock()
        self.view = {"state": "loading"}
        self.policy = {}
        self.last_reply = 0.0
        self.closed = threading.Event()
        self.thread = threading.Thread(target=self._loop, name="simctl-ipc", daemon=True)
        self.thread.start()

    def online(self):
        return time.monotonic() - self.last_reply < 3.0

    def update(self, view):
        self.view = view

    def next_order(self):
        try:
            return self.orders.get_nowait()
        except Empty:
            return None

    def publish(self, metadata, jpeg):
        """只保留最新一帧。后台线程取走引用后再发送，锁内不做管道 I/O。"""
        with self.frame_lock:
            self.ready_frame = metadata, jpeg

    def stop(self):
        self.closed.set()

    def _loop(self):
        while not self.closed.is_set():
            try:
                with connect() as conn:
                    send(conn, {"kind": "worker", "pid": os.getpid(), "secret": self.key, "instance_id": self.iid})
                    if receive(conn).get("instance_id") != self.iid:
                        raise RuntimeError("实例握手未通过")
                    while not self.closed.is_set():
                        batch = []
                        while not self.replies.empty():
                            batch.append(self.replies.get_nowait())
                        packet = {"view": self.view, "replies": batch}
                        with self.frame_lock:
                            frame, self.ready_frame = self.ready_frame, None
                        if frame:
                            packet["frame"] = frame[0]
                        send(conn, packet)
                        if frame:
                            conn.send_bytes(frame[1])
                        if not conn.poll(4.0):
                            raise TimeoutError()
                        policy = receive(conn)
                        if "lease" not in policy:
                            raise RuntimeError("服务没有返回授权状态")
                        self.policy = policy
                        self.last_reply = time.monotonic()
                        for item in policy["commands"]:
                            self.orders.put(item)
                        self.closed.wait(0.025)
            except Exception:
                self.last_reply = 0.0
                self.policy = {}
                with self.frame_lock:
                    self.ready_frame = None
                self.closed.wait(0.8)
