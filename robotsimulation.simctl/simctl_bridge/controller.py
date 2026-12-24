"""主线程控制器。时间线、场景、渲染和用户干预都在 Kit 的更新循环中处理。"""

import asyncio
import hashlib
import os
import time
import traceback

import carb

from simctl.protocol import Fault, MAX_IMAGE, PLANNERS, WRITES, new_id, success
from simhost.ipc import ARTIFACTS
from .adapters import create
from .panel import Panel


class Controller:
    def __init__(self, link, extension):
        self.link, self.extension = link, extension
        self.adapter = create(os.environ.get("SIMCTL_ADAPTER"), os.environ.get("SIMCTL_SCENE"))
        self.panel = self.job = self.video_job = None
        self.active = self.plan = self.runner = self.post_seen = None
        self.epoch = self.revision = 1
        self.frame_seq = 0
        self.next_video = self.next_ui = 0.0
        self.manual = False
        self.stopping = False
        self.last = "initializing"
        self.interruption = None
        self.frame_error = None
        self.platform = self.last_sample = None
        self.scene_ok = True
        self.progress = None
        self.tracking = None

    def _base(self):
        return {"scene": self.adapter.scene, "display": self.adapter.display, "extension": self.extension, "build": self.adapter.build, "engine": self.adapter.engine}

    def _snapshot(self):
        a = self.adapter
        platform = a.platform()
        if platform != self.platform:
            self.platform = platform
            self.revision += 1
            self.plan = None
        valid = a.scene_limits() == a.static_baseline
        reading = a.sample(self.epoch)
        if "obstacle" in reading and self.runner is None:
            xy = reading["obstacle"]["center_m"][:2]
            if self.post_seen is not None and xy != self.post_seen:
                self.revision += 1
                if self.plan:
                    a.overlay.clear()
                self.plan = None
            self.post_seen = xy
        prev = self.last_sample
        if prev is not None:
            # GUI 的 Stop 或时间倒退也产生新轮次，禁止旧预览恰巧在同一步生效。
            if (reading["physics_step"] < prev["physics_step"]
                    or (reading["timeline"] == "stopped" and prev["timeline"] != "stopped")):
                self.epoch += 1
                reading["epoch"] = self.epoch
                self.plan = None
            if (a.scene == "drop" and reading["timeline"] == prev["timeline"] == "stopped"
                    and reading["objects"][0] != prev["objects"][0]):
                self.revision += 1
                self.plan = None
        self.last_sample = reading
        if a.scene == "drop" and reading["timeline"] == "stopped":
            valid = valid and reading["objects"][0]["position_m"] == [0, 0, 2]
        if self.scene_ok != valid:
            self.revision += 1
            self.plan = None
            self.scene_ok = valid
        if self.plan:
            policy = self.link.policy
            lease = self.plan.get("guard", {}).get("lease")
            if self.plan.get("identity"):
                lease = self.plan["identity"][1]
            if (lease != policy.get("lease") or time.monotonic() >= policy.get("until", 0)
                    or time.monotonic() >= self.plan.get("expires", float("inf"))
                    or reading["timeline"] == "playing"):
                self.plan = None
                if a.scene in {"franka", "pick", "tea", "pour"}:
                    a.overlay.clear()
        return {**self._base(), **reading, "revision": self.revision, "state": "ready",
                "scene_valid": valid, "progress": self.progress, "tracking": self.tracking, "extensions": a.extensions,
                "frame": "world", "units": {"length": "m", "time": "s", "angle": "rad"},
                "running_plan_id": self.runner.plan["plan_id"] if self.runner else None,
                "manual": self.manual, "viewport": bool(a.viewport), "sample_ns": time.time_ns(),
                "action": self.active["op"] if self.active else self.last, "frame_error": self.frame_error,
                "preview_id": self.plan["id"] if self.plan else None,
                "preview_task": self.plan.get("trajectory", {}).get("kind") if self.plan else None,
                "preview_goal_rad": self.plan.get("trajectory", {}).get("goal_rad") if self.plan else None}

    async def run(self):
        a = self.adapter
        await a.initialize(lambda stage: self.link.update({**self._base(), "state": "loading", "phase": stage}))
        if a.display == "desktop":
            self.panel = Panel(self._operator)
        self.platform = a.platform()
        self.last = "ready"
        while not self.stopping:
            await a.frames()
            try:
                if not a.owned():
                    if self.active:
                        self.interruption = "SCENE_CHANGED"
                    self.link.update({**self._base(), "state": "error", "reason": "SCENE_CHANGED"})
                    continue
                state = self._snapshot()
                if self.active and self.active["op"] in WRITES:
                    try:
                        self._authorized(self.active)
                    except Fault as exc:
                        self.interruption = exc.code
                        a.pause()
                if self.manual and not self.active and self.job is None:
                    self.plan = None
                order = self.link.next_order()
                if order:
                    self._dispatch(order)
                self.link.update(state)
                now = time.monotonic()
                fps = self.link.policy.get("fps", 0) if self.link.online() else 0
                if fps and now >= self.next_video and (not self.video_job or self.video_job.done()):
                    self.video_job = asyncio.ensure_future(self._frame(state))
                    self.next_video = now + 1 / fps
                if self.panel and now >= self.next_ui:
                    self.panel.show(state, self.link.online(), state["action"], fps, self.link.policy)
                    self.next_ui = now + 0.1
            except Exception as exc:
                carb.log_error("[SimCtl] observation failed " + traceback.format_exc())
                if a.owned():
                    a.pause()
                self.link.update({**self._base(), "state": "error", "reason": str(exc)[:250]})
                await a.frames(15)

    def _operator(self, action):
        if not self.adapter.owned():
            return
        self.adapter.pause()
        if self.adapter.scene in {"franka", "pick", "tea", "pour"}:
            self.adapter.overlay.clear()
        self.interruption = "USER_PAUSED"
        if action == "manual":
            self.manual = True
        elif action == "return":
            self.manual = False
        self.last = action
        self.plan = None
        self.revision += 1

    def _authorized(self, order):
        guard, policy = order["guard"], self.link.policy
        if order["op"] in WRITES:
            if order.get("study_id"):
                study = policy.get("study") or {}
                if time.monotonic() >= order["study_deadline"]:
                    raise Fault("STUDY_TIMEOUT", "本轮物理执行已耗尽实验预算")
                if study.get("id") != order["study_id"] or study.get("phase") == "stopped":
                    raise Fault("STUDY_CANCELLED", "实验授权已失效")
            if not self.scene_ok and order["op"] not in {"sim.pause", "sim.reset"}:
                raise Fault("SCENE_CHANGED", "演示几何、重力或初始条件已变，请先核对窗口")
            if self.manual:
                raise Fault("MANUAL", "用户已接管")
            if not self.link.online() or guard["lease"] != policy.get("lease") or time.monotonic() >= policy["until"]:
                raise Fault("LEASE_EXPIRED", "远端控制权失效或心跳已中断")
        if guard["instance_id"] != self.link.iid:
            raise Fault("WRONG_INSTANCE", "实例已更换")

    def _dispatch(self, order):
        try:
            self._authorized(order)
            if time.monotonic() > order["expires"]:
                raise Fault("EXPIRED", "指令到达主线程时已经过期")
            guard, op = order["guard"], order["op"]
            if guard["epoch"] != self.epoch or guard["revision"] != self.revision:
                raise Fault("STALE_STATE", "场景已改变")
            if "physics_step" in guard and guard["physics_step"] != self.adapter.step_number():
                raise Fault("STALE_STATE", "起始物理步已改变")
            if op == "sim.pause":
                self.interruption = "PAUSED"
                self.adapter.pause()
                self.link.replies.put(success(order["id"], **self._snapshot()))
                return
            if op == "obstacle.slide":
                # 与暂停同样走主循环旁路，但只接受当前运行计划的编号，不覆盖原运动任务。
                if self.runner is None or self.runner.plan.get("kind") not in {"panda7", "pick"}:
                    raise Fault("SLIDE_UNAVAILABLE", "需要运行中的七轴或带载平移计划")
                slide = self.runner.slide(order["args"])
                self.link.replies.put(success(order["id"], slide=slide))
                return
            if self.job is not None:
                raise Fault("BUSY", "有正在执行的操作，等待完成或暂停后再试")
            self.interruption = None
            self.active = order
            self.job = asyncio.ensure_future(self._execute(order))
        except Fault as exc:
            self.link.replies.put(exc.result(order["id"]))

    def _check_running(self, order):
        if self.interruption:
            raise Fault(self.interruption, "动作被暂停、接管或场景改变", step=self.adapter.step_number())
        self._authorized(order)
        if not self.adapter.owned() or order["guard"]["revision"] != self.revision:
            raise Fault("SCENE_CHANGED", "任务期间场景已发生变化")

    async def _execute(self, order):
        op, rid, args = order["op"], order["id"], order["args"]
        a = self.adapter
        try:
            self._check_running(order)
            if order["guard"]["epoch"] != self.epoch:
                raise Fault("STALE_STATE", "执行起点已复位")
            if "physics_step" in order["guard"] and order["guard"]["physics_step"] != a.step_number():
                raise Fault("STALE_STATE", "开始执行前物理步已发生改变")
            if op in {"sim.step", "sim.play", "sim.run", "sim.reset"}:
                self.tracking = None
                self.plan = None
                if a.scene in {"franka", "pick", "tea", "pour"}:
                    a.overlay.clear()
            if op == "sim.reset":
                a.reset()
                self.plan = None
                self.epoch += 1
                self.last_sample = None
                await a.frames(5)
                result = self._snapshot()
                if result["physics_step"] != 0 or result["timeline"] != "stopped":
                    raise Fault("RESET_FAILED", "物理计数未归零", observed=result)
                if a.scene in {"franka", "pick", "tea", "pour"}:
                    await a.prepare()
                    result = self._snapshot()
                    result["initialization_steps"] = 120
            elif op == "sim.step":
                before = a.step_number()
                a.exact(args["steps"])
                await a.frames(3)
                result = self._snapshot()
                result["start_step"] = before
                if result["physics_step"] - before != args["steps"] or result["timeline"] != "paused":
                    raise Fault("STEP_MISMATCH", "实际推进步数与请求不符", observed=result)
            elif op in {"sim.run", "sim.play", "demo.confirm"}:
                if op == "demo.confirm":
                    previous, self.plan = self.plan, None
                    if (not previous or args["plan_id"] != previous["id"]
                            or previous["guard"] != {k: v for k, v in order["guard"].items() if k != "physics_step"}
                            or previous["step"] != a.step_number() or previous["epoch"] != self.epoch
                            or previous["pose"] != a.sample(self.epoch)["objects"][0]
                            or previous["platform"] != a.platform()):
                        raise Fault("PLAN_INVALID", "预览已失效，请重新观测和预览")
                result = await self._motion(order)
                if op != "sim.play":
                    if a.viewport:
                        result["image"] = await self._still(rid, result)
                    else:
                        result["image_unavailable"] = "NO_VIEWPORT"
            elif op in {"screenshot", "screenshot.window"}:
                result = self._snapshot()
                result["image"] = await self._still(rid, result, window=op == "screenshot.window")
            elif op in {"obstacle.place", "obstacle.park"}:
                from geometry.clearance import PARK
                if a.status() != "paused":
                    raise Fault("PAUSE_REQUIRED", "立柱布置要求机械臂已暂停")
                xy = PARK if op == "obstacle.park" else (args["x"], args["y"])
                if a.scene == "pick":
                    from geometry.clearance import payload_clearance
                    from geometry.panda import measured
                    if (self.tracking or {}).get("fault"):
                        raise Fault("RESET_REQUIRED", "抓放中断后先复位，不在带载停点改变工作台")
                    p = a.sample(self.epoch)["payload"]
                    q = p["wxyz"]
                    pose = measured([*p["position_m"], *q[1:], q[0]])
                    if payload_clearance(pose, xy)[0] < .04:
                        raise Fault("PLACEMENT_BLOCKED", "立柱过于靠近方块，未移动")
                a.cell.place(xy, a.link_rows())
                self.plan = self.tracking = None
                a.overlay.clear()
                await a.frames(3)
                result = self._snapshot()
            elif op in PLANNERS or op == "robot.confirm":
                from .tracking import preview, execute
                if op in PLANNERS:
                    # 带载预览必须保留停机来源。拒绝预览也不能清掉先前的故障锁。
                    self.plan = preview(self, order)
                    if op != "robot.reroute":
                        self.tracking = None
                    result = {**self._snapshot(), "plan_id": self.plan["id"],
                              "trajectory": self.plan["trajectory"], "valid_for_s": 180}
                else:
                    # 延迟抵达的旧确认不得消费当前的新预览。
                    if self.plan and self.plan["id"] != args["plan_id"]:
                        raise Fault("PLAN_INVALID", "计划编号不匹配，当前预览仍保留")
                    previous, self.plan = self.plan, None
                    result = await execute(self, order, previous)
                    if a.viewport:
                        result["image"] = await self._still(rid, result)
                    else:
                        result["image_unavailable"] = "NO_VIEWPORT"
            elif op == "demo.preview":
                if a.status() != "stopped":
                    raise Fault("RESET_REQUIRED", "复位后再预览落体")
                plan_id = new_id()
                self.plan = {"id": plan_id, "step": a.step_number(), "epoch": self.epoch,
                             "guard": {k: v for k, v in order["guard"].items() if k != "physics_step"},
                             "pose": a.sample(self.epoch)["objects"][0],
                             "platform": a.platform()}
                result = {**self._snapshot(), "plan_id": plan_id, "expected_z_m": 0.2}
            elif op == "demo.move":
                a.move(args["x"])
                self.plan = None
                result = self._snapshot()
            elif op == "session.close":
                if a.status() == "playing" or not a.can_close():
                    raise Fault("CLOSE_REFUSED", "当前场景已改变或仍在播放，请检查受管窗口")
                result = {"state": "closing"}
            else:
                raise Fault("UNKNOWN_OP", "桥接层不支持该操作")
            self.last = op + "  OK"
            self.link.replies.put(success(rid, **result))
            if op == "session.close":
                # 先发回执，让独立服务有时间持久化，再退出本测试实例。
                self.stopping = True
                await asyncio.sleep(0.5)
                a.close()
        except Fault as exc:
            self.last = op + "  " + exc.code
            self.link.replies.put(exc.result(rid))
        except Exception as exc:
            carb.log_error("[SimCtl] " + traceback.format_exc())
            self.last = op + "  ERROR"
            self.link.replies.put(Fault("KIT_ERROR", "仿真接口异常", detail=str(exc)[:300]).result(rid))
        finally:
            if op in WRITES and a.owned() and not self.manual:
                a.pause()
            self.progress = None
            self.job = self.active = None
            if not self.stopping and a.owned():
                self.link.update(self._snapshot())

    async def _motion(self, order):
        """连续播放按物理步计数。跨过或重复一帧不能伪造连续的稳定窗口。"""
        a = self.adapter
        if a.status() == "playing":
            raise Fault("BUSY", "时间线正在播放，请先暂停")
        start = prev = a.step_number()
        settle = order["op"] != "sim.play"
        limit = order["args"].get("steps", 300)
        samples = []
        stable = 0
        end = time.monotonic() + 65
        try:
            a.play()
            while True:
                await a.frames()
                self._check_running(order)
                if time.monotonic() > end:
                    raise Fault("PHYSICS_TIMEOUT", "物理推进超时", step=a.step_number())
                if a.status() != "playing":
                    raise Fault("USER_PAUSED", "时间线由用户停止或暂停")
                step = a.step_number()
                if step <= prev:
                    continue
                state = a.sample(self.epoch)
                if not settle:
                    self.progress = {"steps": step - start, "limit": limit, "stable": None}
                    prev = step
                    if step - start >= limit:
                        break
                    continue
                z, vz = state["z_m"], state["vz_m_s"]
                samples.append({"epoch": self.epoch, "step": step, "t_s": state["sim_time_s"],
                                "z_m": z, "vz_m_s": vz})
                if step != prev + 1:
                    stable = 0
                stable = stable + 1 if abs(z - 0.2) <= 0.01 and abs(vz) < 0.01 else 0
                prev = step
                self.progress = {"steps": step - start, "limit": limit, "stable": stable if settle else None}
                if (settle and stable >= 10) or step - start >= limit:
                    break
        finally:
            if a.owned():
                a.pause()
        await a.frames(3)
        self._check_running(order)
        result = self._snapshot()
        result["start_step"] = start
        if result["timeline"] != "paused" or result["physics_step"] != prev:
            raise Fault("PAUSE_DRIFT", "暂停后物理步发生变化", trigger=prev, observed=result)
        if settle:
            if stable < 10:
                raise Fault("NOT_SETTLED", "物理步预算内没有连续落稳", observed=result, samples=samples)
            result.update(samples=samples, stable_steps=stable)
        elif prev - start != limit:
            raise Fault("STEP_MISMATCH", "连续播放的实际步数有偏差", observed=result)
        return result

    async def _still(self, rid, result, window=False):
        """暂停并冲刷渲染队列，采集前后比较物理步和轮次，不用渲染帧号代替物理步。"""
        a = self.adapter
        if result["timeline"] == "playing":
            raise Fault("PAUSE_REQUIRED", "同步截图需要已暂停的场景，播放时可使用 stream")
        path = ARTIFACTS / f"{rid}.png"
        if path.exists():
            raise Fault("EXISTS", "同编号的截图已存在，请先查询历史请求")
        await a.frames(4)
        before = self._snapshot()
        await a.capture(path, window=window)
        after = self._snapshot()
        for k in ("epoch", "revision", "physics_step", "timeline", "objects"):
            if before[k] != result[k] or after[k] != before[k]:
                raise Fault("UNSYNCED_IMAGE", "采集窗口内状态发生了变化，未通过同步检查")
        data = path.read_bytes()
        if not data.startswith(b"\x89PNG\r\n\x1a\n") or len(data) > MAX_IMAGE:
            raise Fault("CAPTURE_FAILED", "截图格式或大小不符合预期")
        return {"artifact_id": rid, "sha256": hashlib.sha256(data).hexdigest(), "size": len(data),
                "epoch": self.epoch, "physics_step": after["physics_step"],
                "camera": str(a.viewport.camera_path), "association": "stable_pause_window",
                "source": "kit_window" if window else "viewport", "revision": self.revision,
                "capture_start_ns": before["sample_ns"], "capture_end_ns": after["sample_ns"]}

    async def _frame(self, start):
        self.frame_seq += 1
        seq = self.frame_seq
        try:
            from .video import jpeg, snapshot
            captured = await snapshot(self.adapter.viewport)
            end_step = self.adapter.step_number()
            # 当前最多有一个编码任务。慢编码只降低视频采样率，不能让控制线程排队等写文件。
            blob = await asyncio.get_running_loop().run_in_executor(None, jpeg, captured["frame"])
            if self.epoch != start["epoch"] or self.revision != start["revision"] or not self.link.online():
                return
            meta = {"sequence": seq, "epoch": self.epoch, "revision": self.revision,
                    "step_before": start["physics_step"], "step_after": end_step,
                    "sample_start_ns": start["sample_ns"], "sim_start_s": start["sim_time_s"],
                    "captured_ns": captured["captured_ns"], "source": "viewport",
                    "layout": captured["format"], "resolution": list(captured["frame"][0]),
                    "camera": str(self.adapter.viewport.camera_path), "association": "unverified"}
            self.link.publish(meta, blob)
            self.frame_error = None
        except Exception as exc:
            if self.frame_error is None:
                carb.log_warn("[SimCtl] " + traceback.format_exc())
            self.frame_error = str(exc)[:240] or type(exc).__name__

    def shutdown(self):
        self.stopping = True
        for task in (self.job, self.video_job):
            if task:
                task.cancel()
        if self.panel:
            self.panel.close()
        if hasattr(self.adapter, "cell"):
            self.adapter.cell.close()
