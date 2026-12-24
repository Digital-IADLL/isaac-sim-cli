"""主线程位姿控制和接触抓放。每个物理步读回指令、真实状态和接触，连续满足条件后才转段。"""

import math
import time

import carb

from geometry.clearance import boxes, closest, payload_clearance, projected_post
from geometry.panda import HAND, forward, measured, point
from simctl.protocol import Fault

from .gates import Gates, pose_error
from .reference import Reference


class Servo:
    def __init__(self, owner, order, plan):
        self.owner, self.order, self.plan = owner, order, plan
        self.arm = owner.adapter
        self.step = plan["start_step"]
        self.samples, self.completed = [], []
        self.gates, self.reference = Gates(plan), Reference(plan)
        self.pillar = plan["obstacle"]["center_m"]
        self.current = plan["start"]
        self.previous_hits = plan["start_contacts"]["closed_finger_hits"]
        self.phase = "init"
        self.policy = None
        self.minimum = .004 if plan["kind"] == "pick" else .012
        self.monitor = None
        if plan["request"].get("dynamic"):
            from .loaded import LoadedMonitor
            self.monitor = LoadedMonitor(self)

    def _check_command(self, command, velocity, width):
        arm = self.current
        for i, (q, dq, actual) in enumerate(zip(command, velocity, arm["q_rad"], strict=True)):
            lo, hi = arm["limits_rad"][i]
            if not (lo <= q <= hi and abs(dq) <= arm["speed_limits_rad_s"][i] and abs(q-actual) < .19):
                raise Fault("SERVO_LIMIT", "控制器输出超出当前关节允许范围", joint=i+1,
                            target=q, velocity=dq, measured=actual)
        poses = forward(command, [width/2, width/2])
        if self.phase in ("lift", "lower") or self.phase.startswith("carry"):
            # 只作带载指令的外物预检。以夹持点为球心，外接球覆盖全部朝向和 12 毫米偏心。
            site = point(poses[HAND], (0., 0., self.plan["grasp_offset_m"]))
            radius = math.sqrt(3)*.025+.012
            block_gap, _ = payload_clearance((site, *poses[0][1:]), self.pillar[:2], 2*radius)
            if block_gap < .012:
                raise Fault("PAYLOAD_CLEARANCE", "带载目标过于靠近外物", gap_m=block_gap)
        (gap, link, obstacle), post_gap = self._external(poses, self.pillar[:2])
        if post_gap is not None and post_gap < .012:
            raise Fault("CLEARANCE_STOP", "候选关节指令与立柱间距不足", gap_m=post_gap, obstacle="post")
        if gap < self.minimum:
            raise Fault("CLEARANCE_STOP", "候选指令没有足够外部间距", link=link, gap_m=gap, obstacle=obstacle)

    def _external(self, poses, xy):
        # 抓放绕柱使用旋转后的连杆盒复核柱距。台面、校准块以及已有的直达试验沿用原检查。
        if "segments" not in self.plan and self.monitor is None and "continuation" not in self.plan:
            return closest(boxes(poses), xy), None
        post_gap, name = projected_post(poses, xy)
        others = closest(boxes(poses), xy, include_post=False)
        return min((post_gap, name, "post"), others), post_gap

    def _read(self, phase, k, ref, target, rotation, width, command, velocity, holding):
        state = self.arm.sample(self.owner.epoch)
        if state["physics_step"] != self.step+1 or state["epoch"] != self.plan["epoch"]:
            raise Fault("MISSED_STEP", "执行中跨步或切换场景轮次", prior=self.step, actual=state["physics_step"])
        self.step += 1
        arm = self.current = state["robot"]
        c = state["contacts"]
        links = self.arm.link_rows()
        xyz = state["obstacle"]["center_m"]
        (gap, link, obj), post_gap = self._external([measured(v) for v in links], xyz[:2])
        row = {"step": self.step, "epoch": state["epoch"], "t_s": state["sim_time_s"],
               "phase": self.phase, "tick": k, "holding": holding, "reference_m": ref, "attractor_m": target,
               "attractor_wxyz": rotation, "command_width_m": width, "command_rad_s": self.arm.velocity_targets(),
               "links_xyzw": links, "gap_m": round(gap, 8), "post_m": xyz,
               "contact_count": c["forbidden_count"], "finger_hits": c["closed_finger_hits"],
               "contact_ready": c["calibrated"],
               **{name: arm[name] for name in ("q_rad", "dq_rad_s", "command_rad", "finger_positions_m")}}
        if "payload" in state:
            p = row["payload"] = state["payload"]
            quat = p["wxyz"]
            load_pose = measured([*p["position_m"], *quat[1:], quat[0]])
            exterior, bottom = payload_clearance(load_pose, xyz[:2])
            row["payload_gap_m"] = round(exterior, 8)
            row["bottom_gap_m"] = round(bottom, 8)
            row["drive_width_m"] = self.arm.drive_width()
        if post_gap is not None:
            row["arm_post_gap_m"] = round(post_gap, 8)
        self.samples.append(row)
        if post_gap is not None and post_gap < .012:
            raise Fault("CLEARANCE_STOP", "实测连杆与立柱间距不足", gap_m=post_gap, obstacle="post")
        if "payload" in row and (exterior < .012 or bottom < -.002):
            raise Fault("PAYLOAD_CLEARANCE", "方块靠近外物或穿入台面", gap_m=exterior, bottom_m=bottom)
        if not c["calibrated"] or c["forbidden_count"]:
            raise Fault("CONTACT_STOP", "发生禁止接触或接触信号异常", contacts=c)
        if self.plan["kind"] == "pose" and c["closed_finger_hits"] <= self.previous_hits:
            raise Fault("CONTACT_UNAVAILABLE", "本步空载夹爪缺少闭合信号")
        self.previous_hits = c["closed_finger_hits"]
        if gap < self.minimum or math.dist(xyz, self.pillar) > 1e-5:
            raise Fault("CLEARANCE_STOP", "工作台外部间距不足或立柱位置变化", gap_m=gap, link=link, obstacle=obj)
        if (math.dist(command, arm["command_rad"]) > 1e-5 or math.dist(velocity, row["command_rad_s"]) > 1e-5
                or abs(row.get("drive_width_m", width)-width) > 1e-6):
            raise Fault("DRIVE_MISMATCH", "关节或夹爪驱动值与已发送指令不一致")
        for i, q in enumerate(arm["q_rad"]):
            lo, hi = arm["limits_rad"][i]
            if not (lo <= q <= hi and abs(arm["dq_rad_s"][i]) <= arm["speed_limits_rad_s"][i]
                    and abs(q-command[i]) < .20):
                raise Fault("TRACKING_LIMIT", "实测速度、位置或跟踪误差超限", joint=i+1, q=q, dq=arm["dq_rad_s"][i])
        self.arm.overlay.trace(links[HAND][:3])
        error, angle = pose_error(row, phase)
        self.owner.tracking = {"kind": self.plan["kind"], "phase": self.phase, "hand_error_m": error,
                               "angle_error_rad": angle, "gap_m": gap, "correction": self.plan["correction"]}
        try:
            return self.gates.check(row, phase)
        finally:
            if self.gates.support is not None:
                self.owner.tracking.update(support=self.gates.support, slip_m=self.gates.slip,
                                           bottom_gap_m=row["bottom_gap_m"])

    def slide(self, args):
        if self.monitor is None:
            raise Fault("SLIDE_UNAVAILABLE", "仅 --dynamic 预览确认后的平移支持受控移动")
        return self.monitor.slide(args)

    async def _tick(self, phase, k, ref, target, rot, width, command, velocity, holding):
        if self.monitor:
            self.monitor.advance()
        self._check_command(command, velocity, width)
        self.arm.send_servo(command, velocity, width)
        while True:
            await self.arm.frames()
            self.owner._check_running(self.order)
            if self.arm.status() != "playing":
                raise Fault("USER_PAUSED", "用户已停止或暂停时间线")
            if time.monotonic() > self.deadline:
                raise Fault("PHYSICS_TIMEOUT", "反馈任务已耗尽墙钟预算")
            if self.arm.step_number() > self.step:
                break
        good = self._read(phase, k, ref, target, rot, width, command, velocity, holding)
        if self.monitor:
            self.monitor.observe(self.samples[-1])
        return good

    async def _brake(self):
        """撤下旧速度前馈，锁定触发时实测关节角，手指继续施力。立柱不随机械臂一起停止。"""
        from .loaded import HOLD_TICKS
        self.phase = "carry_hold"
        self.monitor.braking = True
        arm = self.current
        command = arm["q_rad"]
        ref, rot = arm["hand_position_m"], arm["hand_quaternion_wxyz"]
        width = self.samples[-1]["command_width_m"]
        block_at_trigger = self.samples[-1]["payload"]["position_m"]
        phase = {"name": self.phase, "hand_m": ref, "wxyz": rot, "width_m": width}
        stable = 0
        for k in range(1, HOLD_TICKS+1):
            self.owner._check_running(self.order)
            good = await self._tick(phase, k, ref, ref, rot, width, command, [0.]*7, True)
            row = self.samples[-1]
            # 方块和夹爪可能一同漂走，夹爪内滑移仍然很小。另限相对触发点的三维位移。
            if math.dist(row["payload"]["position_m"], block_at_trigger) > .005:
                raise Fault("BRAKE_DRIFT", "保持时负载偏离触发位置超过 5 毫米，禁止接续")
            settled = (good and max(map(abs, row["dq_rad_s"])) <= .015
                       and max(map(abs, row["payload"]["finger_speed_m_s"])) < .004
                       and max(abs(q-r) for q, r in zip(command, row["q_rad"])) < .01
                       and self.monitor.cell.slide is None)
            stable = stable+1 if settled else 0
            self.owner.progress = {"steps": k, "limit": HOLD_TICKS, "stable": min(stable, 10)}
        if stable < 10:
            raise Fault("BRAKE_UNSTABLE", "撤销路线后没有足够的静止、夹持和立柱稳定证据", stable=stable)

    async def _phase(self, phase):
        self.phase = phase["name"]
        stable = 0
        hold = 0
        terminal = self.phase in ("pose", "retreat")
        # 末段撤掉速度前馈并保持最后的驱动角。仅满足位姿公差时，冗余轴可能仍在运动。
        for k in range(1, phase["limit"]+1):
            self.owner._check_running(self.order)
            if hold:
                velocity = [0.]*7
            else:
                ref, target, rot, width = self.reference.target(phase, k, self.current["hand_position_m"])
                if self.policy is None:
                    command, velocity = self.plan["start"]["command_rad"], [0.]*7
                else:
                    command, velocity = self.policy.advance(len(self.samples)+1, target, rot)
            good = await self._tick(phase, k, ref, target, rot, width, command, velocity, bool(hold))
            if self.monitor and self.monitor.risk:
                await self._brake()
                return
            if hold:
                hold += 1
                good = good and max(map(abs, self.current["dq_rad_s"])) <= .015
            stable = stable+1 if k > phase["steps"] and good else 0
            self.owner.progress = {"steps": k, "limit": phase["limit"], "stable": min(stable, 10)}
            # 位姿对照至少保留相同的 1 秒跟踪尾段。其余阶段按实测连续窗口尽快结束。
            if stable >= 10 and (self.phase != "pose" or k >= phase["steps"]+60):
                if terminal and not hold:
                    hold, stable = 1, 0
                    continue
                if hold and hold <= 25:
                    continue
                self.completed.append({"phase": self.phase, "end_step": self.step, "ticks": k})
                self.reference.begin(phase)
                return
        raise Fault("PHASE_TIMEOUT", "未连续满足阶段条件，保持暂停，不进入下一阶段", metrics=self.owner.tracking)

    async def run(self):
        self.deadline = time.monotonic()+85
        self.owner.runner = self
        try:
            if self.plan["kind"] != "grip":
                from .rmp63 import Policy
                self.policy = Policy(self.arm)
            try:
                self.owner._check_running(self.order)
                self.arm.play()
                for phase in self.plan["phases"]:
                    await self._phase(phase)
                    if self.monitor and self.monitor.risk:
                        break
            finally:
                if self.arm.owned():
                    self.arm.pause()
                    if self.arm.status() != "stopped" and not self.owner.manual:
                        self.arm.stop_servo()
                        if self.monitor:
                            self.arm.cell.stop()
            await self.arm.frames(3)
            self.owner._check_running(self.order)
            if self.monitor:
                self.monitor.commit()
            self.owner.runner = None
            state = self.owner._snapshot()
            if state["timeline"] != "paused" or state["physics_step"] != self.step:
                raise Fault("PAUSE_DRIFT", "最终暂停时步数偏移")
            if self.monitor and self.monitor.risk:
                self.owner.tracking.update(execution_id=self.order["id"], stopped=True, braking=False)
                raise Fault("LOAD_INTERRUPTED", "移动立柱可能侵入后续路线。已保持夹持并暂停，需复核后重新规划",
                            risk=self.monitor.risk, execution_id=self.order["id"])
            result = {**state, "trajectory": self.plan, "start_step": self.plan["start_step"],
                      "samples": self.samples, "completed": self.completed}
            if self.monitor:
                result["slides"] = self.monitor.slides
            return result
        except Exception as exc:
            if not isinstance(exc, Fault):
                import traceback
                carb.log_error("[SimCtl] RMPflow " + traceback.format_exc())
                exc = Fault("SERVO_ERROR", "反馈控制接口未能完成请求", detail=str(exc)[:300])
            if self.owner.tracking and not self.owner.manual:
                self.owner.tracking.update(fault=exc.code)
            if self.monitor:
                exc.details["slides"] = self.monitor.slides
            if exc.code in {"SLIP_STOP", "LOAD_INTERRUPTED"} and self.arm.owned() and not self.owner.manual:
                # 停止证据与成功回执隔离。只有暂停后步数、姿态和现场仍一致才有资格用于下轮诊断。
                exc.details["stopped"] = self.owner._snapshot()
            exc.details.update(plan_id=self.plan["plan_id"], phase=self.phase, step=self.step,
                               completed=self.completed, samples=self.samples, trajectory=self.plan)
            raise exc
        finally:
            self.owner.runner = None
