"""空壶及带水任务的主线程执行。仅对关节和主动指提交驱动目标，全程不写茶壶位姿。"""

import math
import time

import carb

from geometry.panda import forward, measured
from geometry.tea import MASS, POST
from planning.tea import pitch_feedback, reference
from simctl.protocol import Fault, MAX_RESULT, encode
from .adapter63 import SM
from .rmp63 import Policy
from .tea_gates import TeaGates, check_arm


class TeaMotion:
    def __init__(self, owner, order, plan):
        self.owner, self.order, self.plan = owner, order, plan
        self.arm = owner.adapter
        self.step = plan["start_step"]
        self.current = plan["start"]
        self.bias = [0., 0., 0.]
        self.samples, self.completed = [], []
        self.gates = TeaGates(owner, plan)
        self.phase = "init"
        self.used = len(encode(plan))
        self.stride = plan.get("substeps", 1)
        self.correction = 0.
        self.water = None
        if plan["tea_setup"]["water"]:
            from .liquid63 import LiquidRecorder
            if plan.get("pitch_feedback") != "grasp_pitch_v1":
                raise Fault("BAD_PLAN", "缺少本版含水任务的夹持姿态反馈约定")
            self.water = LiquidRecorder(self.arm, plan)
            # 为不可压缩的 13 份 int32 点阵留出足够空间，错误回执也不允许截断。
            self.used += 13*57000

    def _target(self, index, tick):
        """保留原始参考。末端附近的缓慢积分补偿静态负载，行进时只作有界的比例校正。"""
        p, q, width = reference(self.plan, index, tick)
        errors = [a-b for a, b in zip(p, self.current["hand_position_m"])]
        if tick >= self.plan["phases"][index]["steps"] and math.hypot(*errors) < .006:
            self.bias = [max(-.005, min(.005, b+.025*e)) for b, e in zip(self.bias, errors)]
        target = [x+max(-.008, min(.008, b+.16*e)) for x, b, e in zip(p, self.bias, errors)]
        # 按同一场景的实测相位差提前发出倾角指令。位置和验收姿态始终使用原时刻，
        # 前半秒平滑引入补偿，末端按参考自身限幅，不延长倾倒、不把误差写回预览。
        lead = self.plan["rotation_lead_steps"].get(self.phase, 0)
        rot = q
        if lead:
            u = min(1., tick/30)
            future = tick+lead*u*u*(3-2*u)
            rot = reference(self.plan, index, future)[1]
        if self.water:
            # 先按原时间表计算手掌参考，再修正吸引姿态。预览、手掌位置和夹爪开度保持不变。
            self.correction, rot = pitch_feedback(self.phase, self.samples[-1] if self.samples else None,
                                                  self.correction, rot)
        return p, q, rot, width, target

    def _limits(self, q, dq, other, code):
        for i, (angle, speed, actual) in enumerate(zip(q, dq, other, strict=True)):
            lo, hi = self.current["limits_rad"][i]
            if not (lo <= angle <= hi and abs(speed) <= self.current["speed_limits_rad_s"][i]
                    and abs(angle-actual) < .19):
                raise Fault(code, "茶具试验关节角、速度或偏差超限", joint=i+1, q=angle, dq=speed, other=actual)

    def _read(self, phase, tick, ref, ref_q, rot, width, target, command, velocity):
        arm = self.arm
        if arm.step_number() != self.step+self.stride or self.plan["epoch"] != self.owner.epoch:
            raise Fault("MISSED_STEP", "物理步不连续或轮次已改变", prior=self.step, actual=arm.step_number())
        self.step += self.stride
        curr = self.current = arm.read_arm()
        pot = arm.load.read(arm)
        links = arm.link_rows()
        contacts = arm.cell.evidence()
        post = arm.cell.read()["center_m"]
        poses = [measured(v) for v in links]
        # 保存全部刚体位姿，按 10⁻⁷ 米与四元数分量量化为整数，避免 8 MiB 回执上限截断证据。
        row = {"step": self.step, "epoch": self.owner.epoch, "t_s": round(float(SM.get_simulation_time()), 9),
               "phase": self.phase, "tick": tick, "reference_m": ref, "reference_wxyz": ref_q,
               "attractor_m": target, "attractor_wxyz": rot,
               "command_width_m": width, "drive_width_m": arm.drive_width(), "command_rad_s": arm.velocity_targets(),
               "links_xyzw_e7": [[round(x*1e7) for x in link] for link in links], "payload": pot, "post_m": post,
               "contact_ready": contacts["calibrated"], "contact_count": contacts["forbidden_count"],
               **{k: curr[k] for k in ("q_rad", "dq_rad_s", "command_rad", "finger_positions_m")}}
        self.samples.append(row)
        if not contacts["calibrated"] or contacts["forbidden_count"]:
            raise Fault("CONTACT_STOP", "发生禁止接触或接触检测不可用", contacts=contacts)
        if not pot["dynamic"] or pot["mass_kg"] != MASS or math.dist(post, POST) > 1e-6:
            raise Fault("SCENE_CHANGED", "茶壶动力学或立柱位置发生变化")
        if (math.dist(command, curr["command_rad"]) > 1e-5 or math.dist(velocity, row["command_rad_s"]) > 1e-5
                or abs(width-row["drive_width_m"]) > 1e-6):
            raise Fault("DRIVE_MISMATCH", "夹爪或七轴驱动回读不一致")
        self._limits(curr["q_rad"], curr["dq_rad_s"], command, "TRACKING_LIMIT")
        row["arm_post_gap_m"] = round(check_arm(poses), 8)
        self.used += len(encode(row))+1
        if self.used > MAX_RESULT-256*1024:
            raise Fault("EVIDENCE_LIMIT", "逐步记录接近回执上限，暂停并保留现有证据")
        if self.phase in ("lift", "outbound"):
            arm.overlay.trace(pot["position_m"])
        return self.gates.observe(row, phase, poses)

    async def _phase(self, index, phase):
        self.phase = phase["name"]
        stable = 0
        for tick in range(1, phase["limit"]+1):
            self.owner._check_running(self.order)
            ref, ref_q, rot, width, target = self._target(index, tick)
            if self.phase == "settle":
                # 撤掉前馈，保持撤退终点的实际驱动角。检查物体与冗余轴均已停稳。
                command, velocity = self.current["command_rad"], [0.]*7
            else:
                command, velocity = self.policy.advance(len(self.samples)+1, target, rot)
            self._limits(command, velocity, self.current["q_rad"], "SERVO_LIMIT")
            check_arm(forward(command, [width/2]*2))
            self.arm.send_servo(command, velocity, width)
            while True:
                await self.arm.frames()
                self.owner._check_running(self.order)
                if self.arm.status() != "playing":
                    raise Fault("USER_PAUSED", "用户暂停或停止了仿真")
                if time.monotonic() > self.deadline:
                    raise Fault("PHYSICS_TIMEOUT", "茶壶反馈任务已耗尽墙钟预算")
                if self.arm.step_number() > self.step:
                    break
            good = self._read(phase, tick, ref, ref_q, rot, width, target, command, velocity)
            if self.phase == "settle":
                good = good and max(map(abs, self.current["dq_rad_s"])) <= .015
            stable = stable+1 if tick > phase["steps"] and good else 0
            self.owner.progress = {"steps": tick, "limit": phase["limit"], "stable": stable}
            if self.water and tick > phase["steps"]:
                self.water.observe(self.phase, self.step, stable >= 10)
            if stable >= 10:
                self.completed.append({"phase": self.phase, "end_step": self.step, "ticks": tick})
                return
        raise Fault("PHASE_TIMEOUT", "未在预算内达到连续十步稳定条件，已暂停", metrics=self.owner.tracking)

    async def run(self):
        # 含水场景每周期需要四个刚液耦合步和粒子回写。保留阶段上限，单独分配墙钟预算。
        self.deadline = time.monotonic()+(480 if self.water else 180)
        self.owner.runner = self
        try:
            self.policy = Policy(self.arm)
            try:
                self.owner._check_running(self.order)
                self.arm.play()
                for index, phase in enumerate(self.plan["phases"]):
                    await self._phase(index, phase)
            finally:
                if self.arm.owned():
                    self.arm.pause()
                    if self.arm.status() != "stopped" and not self.owner.manual:
                        self.arm.stop_servo()
            await self.arm.frames(3)
            self.owner._check_running(self.order)
            self.owner.runner = None
            state = self.owner._snapshot()
            if state["timeline"] != "paused" or state["physics_step"] != self.step:
                raise Fault("PAUSE_DRIFT", "最终暂停时步数偏移")
            if self.water:
                state["liquid_frames"] = self.water.frames
            return {**state, "trajectory": self.plan, "start_step": self.plan["start_step"],
                    "samples": self.samples, "completed": self.completed}
        except Exception as exc:
            if not isinstance(exc, Fault):
                import traceback
                carb.log_error("[SimCtl] Tea " + traceback.format_exc())
                exc = Fault("SERVO_ERROR", "茶壶反馈执行异常", detail=str(exc)[:300])
            if self.owner.tracking and not self.owner.manual:
                self.owner.tracking.update(fault=exc.code)
            if self.water:
                exc.details["liquid_frames"] = self.water.frames
            exc.details.update(plan_id=self.plan["plan_id"], phase=self.phase, step=self.step,
                               trajectory=self.plan, completed=self.completed, samples=self.samples)
            raise exc
        finally:
            self.owner.runner = None
