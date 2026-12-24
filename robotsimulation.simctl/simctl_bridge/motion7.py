"""七关节同步执行与在线障碍监测。单个任务独占主循环写入，暂停与接管始终优先。"""

import math
import time

from geometry.clearance import PLAN_PAD, REACH, STOP_PAD, box_gap, boxes, closest, post_box
from geometry.panda import forward, measured
from simctl.protocol import Fault


class Motion:
    def __init__(self, controller, order, plan):
        self.owner, self.order, self.plan = controller, order, plan
        self.adapter = controller.adapter
        self.cell = self.adapter.cell
        self.step = plan["start_step"]
        self.index = 0
        self.total = plan["motion_steps"] + plan["hold_steps"]
        self.post = plan["obstacle"]["center_m"][:2]
        self.braking = False
        self.slides = []
        self.finger_hits = plan["start_contacts"]["closed_finger_hits"]
        self.bounds = boxes([measured(v) for v in self.adapter.link_rows()])
        speeds = plan["profile"]["speed_upper_rad_s"]
        self.reserve = PLAN_PAD + sum(r*v for r, v in zip(REACH, speeds, strict=True))/120
        self.samples = []
        self.brake_samples = []
        self.peak = self.peak_axis = 0
        # 缓存整条参考与补偿曲线的连杆盒。只有立柱改变时才重查剩余路段。
        self.corridor = []
        for ref, cmd in zip(plan["reference_rad"], plan["positions_rad"], strict=True):
            states = [ref] if ref == cmd else [ref, cmd]
            self.corridor.append([b for q in states for b in boxes(forward(q, plan["start"]["finger_positions_m"]))])

    def slide(self, args):
        """接收专属于当前执行编号的异步请求，不允许滑动动作穿越计划边界。"""
        remaining = self.plan["motion_steps"] - self.index
        if (args["plan_id"] != self.plan["plan_id"] or self.braking or self.adapter.status() != "playing"
                or remaining <= args["steps"] + 1):
            raise Fault("SLIDE_UNAVAILABLE", "目标计划未运行、正在制动或剩余步数不足")
        event = self.cell.begin_slide((args["x"], args["y"]), args["steps"])
        slide = {**event, "plan_id": args["plan_id"], "accepted_step": self.step}
        self.slides.append({**slide, "observed_steps": 0})
        return slide

    def _future_risk(self):
        """即使当前未接触，路径后半段开始受阻也要中止。远处的变化不撤销无关运动。"""
        pillar = post_box(self.post)
        for index in range(self.index, len(self.corridor)):
            gap = min(box_gap(b, pillar) for b in self.corridor[index])
            if gap < self.reserve:
                return {"trigger_step": self.step, "threatened_index": index,
                        "predicted_gap_m": gap, "reserve_m": self.reserve, "post_m": list(self.post)}
        return None

    def _monitor(self, row, target, ref, gap, who, obstacle):
        if not row["contact_ready"] or row["contact_count"]:
            raise Fault("CONTACT_STOP", "接触报告异常或检测到受限接触", contacts=self.cell.evidence())
        # 已验证的空载工装在每个驱动步都有闭合指垫接触。失去该信号时不再依赖累计零计数。
        if row["closed_finger_hits"] <= self.finger_hits:
            raise Fault("CONTACT_UNAVAILABLE", "本步缺少双指实时接触证据，已暂停", step=self.step)
        self.finger_hits = row["closed_finger_hits"]
        if gap < STOP_PAD:
            raise Fault("CLEARANCE_STOP", "实测外包盒间距低于停止阈值", link=who, object=obstacle, gap_m=gap)
        if max(map(abs, row["finger_positions_m"])) > .001:
            raise Fault("GRIPPER_CHANGED", "夹爪姿态超出本次试验范围")
        a = self.plan["start"]
        for i, (q, dq, u) in enumerate(zip(row["q_rad"], row["dq_rad_s"], row["command_rad"], strict=True)):
            lo, hi = a["limits_rad"][i]
            error = abs(q-ref[i])
            if (not lo <= q <= hi or abs(dq) > a["speed_limits_rad_s"][i] or abs(u-target[i]) > 1e-5
                    or abs(q-u) > .20 or error > .20):
                raise Fault("TRACKING_LIMIT", "七轴实测位置、速度或指令偏差超限", joint=a["joints"][i], step=self.step)
            if error >= self.peak:
                self.peak, self.peak_axis = error, i+1
        self.owner.tracking = {"kind": "panda7", "peak_rad": self.peak, "joint": self.peak_axis,
                               "gap_m": gap, "braking": self.braking, "compensated": bool(self.plan.get("compensation"))}

    async def _tick(self, target, ref, rows):
        a = self.adapter
        self.owner._check_running(self.order)
        expected = self.cell.advance(self.bounds)
        a.send_arm(target)
        while True:
            await a.frames()
            self.owner._check_running(self.order)
            if a.status() != "playing":
                raise Fault("USER_PAUSED", "时间线已暂停或停止")
            if time.monotonic() > self.deadline:
                raise Fault("PHYSICS_TIMEOUT", "七轴运动已达到墙钟时限")
            if a.step_number() > self.step:
                break
        state = a.sample(self.owner.epoch)
        if state["physics_step"] != self.step+1 or state["epoch"] != self.plan["epoch"]:
            raise Fault("MISSED_STEP", "七轴控制周期发生跳步或跨轮次", prior=self.step, actual=state["physics_step"])
        self.step += 1
        arm, contacts = state["robot"], state["contacts"]
        links = a.link_rows()
        xyz = state["obstacle"]["center_m"]
        self.bounds = boxes([measured(v) for v in links])
        gap, who, other = closest(self.bounds, xyz[:2])
        row = {"step": self.step, "epoch": state["epoch"], "t_s": state["sim_time_s"],
               "links_xyzw": links, "post_m": xyz, "gap_m": round(gap, 8),
               "closed_finger_hits": contacts["closed_finger_hits"],
               "contact_ready": contacts["calibrated"], "contact_count": contacts["forbidden_count"],
               **{n: arm[n] for n in ("q_rad", "dq_rad_s", "command_rad", "hand_position_m", "finger_positions_m")}}
        rows.append(row)
        self._monitor(row, target, ref, gap, who, other)
        a.overlay.trace(row["hand_position_m"])
        if math.dist(xyz[:2], expected or self.post) > 1e-5:
            raise Fault("OBSTACLE_CHANGED", "立柱读数与受控位置不同，已暂停", actual=xyz, expected=expected or self.post)
        # 只在张量反馈与本步目标相符后累计。中途暂停时也能看出实际确认到哪一步。
        if expected is not None:
            slide = self.slides[-1]
            slide.setdefault("first_step", self.step)
            slide["last_step"] = self.step
            slide["observed_steps"] += 1
        moved = math.dist(xyz[:2], self.post) > 1e-6
        self.post = xyz[:2]
        return moved

    async def _brake(self, risk):
        """撤回原轨迹并保持当前关节角。立柱仍独立前进，全程监测，最终至少观察十步。"""
        self.braking = True
        slide = self.cell.slide
        remaining = slide["steps"] - slide["sent"] if slide else 0
        count = max(90, remaining+10)
        stop = self.samples[-1]["q_rad"]
        for k in range(count):
            self.owner.progress = {"steps": k, "limit": count, "stable": None}
            await self._tick(stop, stop, self.brake_samples)
        if any(max(map(abs, s["dq_rad_s"])) >= .02
               or max(abs(x-y) for x, y in zip(s["q_rad"], stop)) > .01 for s in self.brake_samples[-10:]):
            raise Fault("BRAKE_UNSTABLE", "已撤销旧计划，保持末段未停稳", risk=risk)

    async def run(self):
        a, owner, plan = self.adapter, self.owner, self.plan
        self.deadline = time.monotonic()+65
        risk = None
        owner.runner = self
        try:
            try:
                a.play()
                for self.index in range(1, self.total+1):
                    k = min(self.index, plan["motion_steps"])
                    moved = await self._tick(plan["positions_rad"][k], plan["reference_rad"][k], self.samples)
                    owner.progress = {"steps": self.index, "limit": self.total, "stable": None}
                    if moved:
                        risk = self._future_risk()
                        if risk:
                            await self._brake(risk)
                            break
            finally:
                if a.owned():
                    a.pause()
                    if a.status() != "stopped":
                        self.cell.stop()
            await a.frames(3)
            owner._check_running(self.order)
            # 立柱移动的场景修订在此提交，旧预览失效。下一个规划必须使用新的实测位置。
            owner.runner = None
            state = owner._snapshot()
            if state["timeline"] != "paused" or state["physics_step"] != self.step:
                raise Fault("PAUSE_DRIFT", "停止后步数偏移")
            if risk:
                recovery = {k: state[k] for k in ("timeline", "epoch", "revision", "physics_step", "robot",
                                                   "obstacle", "contacts", "sim_time_s")}
                recovery.update(goal_rad=plan["goal_rad"], instance_id=owner.link.iid)
                owner.tracking["stopped"] = True
                raise Fault("PATH_INTERRUPTED", "立柱侵入剩余路径，已撤回原计划并暂停",
                            risk=risk, recovery=recovery, trajectory=plan)
            return {**state, "trajectory": plan, "slides": self.slides, "samples": self.samples, "start_step": plan["start_step"]}
        except Fault as exc:
            exc.details.update(samples=self.samples, brake_samples=self.brake_samples, slides=self.slides,
                               plan_id=plan["plan_id"], step=self.step)
            raise
        finally:
            owner.runner = None
