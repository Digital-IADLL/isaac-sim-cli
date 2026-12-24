"""带载平移期间的受控柱监测。Kit 主线程调用，立柱只有计划受理和实测完成两种独立进度。"""

import math

from geometry.clearance import boxes, closest, payload_clearance
from geometry.panda import HAND, measured
from planning.carry import sweep_margin
from simctl.protocol import Fault


# 至少留出 30 步观察最后一次柱移动，整段保持 150 步，期间模拟时间仍然前进。
HOLD_TICKS = 150


class LoadedMonitor:
    def __init__(self, servo):
        self.servo = servo
        self.cell = servo.arm.cell
        self.slides = []
        self.risk = None
        self.previous = servo.pillar
        self.expected = None
        self.braking = False
        self.tick = 0

    def slide(self, args):
        """只在已批准的平移或保持窗口接收移动，不允许外物主动撞入当前夹持位置。"""
        runner = self.servo
        if (runner.owner.interruption or args["plan_id"] != runner.plan["plan_id"] or runner.arm.status() != "playing"
                or runner.phase not in ("carry", "carry_hold") or self.tick < 1
                or not runner.samples or runner.samples[-1]["phase"] != runner.phase
                or len(self.slides) >= 2 or self.cell.slide is not None
                or (self.slides and self.slides[-1]["observed_steps"] != self.slides[-1]["steps"])):
            raise Fault("SLIDE_UNAVAILABLE", "需要当前动态抓放的平移或停车保持阶段，最多两次且不能重叠")
        remaining = (HOLD_TICKS if self.braking else runner.plan["phases"][4]["steps"]) - self.tick
        margin = 30 if self.braking else 3
        if remaining < args["steps"]+margin:
            raise Fault("SLIDE_UNAVAILABLE", "剩余时间不足以完成移柱并留出观测步数")
        target = [args["x"], args["y"]]
        live = self.cell.read()["center_m"]
        if math.dist(live, self.previous) > 1e-5 or runner.arm.step_number()-runner.step not in (0, 1):
            raise Fault("STALE_STATE", "上次观测已过期或柱位意外改变")
        # 先在提交前逐段排除会推入停点的请求。外物每步最多移动 12 毫米，
        # 额外留半步余量。真正在动时仍逐步对照下一目标和最新物理读数。
        links, block = self._bodies()
        for i in range(args["steps"]+1):
            xy = [a+(b-a)*i/args["steps"] for a, b in zip(live, target)]
            if min(closest(links, xy)[0], payload_clearance(block, xy)[0]) < .036:
                raise Fault("PLACEMENT_BLOCKED", "柱的移动范围侵入当前夹持位置，未受理")
        event = self.cell.begin_slide(target, args["steps"])
        entry = {**event, "plan_id": args["plan_id"], "accepted_step": runner.step}
        self.slides.append({**entry, "observed_steps": 0})
        return entry

    def _bodies(self):
        row = self.servo.samples[-1]
        p = row["payload"]
        q = p["wxyz"]
        return (boxes([measured(t) for t in row["links_xyzw"]]),
                measured([*p["position_m"], *q[1:], q[0]]))

    def advance(self):
        """只在下一指令之前安排本次运动。发给 PhysX 的目标不计入已完成步数。"""
        self.expected = None
        event = self.cell.slide
        if event:
            links, block = self._bodies()
            xy = [a+(b-a)*(event["sent"]+1)/event["steps"] for a, b in zip(event["from_m"], event["to_m"])]
            if payload_clearance(block, xy)[0] < .025:
                raise Fault("PAYLOAD_CLEARANCE", "立柱下一步将侵入负载保护距离")
            self.expected = self.cell.advance(links)
            self.servo.pillar = [*self.expected, self.previous[2]]

    def observe(self, row):
        """仅在一步张量和接触均通过后提交观测。按已批准的余下柱轨迹评估空间风险。"""
        current = row["post_m"]
        if math.dist(current, self.servo.pillar) > 1e-5:
            raise Fault("OBSTACLE_CHANGED", "反馈柱位与本步目标不符")
        if self.expected is not None:
            slide = self.slides[-1]
            slide.setdefault("first_step", row["step"])
            slide["observed_steps"] += 1
            slide["last_step"] = row["step"]
        old = self.previous
        self.previous = self.servo.pillar = current
        self.tick = row["tick"]
        tracker = self.servo.owner.tracking
        tracker.update(braking=self.braking, post_steps=sum(x["observed_steps"] for x in self.slides),
                       arm_post_gap_m=row["arm_post_gap_m"])
        if row["phase"] != "carry" or self.risk:
            return
        goal = self.servo.plan["request"]["to"]
        # 受理后最早在第一步运动学实测上判断，不能提前把终点写成实测柱位。
        destination = self.slides[-1]["to_m"] if self.expected is not None else current[:2]
        margin = sweep_margin(row["links_xyzw"][HAND], goal, old, destination)
        row["sweep_margin_m"] = margin
        if margin <= 1e-9:
            self.risk = {"trigger_step": row["step"], "predicted_margin_m": margin,
                         "post_m": current, "target_m": destination, "goal_m": goal}

    def commit(self):
        # 行程结束时统一提交一次场景版本。即使两次滑动回到原位，也要撤销旧观察。
        if any(s["observed_steps"] != s["steps"] for s in self.slides):
            raise Fault("SLIDE_INCOMPLETE", "运动结束时立柱实测步数不足")
        if self.slides:
            owner = self.servo.owner
            owner.post_seen = self.previous[:2]
            owner.revision += 1
