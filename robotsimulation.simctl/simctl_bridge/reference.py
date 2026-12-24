"""按任务空间参考曲线生成 RMPflow 吸引点。这里不下发关节命令，实测校正可以单独对照。"""

import math

from planning.panda import sample


class Reference:
    def __init__(self, plan):
        self.plan = plan
        self.origin = plan["start"]["hand_position_m"]
        self.q0 = plan["start"]["hand_quaternion_wxyz"]
        self.width = sum(plan["start"]["finger_positions_m"])
        # 接续时实测总开度接近 50 毫米。若据此重建初始驱动目标，会在第一拍卸掉夹持力。
        if "continuation" in plan:
            self.width = .05-plan["request"]["compression"]
        self.bias = [0.]*3

    def begin(self, previous):
        # 使用上一个参考端点保持输入连续。实测量通过反馈项进入，不能把跟踪误差写回验收目标。
        self.origin, self.q0, self.width = previous["hand_m"], previous["wxyz"], previous["width_m"]

    def target(self, phase, k, actual):
        t = min(1., k/phase["steps"])
        f = t**3*(10-15*t+6*t*t)
        if phase["name"].startswith("carry"):
            profile = self.plan.get("optimization")
            if profile is None:
                profile = next(s["optimization"] for s in self.plan["segments"] if s["phase"] == phase["name"])
            f = sample(profile["solution"]["x"], t)/profile["distance_m"]
        ref = [x+(y-x)*f for x, y in zip(self.origin, phase["hand_m"])]
        # 姿态沿较短一侧插值并归一化，避免 q 和 -q 之间插值穿过零向量。
        q1 = phase["wxyz"]
        sign = 1 if sum(a*b for a, b in zip(self.q0, q1)) >= 0 else -1
        q = [(1-f)*a+sign*f*b for a, b in zip(self.q0, q1)]
        orientation = [x/math.hypot(*q) for x in q]
        if self.plan["correction"]:
            # 6.3 的 forward 积分内部状态，外层使用上一步的 PhysX 位置。
            # 运动中保留小比例校正，末段误差足够小时才积分，防止把加速阶段的滞后长期带入。
            error = [x-y for x, y in zip(ref, actual)]
            if t >= 1 and math.hypot(*error) < .006:
                self.bias = [max(-.005, min(.005, b+.025*e)) for b, e in zip(self.bias, error)]
            offset = [max(-.008, min(.008, b+.16*e)) for b, e in zip(self.bias, error)]
        else:
            offset = [0.]*3
        return (ref, [a+b for a, b in zip(ref, offset)], orientation,
                self.width + f*(phase["width_m"]-self.width))
