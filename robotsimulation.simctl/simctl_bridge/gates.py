"""在远端用实测结果决定是否进入下一阶段。任何阶段超时均中止，不用最终位置覆盖失败。"""

import math

from geometry.panda import HAND, measured, point
from simctl.protocol import Fault


def pose_error(row, phase):
    # 张量采用 xyzw，任务接口采用 wxyz。四元数取绝对内积消除同姿态的符号变化。
    hand = row["links_xyzw"][HAND]
    q = [hand[6], *hand[3:6]]
    w = sum(a*b for a, b in zip(q, phase["wxyz"])) / math.hypot(*q)
    return math.dist(hand[:3], phase["hand_m"]), 2*math.acos(min(1., abs(w)))


class Gates:
    def __init__(self, plan):
        self.plan = plan
        self.initial = plan.get("start_payload")
        self.previous = self.initial
        # 续程沿用第一次夹紧后的相对偏移，不能把已经发生的滑移重新清零。
        self.drift = plan.get("continuation", {}).get("grip_offset_m")
        self.support = None
        self.slip = None

    def check(self, row, phase):
        """每物理步至少调用一次。先拦截危险状态，再判定该阶段是否进入稳定窗口。"""
        name = phase["name"]
        distance, angle = pose_error(row, phase)
        fingers = row["finger_positions_m"]
        width = sum(fingers)
        moving = max(map(abs, row["dq_rad_s"])) > .035
        aligned = distance <= (.005 if name == "pose" else .003) and angle <= .035 and not moving
        if not self.initial:
            if max(map(abs, fingers)) > .001 or row["finger_hits"] <= self.plan["start_contacts"]["closed_finger_hits"]:
                raise Fault("GRIPPER_CHANGED", "空载位姿试验缺少双指闭合证据")
            return aligned
        payload = row["payload"]
        # 接触报告是累计事件，只有相邻两步之间新增的报告可证明当前仍接触。
        left, right, table = (payload[key] > self.previous[key] for key in ("left_hits", "right_hits", "bench_hits"))
        self.previous = payload
        self.support = {"left": left, "right": right, "bench": table}
        self.slip = None
        p = payload["position_m"]
        speed = math.hypot(*payload["velocity_m_s"])
        omega = math.hypot(*payload["omega_rad_s"])
        resting = abs(p[2]-.023) <= .002 and speed < .01 and omega < .15
        f_still = max(map(abs, payload["finger_speed_m_s"])) < .004
        width_ok = abs(width-phase["width_m"]) < .003 and f_still
        source = self.plan.get("continuation", {}).get("origin_m", self.initial["position_m"])
        if name in ("grip", "approach", "descend"):
            if left or right or math.dist(p, source) > .003:
                raise Fault("EARLY_CONTACT", "夹爪未到合拢阶段，物块已移动或被手指触碰")
            return width_ok and aligned and resting
        site = point(measured(row["links_xyzw"][HAND]), (0., 0., self.plan["grasp_offset_m"]))
        xy = self.plan["request"]["to"]
        between = left and right and .044 < width < .055 and math.dist(site, p) < .012
        if name == "close":
            if aligned and between and f_still and resting and math.dist(p, source) < .006:
                self.drift = [u-v for u, v in zip(p, site)]
                return True
            return False
        if name in ("lift", "lower") or name.startswith("carry"):
            delta = math.dist(self.drift, [u-v for u, v in zip(p, site)])
            self.slip = delta
            if not between or delta > .008:
                raise Fault("SLIP_STOP", "双侧夹持或物块相对指垫位置异常，停止搬运",
                            slip_m=delta, width_m=width, left=left, right=right)
            if abs(payload["wxyz"][0]) < math.cos(math.radians(6.)):
                raise Fault("LOAD_ROTATED", "夹持中方块相对初始标定方向转过 12 度以上")
            if name.startswith("carry") and (table or p[2] < source[2]+self.plan["request"]["lift"]-.015
                                    or row["bottom_gap_m"] < self.plan["request"]["lift"]-.016):
                raise Fault("LIFT_LOST", "平移时物块重新接触台面或低于保持高度")
            at = phase["hand_m"][:2]
            target_z = source[2] + (.006 if name == "lower" else self.plan["request"]["lift"])
            return (aligned and not table and speed < .012 and omega < .25 and math.dist(p[:2], at) <= .008
                    and abs(p[2]-target_z) < .008)
        if name == "retreat" and (left or right or math.dist(p[:2], xy) > .01):
            raise Fault("RELEASE_LOST", "撤离时触碰或带动了物块")
        return (width_ok and aligned and not left and not right and resting and math.dist(p[:2], xy) < .01
                and abs(p[2]-.023) < .002 and abs(payload["wxyz"][0]) > .99
                and table)
