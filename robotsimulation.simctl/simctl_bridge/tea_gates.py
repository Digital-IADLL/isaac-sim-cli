"""用 PhysX 实测量保护茶具。参考曲线只描述计划，是否夹紧、离台和放稳均由当步证据决定。"""

from collections import deque
import math

from geometry.clearance import boxes, box_gap, projected_box
from geometry.panda import HAND, measured, point
from geometry.tea import CUP, HANDLE, PAD, PIVOT, POST, POT_BOUNDS, SIZE, SPOUT, TILT_DEG
from simctl.protocol import Fault


PILLAR = (*POST, *(v*.5 for v in SIZE))
CARRY = ("outbound", "align", "tilt", "pour", "upright", "raise", "return")


def check_arm(poses):
    """同一个几何门槛分别检查将要发出的指令和下一步真实连杆。基座的安装面除外。"""
    gap, link = projected_box(poses, PILLAR)
    floor = min(z-hz for _, _, z, _, _, hz in boxes(poses)[1:])
    if gap < .008 or floor < .004:
        raise Fault("CLEARANCE_STOP", "Panda 距柱身或桌面过近", link=link, gap_m=gap, floor_m=floor)
    return gap


def _extent(pose):
    # 先把局部保守盒的中心变到世界系，再求半长投影。计入壶嘴、壶柄和盖钮。
    local = [(a+b)/2 for a, b in zip(POT_BOUNDS, POT_BOUNDS[3:])]
    half = [b-a for a, b in zip(local, POT_BOUNDS[3:])]
    radii = [sum(r*abs(axis[i]) for r, axis in zip(half, pose[1:])) for i in range(3)]
    return (*point(pose, local), *radii)


class TeaGates:
    def __init__(self, owner, plan):
        self.owner, self.plan = owner, plan
        self.previous = plan["start_payload"]
        self.source = self.previous["position_m"]
        self.joints = plan["start"]["q_rad"]
        self.baseline = None
        self.recent = deque(maxlen=10)

    def observe(self, row, phase, poses):
        """本步返回终点条件是否成立。危险状态立即中止，尚未收敛时交给上层继续跟踪。"""
        name = phase["name"]
        hand = poses[HAND]
        p = row["payload"]
        pos, q = p["position_m"], p["wxyz"]
        pot = measured([*pos, *q[1:], q[0]])
        gap = box_gap(_extent(pot), PILLAR)
        tilt = math.degrees(math.acos(max(-1., min(1., pot[3][2]))))
        mouth = point(pot, SPOUT)
        aim = math.dist(mouth, self.plan.get("pivot_m", PIVOT))
        hits = []
        for i, key in enumerate(("left_hits", "right_hits", "bench_hits")):
            count = p[key]-self.previous[key]
            impulse = p["impulse_sum_ns"][i]-self.previous["impulse_sum_ns"][i]
            if count < 0 or impulse < 0 or (count > 0) != (impulse > 0):
                raise Fault("CONTACT_UNAVAILABLE", "茶具接触累计量不一致")
            hits.append(count > 0)
        prior, self.previous = self.previous, p
        left, right, table = hits
        dist = math.dist(hand[0], phase["hand_m"])
        rot = row["links_xyzw_e7"][HAND][3:]
        dot = sum(a*b for a, b in zip([rot[-1], *rot[:3]], phase["wxyz"]))
        angle = 2*math.acos(min(1., abs(dot)/math.hypot(*rot)))
        self.owner.tracking = metrics = {
            "kind": "tea", "phase": name, "route": self.plan["request"]["route"],
            "hand_error_m": dist, "angle_error_rad": angle, "spout_error_m": aim,
            "pot_gap_m": gap, "tilt_deg": tilt, "gap_m": row["arm_post_gap_m"],
            "support": {"left": left, "right": right, "bench": table}}
        if gap < .012 or pos[2] < -.003 or tilt > 86.:
            raise Fault("PAYLOAD_CLEARANCE", "茶壶靠近立柱、低于桌面或倾角异常", metrics=metrics)
        if name not in ("tilt", "pour", "upright") and tilt > 10.:
            raise Fault("TILT_LIMIT", "非倾转阶段茶壶倾斜超限", metrics=metrics)
        if name in ("tilt", "pour", "upright") and (aim > .035 or math.dist(mouth[:2], CUP[:2]) > .055):
            raise Fault("SPOUT_LIMIT", "倾转期间壶嘴偏离杯口", metrics=metrics)

        width = sum(row["finger_positions_m"])
        # 接触约束会在 TGS 步末产生瞬时脉冲。双指承重时检查最近十步的全部位姿，
        # 禁止以一前一后的净位移抵消中途晃动。松开后另要求低瞬时速度和低逐步位移。
        self.recent.append(prior)
        v, omega = math.hypot(*p["velocity_m_s"]), math.hypot(*p["omega_rad_s"])
        if left and right:
            still = v < .15 and omega < 1.5 and len(self.recent) == 10
            dist_max, angle_max, window = .0015, .015, self.recent
        else:
            still = v < .012 and omega < .15
            dist_max, angle_max, window = .012/60, .15/60, (prior,)
        for other in window:
            old_q = other["wxyz"]
            inner = abs(sum(x*y for x, y in zip(q, old_q)))/(math.hypot(*q)*math.hypot(*old_q))
            if math.dist(pos, other["position_m"]) >= dist_max or inner <= math.cos(angle_max/2):
                still = False
                break
        # 同时限制由相邻实测角求得的平均角速和物理引擎的步末读数。
        rate = max(abs(a-b)*60 for a, b in zip(self.joints, row["q_rad"]))
        self.joints = row["q_rad"]
        peak = max(map(abs, row["dq_rad_s"]))
        steady = (dist < .0035 and angle < .04 and rate < .04 and peak < (.10 if left and right else .04)
                  and max(map(abs, p["finger_speed_m_s"])) < .004 and still)
        home = math.dist(pos, self.source)
        if name in ("clear", "approach", "descend"):
            if left or right or home > .003:
                raise Fault("EARLY_CONTACT", "合拢前碰到茶壶或茶壶已经移动")
            return steady and table and abs(width-.078) < .003
        if name in ("release", "retreat", "settle"):
            if home > .015 or (name != "release" and (left or right)):
                raise Fault("DELIVERY_FAILED", "开爪后壶体偏离原位或再次触碰手指", distance_m=home)
            return steady and table and not (left or right) and abs(width-.078) < .003 and home < .010 and tilt < 2.

        # 把壶底中心转到手掌系。世界系的大角度倾转不应被算作滑移，绕把手打转也不能漏报。
        delta = [a-b for a, b in zip(pos, hand[0])]
        relative = [sum(x*y for x, y in zip(delta, axis)) for axis in hand[1:]]
        centered = math.dist(point(hand, (0., 0., PAD)), point(pot, HANDLE)) < .012
        grasped = left and right and .017 < width < .026 and centered
        if name == "grasp":
            self.baseline = relative
            # 双指开始承重时可能已将壶底抬离桌面极小距离，仍要求在原地、近桌且连续静稳。
            return steady and grasped and abs(pos[2]) < .0015 and home < .005
        slip = metrics["slip_m"] = math.dist(relative, self.baseline)
        if not grasped or slip > .012:
            raise Fault("TEA_SLIP_STOP", "夹持证据丢失或茶壶相对手掌滑移超限", metrics=metrics, width_m=width)
        if name in CARRY and (table or pos[2] < .075):
            raise Fault("LOAD_LOW", "带载中茶壶过低或触桌", position_m=pos)
        if name == "lower":
            return steady and table and home < .010
        if name == "lift":
            return steady and not table and pos[2] > .165
        if name in ("tilt", "pour"):
            aligned = abs(tilt-self.plan["request"].get("tilt_deg", TILT_DEG)) <= 5. and aim <= .020
            if name == "pour" and not aligned:
                raise Fault("POUR_DRIFT", "停留时壶嘴或倾角偏离目标，已暂停", metrics=metrics)
            return steady and aligned
        if name in ("align", "upright"):
            return steady and tilt < 5. and aim <= .020
        return steady
