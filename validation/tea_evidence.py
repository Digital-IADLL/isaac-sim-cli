"""逐步验算真实 Panda、接触与壶嘴。只从原始观测重建各项指标，不使用界面跟踪摘要。"""

import math

from geometry.panda import BOUNDS
from validation import kinematics as fk
from validation.handling import require, vector
from validation.tea_plan import expected


def _pot(p, prior):
    """重建茶壶位姿和当步受力。累计冲量增加与接触计数增加必须同时发生。"""
    require(p["path"] == "/World/SimCtl/Teapot" and p["mass_kg"] == .24 and p["dynamic"] is True
            and all(vector(p[k], n) for k, n in (("position_m", 3), ("wxyz", 4), ("velocity_m_s", 3),
                    ("omega_rad_s", 3), ("finger_speed_m_s", 2), ("impulse_sum_ns", 3)))
            and abs(math.hypot(*p["wxyz"])-1.) < 1e-5, "壶体身份、动力学或张量不符")
    events = []
    for i, key in enumerate(("left_hits", "right_hits", "bench_hits")):
        delta = p[key]-prior[key]
        impulse = p["impulse_sum_ns"][i]-prior["impulse_sum_ns"][i]
        require(type(p[key]) is int and delta >= 0 and impulse >= 0 and (delta == 0) == (impulse == 0),
                "接触事件与新增冲量不一致")
        events.append(delta > 0)
    return (p["position_m"], p["wxyz"]), events


def _gap(pose):
    # 局部茶壶包围盒的八角独立变换。每一轴用区间最短距离，重叠的轴贡献零。
    corners = [fk.transform(pose, (x, y, z)) for x in (-.116, .121) for y in (-.062, .062) for z in (0., .127)]
    limits = ((.38, .48), (-.07, .07), (0., .34))
    return math.hypot(*(max(lo-max(vals), min(vals)-hi, 0.) for vals, (lo, hi) in zip(zip(*corners), limits)))


def _arm(row, arm, prior, post):
    """独立重建关节正运动学，与 11 个实测刚体对齐。角度越界和连杆间距分别检查。"""
    fingers = row["finger_positions_m"]
    require(vector(fingers, 2) and all(-.001 <= f <= .041 for f in fingers) and abs(fingers[0]-fingers[1]) < .0015
            and all(vector(row[k], 7) for k in ("q_rad", "dq_rad_s", "command_rad", "command_rad_s")), "缺少关节读数")
    tracking = 0.
    for i, ((lo, hi), limit) in enumerate(zip(arm["limits_rad"], arm["speed_limits_rad_s"], strict=True)):
        q, u = row["q_rad"][i], row["command_rad"][i]
        require(lo <= q <= hi and lo <= u <= hi and abs(row["dq_rad_s"][i]) <= limit
                and abs(row["command_rad_s"][i]) <= limit and max(abs(q-u), abs(prior["q_rad"][i]-u)) < .19,
                "关节指令或跟踪越界")
        tracking = max(tracking, abs(q-u))
    links = row["links_xyzw_e7"]
    require(len(links) == 11 and all(len(v) == 7 and all(type(x) is int for x in v) for v in links), "连杆张量缺失")
    poses = [fk.tensor_pose([v/1e7 for v in data]) for data in links]
    max_fk = 0.
    for i, (truth, raw) in enumerate(zip(fk.chain(row["q_rad"], fingers), poses, strict=True)):
        dist, angle = fk.pose_error(truth, raw)
        require(dist < .0002 and angle < .001, "实测连杆与七轴正运动学不一致")
        max_fk = max(max_fk, dist)
        if i:
            b = BOUNDS[i]
            floor = min(fk.transform(raw, (x, y, z))[2] for x in (b[0], b[3]) for y in (b[1], b[4]) for z in (b[2], b[5]))
            require(floor >= .004-1e-6, "连杆接近桌面")
    gap = fk.projected_post(poses, post, (.05, .07, .17))
    require(gap >= .008-1e-6 and abs(gap-row["arm_post_gap_m"]) < 1e-5, "实测连杆柱距异常")
    return poses[8], gap, tracking, max_fk


def corrected_pitch(previous, stage, degrees, reference):
    """从上一份量化关节连杆和壶位姿分别计算俯仰角，独立重放有界反馈，单位为度。

    不依赖执行器发来的补偿值。若把当前或下一步的数据提前用于控制，逐步吸引姿态核对会失败。
    """
    if stage not in {"tilt", "pour", "upright", "raise"}:
        return 0., reference
    if stage == "raise":
        increment = -degrees
    else:
        def pitch(q, direction):
            x, _, z = fk.transform(((0., 0., 0.), q), (0., 0., direction))
            require(math.hypot(x, z) >= .95, "倾转反馈的测量离开标定平面")
            return math.degrees(math.atan2(x, z))

        x, y, z, w = [u/1e7 for u in previous["links_xyzw_e7"][8][3:]]
        difference = math.remainder(pitch(previous["payload"]["wxyz"], 1.)-pitch((w, x, y, z), -1.), 360.)
        target = max(0., difference-1.25)+min(0., difference+1.25)
        increment = (min(1.5, max(-1.5, target))-degrees)/12.
    degrees += max(-.05, min(.05, increment))
    half = math.atan2(-reference[3], reference[1])-math.radians(degrees)*.5
    return degrees, [0., math.cos(half), 0., -math.sin(half)]


class TeaEvidence:
    def __init__(self, task):
        self.t = task
        self.previous = task["start"]
        self.p = task["start_payload"]
        self.hand = self.previous["hand_position_m"]
        self.bias = [0.]*3
        self.baseline = None
        self.min_arm = self.min_pot = self.min_crossing = self.min_command = math.inf
        self.max_joint = self.max_fk = self.max_slip = self.max_aim = self.max_tilt = self.max_level = 0.
        self.outbound = self.peak_speed = self.max_mouth_radius = self.tilt_dwell = 0.
        self.outbound_count = self.bilateral = self.pour_steps = 0
        self.tail_speed = self.tail_omega = self.raw_speed = self.raw_omega = 0.
        self.history = [(self.p["position_m"], self.p["wxyz"])]
        self.dwell_error = 0.
        self.correction = self.peak_correction = 0.
        self.adjusted_ticks = 0
        self.out_xy = []
        self.errors = []
        self.out_errors = []

    def _control(self, row, index, phase):
        p, q, width = expected(self.t, index, row["tick"])
        diff = [a-b for a, b in zip(p, self.hand)]
        if row["tick"] >= phase["steps"] and math.hypot(*diff) < .006:
            self.bias = [min(.005, max(-.005, a+b/40)) for a, b in zip(self.bias, diff)]
        target = [x+min(.008, max(-.008, a+.16*b)) for x, a, b in zip(p, self.bias, diff)]
        lead = {"tilt": 8, "upright": 12}.get(phase["name"], 0)
        u = min(row["tick"], 30)/30
        orientation = expected(self.t, index, row["tick"]+lead*(3*u**2-2*u**3))[1] if lead else q
        if "pitch_feedback" in self.t:
            self.correction, orientation = corrected_pitch(self.previous, phase["name"], self.correction, orientation)
            self.peak_correction = max(self.peak_correction, abs(self.correction))
            self.adjusted_ticks += int(abs(self.correction) >= .001)
        require(math.dist(row["reference_m"], p) < 1e-9 and math.dist(row["reference_wxyz"], q) < 1e-9
                and math.dist(row["attractor_wxyz"], orientation) < 1e-9
                and abs(row["command_width_m"]-width) < 1e-9 and abs(row["drive_width_m"]-width) < 1e-6
                and math.dist(row["attractor_m"], target) < 2e-6, "手掌、夹爪或反馈偏离参考")
        if phase["name"] == "settle":
            require(row["command_rad"] == self.previous["command_rad"] and row["command_rad_s"] == [0.]*7,
                    "静置阶段仍在改变驱动")

    def sample(self, row, index, phase, tail):
        name = phase["name"]
        post = self.t["obstacle"]["center_m"]
        require(row["contact_ready"] is True and row["contact_count"] == 0 and row["post_m"] == post,
                "发生禁止接触、接触读数缺失或柱位改变")
        self._control(row, index, phase)
        hand, arm_gap, tracking, fk_error = _arm(row, self.t["start"], self.previous, post)
        # 即使实测没有碰柱，越界的驱动目标也不能取得通过回执。
        planned = fk.chain(row["command_rad"], [row["command_width_m"]/2]*2)
        command_gap = fk.projected_post(planned, post, (.05, .07, .17))
        require(command_gap >= .008-1e-6, "驱动目标离柱过近")
        self.min_command = min(self.min_command, command_gap)
        self.max_joint = max(self.max_joint, tracking)
        self.max_fk = max(self.max_fk, fk_error)
        self.min_arm = min(self.min_arm, arm_gap)
        self.errors.append(math.dist(hand[0], row["reference_m"]))
        p = row["payload"]
        pose, (left, right, table) = _pot(p, self.p)
        xyz = pose[0]
        gap = _gap(pose)
        self.min_pot = min(self.min_pot, gap)
        mouth = fk.transform(pose, (.12, 0., .094))
        top = fk.transform(pose, (0., 0., 1.))
        tilt = math.degrees(math.acos(max(-1., min(1., top[2]-xyz[2]))))
        aim = math.dist(mouth, self.t.get("pivot_m", [.525, .25, .19]))
        self.max_tilt = max(self.max_tilt, tilt)
        require(gap >= .012 and xyz[2] >= -.003 and tilt <= 86., "茶壶靠柱、穿桌或倾倒过度")
        if name in ("tilt", "pour", "upright"):
            radius = math.dist(mouth[:2], [.55, .25])
            self.max_mouth_radius = max(self.max_mouth_radius, radius)
            self.max_aim = max(self.max_aim, aim)
            require(aim <= .035 and radius <= .055 and mouth[2] > .092, "壶嘴离开杯口上方")
        else:
            self.max_level = max(self.max_level, tilt)
            require(tilt <= 10., "水平搬运或抓放阶段倾斜超限")
        width = sum(row["finger_positions_m"])
        home = math.dist(xyz, self.t["start_payload"]["position_m"])
        if tail:
            d, angle = fk.pose_error(hand, (phase["hand_m"], phase["wxyz"]))
            require(d < .003501 and angle < .04001 and max(map(abs, row["dq_rad_s"])) < (.10 if left and right else .04)
                    and all(abs(q-last) < .04/60 for q, last in zip(row["q_rad"], self.previous["q_rad"]))
                    and max(map(abs, p["finger_speed_m_s"])) < .004, "阶段末十步未连续稳定")
            # 对每个稳定样本向前逐个检查，防止有振荡却恰好首尾相同。
            if left and right:
                for older in self.history[-10:]:
                    away, rotate = fk.pose_error(pose, older)
                    require(away < .0015 and rotate < .015, "带载末端十步有漂移或晃动")
            dc, da = fk.pose_error(pose, (self.p["position_m"], self.p["wxyz"]))
            v, w = math.hypot(*p["velocity_m_s"]), math.hypot(*p["omega_rad_s"])
            require(((left and right) or (60*dc < .012 and 60*da < .15)) and v < (.15 if left and right else .012)
                    and w < (1.5 if left and right else .15), "末端位姿变化或接触脉冲超界")
            self.tail_speed = max(self.tail_speed, dc*60)
            self.tail_omega = max(self.tail_omega, da*60)
            self.raw_speed = max(self.raw_speed, v)
            self.raw_omega = max(self.raw_omega, w)
        if name in ("clear", "approach", "descend"):
            require(not (left or right) and home <= .003, "夹持前提前接触")
        if name in ("release", "retreat", "settle"):
            require(home <= .015 and (name == "release" or not (left or right)), "放置后偏移或拖带")
            if tail:
                require(home < .010 and tilt < 2., "空壶未在原位立稳")
            if name == "settle" and tail:
                require(max(map(abs, row["dq_rad_s"])) <= .015, "静置时手臂仍在运动")
        if phase["width_m"] == .078 and tail:
            require(table and not (left or right) and abs(width-.078) < .003, "未张开双指或缺少桌面支撑")
        if (name == "grasp" and tail) or name in ("lift", "outbound", "align", "tilt", "pour",
                                                  "upright", "raise", "return", "lower"):
            self.bilateral += 1
            handle = fk.transform(pose, (-.103, 0., .078))
            site = fk.transform(hand, (0., 0., .1034))
            require(left and right and .017 < width < .026 and math.dist(handle, site) < .012, "双指未持续夹住把手")
            # 用掌心逆旋转投影壶底，再与合拢末步比较。不能把整只壶的倾转当成滑移。
            w, x, y, z = hand[1]
            delta = [a-b for a, b in zip(xyz, hand[0])]
            local = fk.transform(((0., 0., 0.), (w, -x, -y, -z)), delta)
            if name == "grasp":
                self.baseline = local
                require(abs(xyz[2]) < .0015 and home < .005, "合拢时壶底位置不正确")
            else:
                self.max_slip = max(self.max_slip, math.dist(local, self.baseline))
                require(self.max_slip <= .012, "壶体相对手掌滑移超限")
                if name == "lift":
                    if tail:
                        require(not table and xyz[2] > .165, "未抬离桌面")
                elif name == "lower":
                    if tail:
                        require(table and home < .010, "开爪前台面未承重")
                else:
                    require(not table and xyz[2] >= .075, "带载途中触桌或高度不足")
        if name in ("align", "upright") and tail:
            require(tilt < 5. and aim <= .02, "空壶未直立对准")
        if name == "pour" or (name == "tilt" and tail):
            require(abs(tilt-self.t["request"].get("tilt_deg", 78)) <= 5. and aim <= .02, "倾角或壶嘴定点不合格")
            if name == "pour":
                self.pour_steps += 1
                self.tilt_dwell += tilt
                self.dwell_error = max(self.dwell_error, aim)
        if name == "outbound":
            if not self.out_xy:
                self.out_xy.append(self.p["position_m"][:2])
            self.out_xy.append(xyz[:2])
            self.outbound_count += 1
            self.min_crossing = min(self.min_crossing, gap)
            self.outbound += math.dist(self.p["position_m"][:2], xyz[:2])
            self.peak_speed = max(self.peak_speed, math.hypot(*p["velocity_m_s"][:2]))
            x, y, _ = row["reference_m"]
            self.out_errors.append(math.dist((x+.103, y, .18), xyz))
        self.history.append(pose)
        self.hand, self.p, self.previous = hand[0], p, row

    def report(self, count):
        rms = lambda items: math.sqrt(math.fsum(x*x for x in items)/len(items))
        # 60 Hz 折线会累积夹持微振。另按固定 0.1 秒间隔抽点，末段不足六步仍保留终点。
        path = self.out_xy
        points = path[0:-1:6]+[path[-1]]
        distance = math.fsum(math.dist(a, b) for a, b in zip(points, points[1:]))
        speed = 10*max(math.dist(a, b) for a, b in zip(path, path[6:]))
        return {"verdict": "passed", "scope": "tea", "water": False, "steps": count, "forbidden": 0,
                "route": self.t["request"]["route"], "bilateral_steps": self.bilateral,
                "peak_tilt_deg": self.max_tilt, "mean_dwell_deg": self.tilt_dwell/self.pour_steps,
                "dwell_steps": self.pour_steps, "level_peak_deg": self.max_level, "spout_peak_m": self.max_aim,
                "max_radial_m": self.max_mouth_radius, "max_slip_m": self.max_slip,
                "return_error_m": math.dist(self.p["position_m"], self.t["start_payload"]["position_m"]),
                "min_command_gap_m": self.min_command,
                "min_arm_gap_m": self.min_arm, "min_pot_gap_m": self.min_pot, "outbound_gap_m": self.min_crossing,
                "dwell_error_m": self.dwell_error, "distance_10hz_m": distance, "peak_100ms_speed_m_s": speed,
                "outbound_m": self.outbound, "outbound_steps": self.outbound_count, "peak_xy_speed_m_s": self.peak_speed,
                "outbound_rms_m": rms(self.out_errors), "hand_rms_m": rms(self.errors),
                "tail_measured_speed_m_s": self.tail_speed, "tail_measured_omega_rad_s": self.tail_omega,
                "tail_raw_speed_m_s": self.raw_speed, "tail_raw_omega_rad_s": self.raw_omega,
                "max_tracking_rad": self.max_joint, "max_fk_error_m": self.max_fk}
