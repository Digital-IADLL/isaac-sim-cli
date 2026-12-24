"""独立复核物理证据。使用双指触点、物体位移与接触窗口判定抓放，不接受控制器自报成功。"""

import math

from validation import kinematics as fk


def require(condition, message):
    if not condition:
        raise ValueError(message)


def vector(data, size):
    return (isinstance(data, list) and len(data) == size
            and all(type(x) in (int, float) and math.isfinite(x) for x in data))


class Evidence:
    def __init__(self, task):
        self.task = task
        self.block = task.get("start_payload")
        self.contact = task["start_contacts"]["closed_finger_hits"]
        self.minimum = self.min_post = math.inf
        self.max_fk = self.max_tracking = self.max_offset = self.max_reference = 0.
        self.max_slip, self.max_height = 0., 0.
        self.min_lift = self.min_floor = self.min_external = math.inf
        self.max_rotation = 0.
        self.inputs = None
        self.failed_slip = self.last_slip = None
        self.pinch = task.get("continuation", {}).get("grip_offset_m")
        self.oriented = "segments" in task or "continuation" in task or task["request"].get("dynamic") is True
        self.bilateral = self.airborne = 0
        self.phases = []

    def sample(self, row, phase, tail, final, *, slipping=False):
        """复算关节轴序和实测连杆的一致性。与计划末态的偏差和与参考的逐步误差分开报告。"""
        arm = self.task["start"]
        name = phase["name"]
        for key in ("q_rad", "dq_rad_s", "command_rad", "command_rad_s"):
            require(vector(row[key], 7), "缺少七轴数据")
        for i, angle in enumerate(row["q_rad"]):
            lo, hi = arm["limits_rad"][i]
            speed = arm["speed_limits_rad_s"][i]
            u = row["command_rad"][i]
            require(lo <= angle <= hi and lo <= u <= hi and abs(row["dq_rad_s"][i]) <= speed
                    and abs(row["command_rad_s"][i]) <= speed and abs(angle-u) < .20, "关节位置、速度或指令越界")
            if name == "grip":
                require(abs(u-arm["command_rad"][i]) < 1e-6 and abs(row["command_rad_s"][i]) < 1e-6,
                        "夹爪单独试验改变了手臂控制")
            self.max_tracking = max(self.max_tracking, abs(angle-u))
        require(row["contact_count"] == 0 and row["contact_ready"] is True and type(row["finger_hits"]) is int
                and row["finger_hits"] >= self.contact
                and (self.task["request"].get("dynamic") is True or row["post_m"] == self.task["obstacle"]["center_m"]),
                "受限接触、接触报告或立柱异常")
        fingers = row["finger_positions_m"]
        require(vector(fingers, 2) and all(-.001 <= a <= .041 for a in fingers)
                and abs(fingers[0]-fingers[1]) < .0015, "手指实测开度或联动异常")
        if name == "pose":
            require(row["finger_hits"] > self.contact and max(map(abs, fingers)) < .001, "缺少空载闭指信号")
        self.contact = row["finger_hits"]
        poses = [fk.tensor_pose(v) for v in row["links_xyzw"] if vector(v, 7)]
        for expected, pose in zip(fk.chain(row["q_rad"], fingers), poses, strict=True):
            d, a = fk.pose_error(expected, pose)
            require(d < .0002 and a < .001, "实测连杆与关节角不一致")
            self.max_fk = max(d, self.max_fk)
        # 动态柱的每步实测中心已由 loaded.trajectory 按批准的移柱记录独立复算。
        detour = self.oriented
        gap = fk.separation(poses, row["post_m"], include_post=not detour)[0]
        if detour:
            post = fk.projected_post(poses, row["post_m"])
            require(post >= .012 and abs(post-row["arm_post_gap_m"]) < 1e-5, "旋转连杆包围盒柱距异常")
            self.min_post = min(self.min_post, post)
            gap = min(gap, post)
        require(abs(gap-row["gap_m"]) < 1e-5 and gap >= (.004 if self.task["kind"] == "pick" else .012),
                "外部间距异常")
        self.minimum = min(gap, self.minimum)
        hand = poses[8]
        error, rotation = fk.pose_error(hand, (phase["hand_m"], phase["wxyz"]))
        self.max_reference = max(self.max_reference, math.dist(hand[0], row["reference_m"]))
        self.max_offset = max(self.max_offset, math.dist(row["reference_m"], row["attractor_m"]))
        if tail:
            require(error <= (.005 if name == "pose" else .003) and rotation <= .035
                    and max(map(abs, row["dq_rad_s"])) <= .035, "末段十步手掌未稳定达到目标")
        if self.block:
            self._load(row, name, hand, phase["width_m"], tail, slipping)
        if final:
            self.phases.append({"name": name, "end_step": row["step"], "hand_error_m": error,
                                "angle_error_rad": rotation, "width_m": sum(fingers)})
        return hand[0]

    def _load(self, row, name, hand, desired_width, tail, slipping):
        block, prev = row["payload"], self.block
        source = self.task.get("continuation", {}).get("origin_m", self.task["start_payload"]["position_m"])
        for key in ("mass_kg", "path", "dimensions_m", "dynamic"):
            require(block[key] == prev[key], "物块身份或物理参数改变")
        require(vector(block["position_m"], 3) and vector(block["velocity_m_s"], 3)
                and vector(block["wxyz"], 4) and abs(math.hypot(*block["wxyz"])-1) < 1e-4
                and vector(block["omega_rad_s"], 3) and vector(block["finger_speed_m_s"], 2)
                and abs(row["drive_width_m"]-row["command_width_m"]) < 1e-6, "物块或手指驱动记录缺失")
        ext, floor = fk.block_separation(block, row["post_m"])
        require(abs(row["payload_gap_m"]-ext) < 1e-6 and abs(row["bottom_gap_m"]-floor) < 1e-6
                and ext >= .012 and floor >= -.002, "带载外物间距或台面底隙不符")
        self.min_external = min(self.min_external, ext)
        counts = ("left_hits", "right_hits", "bench_hits")
        require(all(type(block[k]) is int and block[k] >= prev[k] for k in counts), "接触计数回退")
        require(vector(block["impulse_sum_ns"], 3), "缺少指垫和台面冲量记录")
        for i, key in enumerate(counts):
            delta = block["impulse_sum_ns"][i]-prev["impulse_sum_ns"][i]
            require((delta > 0. and block[key] > prev[key]) or (delta == 0. and block[key] == prev[key]),
                    "接触次数与各刚体所受冲量不一致")
        left, right, table = (block[k] != prev[k] for k in counts)
        self.block = block
        p = block["position_m"]
        speed = math.hypot(*block["velocity_m_s"])
        omega = math.hypot(*block["omega_rad_s"])
        width = sum(row["finger_positions_m"])
        self.max_height = max(self.max_height, p[2]-source[2])
        # 接触解算有约束投影，不能要求速度积分严格相等。但不允许物体在两帧间瞬移。
        require(math.dist(p, prev["position_m"]) < .018 and speed < 1., "物块位置或速度跳变")
        if tail and name in ("grip", "approach", "descend", "release", "retreat", "close"):
            require(abs(p[2]-.023) < .002 and speed < .01 and omega < .15
                    and max(map(abs, block["finger_speed_m_s"])) < .004, "物块或夹爪未停稳")
            if name != "close":
                require(abs(width-desired_width) < .003, "双指未达到开度")
        if name in ("grip", "approach", "descend"):
            require(not left and not right and math.dist(source, p) <= .003, "接近时碰动了方块")
            return
        # 以实测手掌旋转推导工作点，并与两个独立指垫中心的中点交叉核对。
        pad = fk.transform(hand, (0., 0., .1034))
        finger_sites = [fk.transform(fk.tensor_pose(raw), (0., 0., .045)) for raw in row["links_xyzw"][9:]]
        middle = [(x+y)/2 for x, y in zip(*finger_sites)]
        require(math.dist(pad, middle) < .001, "双指相对手掌的工作点发生改变")
        offset = [x-y for x, y in zip(p, pad)]
        xy = self.task["request"]["to"]
        if name == "close":
            if tail:
                if self.inputs is None:
                    # 首个合格夹持步之前的读数，用于计算固定十步的冲量差。
                    self.inputs = prev["impulse_sum_ns"][:2]
                require(left and right and .044 < width < .055 and math.hypot(*offset) < .012
                        and math.dist(source, p) < .006, "夹紧阶段缺少双侧接触或物块偏心")
                self.pinch = offset
            return
        if name in ("lift", "lower") or name.startswith("carry"):
            slip = self.last_slip = math.dist(self.pinch, offset)
            if slipping:
                # 只接纳抬升中首次越过滑移阈值、且两指仍有正常开度和接触的狭义反例。
                require(name == "lift" and left and right and .044 < width < .055 and slip > .008,
                        "无法证明抬升滑移，禁止修订夹紧模型")
                self.failed_slip = slip
                return
            rotation = fk.pose_error((p, block["wxyz"]), (p, (1., 0., 0., 0.)))[1]
            require(math.degrees(rotation) <= 12., "夹持期间方块转角超限")
            self.max_rotation = max(self.max_rotation, rotation)
            self.max_slip = max(self.max_slip, slip)
            require(left and right and .044 < width < .055 and math.hypot(*offset) < .012 and slip <= .008,
                    "负载滑移或缺少持续双侧接触")
            self.bilateral += 1
            if not table and p[2] > source[2]+.05:
                self.airborne += 1
            lift = self.task["request"]["lift"]
            if name.startswith("carry"):
                self.min_lift = min(self.min_lift, p[2]-source[2])
                self.min_floor = min(self.min_floor, floor)
                require(floor >= lift-.016, "方块最低角点离台高度不足")
                require(not table and p[2]-source[2] >= lift-.015, "未离台或平移高度不足")
            if tail:
                expected = row["reference_m"][:2] if name.startswith("carry") else (source[:2] if name == "lift" else xy)
                rise = .006 if name == "lower" else lift
                require(not table and abs(p[2]-source[2]-rise) < .008 and math.dist(p[:2], expected) <= .008
                        and speed < .012 and omega < .25, "带载阶段未达到指定位置和稳定条件")
            return
        if tail or name == "retreat":
            require(not left and not right and math.dist(p[:2], xy) <= .01, "撤离时负载仍与夹爪相连或离开目标")
        if tail:
            require(abs(block["wxyz"][0]) > .99 and table, "无接触台面或未正常放置")

    def report(self, count):
        summary = {"verdict": "passed", "scope": self.task["kind"], "steps": count, "phases": self.phases,
                   "min_gap_m": self.minimum, "max_fk_m": self.max_fk, "peak_command_error_rad": self.max_tracking,
                   "peak_reference_error_m": self.max_reference, "peak_correction_m": self.max_offset, "forbidden": 0}
        if self.task["kind"] == "pick":
            summary.update(bilateral_steps=self.bilateral, airborne_steps=self.airborne,
                           max_lift_m=self.max_height, min_carry_height_m=self.min_lift,
                           min_payload_gap_m=self.min_external, min_carry_bottom_m=self.min_floor,
                           peak_slip_m=self.max_slip, peak_rotation_rad=self.max_rotation,
                           final_position_m=self.block["position_m"],
                           placement_error_m=math.dist(self.block["position_m"][:2], self.task["request"]["to"]))
        if self.oriented:
            summary["min_arm_post_gap_m"] = self.min_post
        return summary
