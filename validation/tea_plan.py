"""空壶与含水倒茶预验。只依据实验尺寸、标定和用户请求重建目标与优化问题，不调用规划器。"""

import math

from geometry.panda import ASSET, JOINTS, STRUCTURAL_FILTERS
from simctl.protocol import valid_id
from validation import kinematics as fk
from validation.handling import require, vector
from validation.verify import check_qp


SETUP = {"water": False, "contact_offset_m": [.0015], "handle_m": [-.103, 0., .078], "handle_width_m": .022, "spout_m": [.12, 0., .094],
         "com_m": [-.008, 0., .05], "inertia_kg_m2": [.00065, .00090, .00085], "drive": [6000., 100., 70.],
         "finger_mu": [1.8, 1.5], "combine": "max", "iterations": [32, 1], "body_iterations": [32, 1],
         "pad_patch_m": [[.006, .006], [.006, .006]], "finger_armature_kg": [.08, .08],
         "armature_kg_m2": [.02, .02, .005, .005, .005], "solver": "TGS", "stabilization": True}
# 与适配器分开维护验收常量。改变材质和求解步长需要单独标定，不能沿用本组空壶或带水成绩。
PBD = dict(density_kg_m3=1000., material_density_kg_m3=1000., friction=.1, surface_tension=.0074,
           viscosity=.0000017, cohesion=.01, damping=0., ccd=True, fluid_rest_offset_m=.002,
           iterations=8, neighborhood=96, speed_cap_m_s=3., fluid=True, self_collision=True)
CUP = {"path": "/World/SimCtl/Cup", "position_m": [.55, .25, 0.], "radius_m": .06, "height_m": .092}
DOWN = [0., 1., 0., 0.]


def check_model(model, start, seconds):
    """独立核对 36 个未知量、126 行约束、平滑代价。用二项式系数展开中点细分和导数差分。"""
    p = [[0.]*36 for _ in range(36)]
    rows = []
    h = [seconds/4, seconds/2, seconds/4]

    def difference(col, order, scale):
        return [scale*(-1)**(order-j+col)*math.comb(order, j-col) if col <= j <= col+order else 0.
                for j in range(36)]

    for axis, ranges in enumerate((((.42, .695), (.656, .695), (.42, .695)),
                                   ((-.265, -.195), (-.265, .265), (.195, .265)))):
        for k, duration in enumerate(h):
            base = 18*axis+6*k
            for i in range(6):
                lo, hi = ranges[k]
                if base % 18+i < 3:
                    lo = hi = start[axis]
                if base % 18+i >= 15:
                    lo = hi = (.43, .25)[axis]
                rows.append((difference(base+i, 0, 1.), lo, hi))
            for order, weight in ((1, .35), (2, 1.)):
                for i in range(6-order):
                    coeff = math.perm(5, order)/duration**order
                    data = difference(base+i, order, coeff)
                    if order == 2:
                        rows.append((data, -.7, .7))
                    for a in range(base+i, base+i+order+1):
                        for b in range(base+i, base+i+order+1):
                            p[a][b] += data[a]*data[b]*duration*weight/(50*(6-order))
            # 第 r 层左右端分别是前、后 r+1 个一阶差分按二项式加权的组合。
            for r in range(5):
                for left in ([0, 4-r] if r < 4 else [0]):
                    parts = [difference(base+left+j, 1, math.comb(r, j)*5/(2**r*duration)) for j in range(r+1)]
                    rows.append(([math.fsum(v) for v in zip(*parts)], -.29, .29))
        for k in (0, 1):
            edge = 18*axis+6*(k+1)
            for order in range(3):
                a = difference(edge-1-order, order, h[k]**(-order))
                b = difference(edge, order, -h[k+1]**(-order))
                rows.append(([x+y for x, y in zip(a, b)], 0., 0.))
    a, lo, hi = zip(*rows)
    require(set(model) == {"P", "q", "A", "l", "u", "offset"} and model["offset"] == 0
            and model["q"] == [0.]*36 and list(lo) == model["l"] and list(hi) == model["u"]
            and all(vector(row, 36) and math.dist(row, truth) < 1e-11
                    for field, expected in (("P", p), ("A", a))
                    for row, truth in zip(model[field], expected, strict=True)), "茶壶优化目标或约束被改写")


def curve(task, tick, field="controls"):
    """用逐级线性插值复原任一时刻的壶底水平位置，独立于规划器的 Bernstein 展开。"""
    for span, pts in zip(task["spans"], task[field], strict=True):
        if tick <= span:
            t = tick/span
            while len(pts) > 1:
                pts = [[x*(1-t)+y*t for x, y in zip(l, r)] for l, r in zip(pts, pts[1:])]
            return pts[0]
        tick -= span
    raise ValueError("参考时刻越界")


def _tip(task, f):
    # 壶嘴到掌心的相对位移为 (-223,0,87.4) 毫米，旋转中心固定在杯口上方。
    a = math.radians(task["request"].get("tilt_deg", 78))*f
    origin = .550+task["request"].get("offset_mm", -25)/1000
    return ([origin-.223*math.cos(a)+.0874*math.sin(a), .25, .19+.223*math.sin(a)+.0874*math.cos(a)],
            [0., math.cos(a/2), 0., -math.sin(a/2)])


def expected(task, i, tick):
    """独立重算本步目标，区分恒定壶嘴旋转、水平转运和一般平滑插值。"""
    end = task["phases"][i]
    arm = task["start"]
    prev = task["phases"][i-1] if i else {"hand_m": arm["hand_position_m"], "wxyz": arm["hand_quaternion_wxyz"],
                                         "width_m": sum(arm["finger_positions_m"])}
    n = end["steps"]
    t = min(1., tick/n)
    f = 10*t**3-15*t**4+6*t**5
    width = (1-f)*prev["width_m"]+f*end["width_m"]
    if end["name"] in ("outbound", "return"):
        if end["name"] == "outbound":
            x, y = curve(task, min(n, tick))
        else:
            x, y = curve(task, max(0, n-tick), "return_controls")
        return [x-.103, y, .3614], DOWN, width
    if end["name"] in ("tilt", "upright"):
        return *_tip(task, f if end["name"] == "tilt" else 1-f), width
    p = [(1-f)*x+f*y for x, y in zip(prev["hand_m"], end["hand_m"])]
    sign = -1 if math.dist(prev["wxyz"], end["wxyz"]) > math.sqrt(2) else 1
    q = [(1-f)*x+f*sign*y for x, y in zip(prev["wxyz"], end["wxyz"])]
    return p, [v/math.hypot(*q) for v in q], width


def _phases(task, xy, ticks):
    x, y = xy[0]-.103, xy[1]
    clear = ([.322, -.185, .505], DOWN)
    above, low, up = (([x, y, z], DOWN) for z in (.3314, .1814, .3614))
    far = ([.327, .25, .3614], DOWN)
    aim, tip = _tip(task, 0), _tip(task, 1)
    targets = (("clear", clear, 144), ("approach", above, 110), ("descend", low, 110), ("grasp", low, 66),
               ("lift", up, 135), ("outbound", far, ticks), ("align", aim, 100), ("tilt", tip, 300),
               ("pour", tip, 60), ("upright", aim, 300), ("raise", far, 100), ("return", up, ticks),
               ("lower", low, 135), ("release", low, 65), ("retreat", above, 110), ("settle", above, 30))
    for idx, (phase, (name, (p, q), steps)) in enumerate(zip(task["phases"], targets, strict=True)):
        require(phase["name"] == name and phase["steps"] == steps and phase["limit"] == steps+140
                and phase["width_m"] == (.078 if idx < 3 or idx >= 13 else .002 if task["tea_setup"]["water"] else .010)
                and vector(phase["hand_m"], 3) and math.dist(phase["hand_m"], p) < 1e-9
                and vector(phase["wxyz"], 4) and math.dist(phase["wxyz"], q) < 1e-9, "阶段、姿态或时长不符 "+name)


def _initial(task):
    arm, c, pot = task["start"], task["start_contacts"], task["start_payload"]
    wet = task["tea_setup"]["water"]
    require(type(wet) is bool, "水量设置必须明确")
    if "pitch_feedback" in task:
        require(wet and task["pitch_feedback"] == "grasp_pitch_v1", "含水倾角反馈模式未登记")
    if wet:
        obs, req = task["start_liquid"], task["request"]
        require(type(req["offset_mm"]) is int and -42 <= req["offset_mm"] <= 22
                and type(req["tilt_deg"]) is int and 60 <= req["tilt_deg"] <= 78
                and vector(task["pivot_m"], 3) and math.dist(task["pivot_m"], (.55+req["offset_mm"]/1000, .25, .19)) < 1e-9
                and type(task["substeps"]) is int and task["substeps"] == 4 and obs["physics_hz"] == 240
                and obs["ready"] is True and obs["count"] == 3443 and obs["outside_at_rest"] == 0
                and obs["step"] == 120 and obs["source"] == "positions_unsmoothed" and obs["cup"] == 0
                and obs["cup_m"] == CUP["position_m"] and obs["cup_wxyz"] == [1., 0., 0., 0.]
                and .009 <= obs["bounds_z_m"][0] <= obs["bounds_z_m"][1] <= .105, "装水、杯位或倾倒规格不符")
    else:
        require(not {"pivot_m", "start_liquid", "substeps"}.intersection(task), "空壶计划含其他任务字段")
    require(task["kind"] == "tea" and valid_id(task["plan_id"]) and task["start_step"] == 120
            and abs(task["start_time_s"]-(.5 if wet else 2.)) < 1e-5 and task["epoch"] >= 1 and task["revision"] >= 1
            and task["rotation_lead_steps"] == {"tilt": 8, "upright": 12}
            and task["frame"] == "world" and task["tool"] == "panda_hand"
            and task["engine"] == "cuMotion.RmpFlowController", "茶具任务起点或控制接口不正确")
    expected_setup = ({**SETUP, "water": True, "pbd": PBD, "pad_patch_m": [[.008, .008], [.008, .008]],
                       "iterations": [32, 4], "body_iterations": [32, 4]} if wet else SETUP)
    require(task["cup"] == CUP and task["tea_setup"] == expected_setup
            and math.dist(task["obstacle"]["center_m"], [.43, 0., .17]) < 1e-6
            and task["obstacle"]["size_m"] == [.10, .14, .34], "工作台、杯口或壶体参数不符")
    require(c["calibrated"] is True and c["self_collisions"] is True and c["closed_finger_hits"] > 0
            and c["structural_filters"] == [list(pair) for pair in STRUCTURAL_FILTERS] and c["probe_hits"] > 0
            and c["forbidden_count"] == 0 and not c["pairs"] and not c["error"], "接触证据未校准")
    outer = [-2.8973, 2.8973]
    limits = [outer, [-1.7628, 1.7628], outer, [-3.0718, -.0698], outer, [-.0175, 3.7525], outer]
    require(arm["asset_sha256"] == ASSET and arm["joints"] == list(JOINTS)
            and all(vector(arm[k], 7) for k in ("q_rad", "dq_rad_s", "speed_limits_rad_s", "command_rad"))
            and all(vector(v, 2) and math.dist(v, limit) < 1e-5 for v, limit in zip(arm["limits_rad"], limits, strict=True))
            and math.dist(arm["speed_limits_rad_s"], [2.175]*4+[2.61]*3) < 1e-5
            and math.dist(arm["command_rad"], [-1.168864, -.697393, .51759, -2.436634, .331971, 1.794827, -.04839]) < 1e-5
            and math.dist(arm["q_rad"], arm["command_rad"]) < .003 and max(map(abs, arm["dq_rad_s"])) < .03
            and vector(arm["finger_positions_m"], 2) and max(map(abs, arm["finger_positions_m"])) < .001,
            "关节起点或标定范围不一致")
    de, ae = fk.pose_error(fk.chain(arm["q_rad"], arm["finger_positions_m"])[8],
                           (arm["hand_position_m"], arm["hand_quaternion_wxyz"]))
    require(de < .0002 and ae < .001 and abs(math.hypot(*arm["hand_quaternion_wxyz"])-1) < 1e-6, "手掌起点不一致")
    require(pot["dynamic"] is True and pot["mass_kg"] == .24 and pot["path"] == "/World/SimCtl/Teapot"
            and pot["left_hits"] == pot["right_hits"] == 0 and pot["bench_hits"] > 0
            and pot["impulse_sum_ns"][:2] == [0., 0.] and pot["impulse_sum_ns"][2] > 0
            and math.dist(pot["position_m"], [.46, -.25, 0.]) < .0005 and abs(pot["wxyz"][0]) > .99999
            and abs(math.hypot(*pot["wxyz"])-1) < 1e-6 and math.hypot(*pot["velocity_m_s"]) < .001
            and math.hypot(*pot["omega_rad_s"]) < .01, "空壶不在稳定复位状态")
    return pot["position_m"][:2]


def profile(task):
    xy = _initial(task)
    req = task["request"]
    n, mode = req["seconds"], req["route"]
    wet = task["tea_setup"]["water"]
    fields = {"seconds", "route", "tilt_deg", "offset_mm"} if wet else {"seconds", "route"}
    require(set(req) == fields and type(n) is int and 4 <= n <= 10
            and task["spans"] == [n*15, n*30, n*15] and mode in ("legacy", "optimized"), "路线或时间不支持")
    _phases(task, xy, 60*n)
    controls = task["controls"]
    require(len(controls) == 3 and all(len(seg) == 6 and all(vector(pt, 2) for pt in seg)
                                      for seg in controls), "控制点缺失")
    keys = [xy, [.656, xy[1]], [.656, .25], [.43, .25]]
    fixed = [[x]*3+[y]*3 for x, y in zip(keys, keys[1:])]
    require(task["return_controls"] == fixed, "归位参考偏离两组共同基线")
    if mode == "optimized":
        opt = task["optimization"]
        check_model(opt["model"], xy, n)
        checked = check_qp(opt["model"], opt["solution"])
        require(checked["verdict"] == "passed" and checked["kind"] == "solution"
                and checked == opt["verification"], "数值证据不一致")
        require([pt[k] for k in (0, 1) for seg in controls for pt in seg] == opt["solution"]["x"], "控制点与解不符")
    else:
        require("optimization" not in task and controls == fixed,
                "旧途经点对照被改变")
    pts = [curve(task, step) for step in range(n*60+1)]
    gap = min(math.hypot(max(x-.596, .259-x, 0.), max(abs(y)-.132, 0.)) for x, y in pts)
    velocities = [[60*(b-a) for a, b in zip(p, q)] for p, q in zip(pts, pts[1:])]
    speed = max(math.hypot(*v) for v in velocities)
    accel = max(60*math.dist(a, b) for a, b in zip(velocities, velocities[1:]))
    require(math.dist(pts[0], xy) < 2e-6 and math.dist(pts[-1], [.43, .25]) < 2e-6 and gap >= .05999
            and speed < .29 and accel < .7, "参考端点、柱距、速度或加速度超限")
    return {"verdict": "passed", "scope": "pour_preview_only" if wet else "tea_preview_only", "route": mode, "seconds": n,
            "distance_m": sum(math.dist(a, b) for a, b in zip(pts, pts[1:])), "min_pot_gap_m": gap,
            "peak_speed_m_s": speed, "peak_acceleration_m_s2": accel}
