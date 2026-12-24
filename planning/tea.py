"""空壶及带水倒茶的目标与参考。预览只生成数据，执行和验收都不能根据结果偷偷改变目标。"""

import math

from geometry.panda import ASSET, JOINTS
from geometry.tea import CUP, DEST, HANDLE, MASS, PAD, PIVOT, POST, POT, SIZE, SPOUT, TILT_DEG
from simctl.protocol import Fault, new_id
from .tea_route import position, route


def _hand(pot, angle=0.):
    # 机械臂初始向下，指垫到手掌原点有 103.4 mm 偏置。倾倒时用同一个绕 Y 轴的旋转。
    x, y, z = pot
    c, s = math.cos(angle), math.sin(angle)
    dx, dz = HANDLE[0], HANDLE[2]+PAD
    return [x+c*dx+s*dz, y, z-s*dx+c*dz], [0., math.cos(angle/2), 0., -math.sin(angle/2)]


def _tilted(angle, pivot=PIVOT):
    """每一步先固定壶嘴的世界坐标，再反算手腕位置，避免直线插值令壶嘴扫出杯口。"""
    c, s = math.cos(angle), math.sin(angle)
    x, _, z = SPOUT
    return _hand((pivot[0]-c*x-s*z, pivot[1], pivot[2]+s*x-c*z), angle)


def plan_tea(view, args, solve):
    """两种路线都从复位后实测状态出发。拒绝对中途暂停的夹持现场发起另一轮抓取。"""
    arm, pot, hits = view.get("robot"), view.get("payload"), view.get("contacts") or {}
    wet = "offset_mm" in args
    if (view.get("scene") != ("pour" if wet else "tea") or not view.get("scene_valid") or view.get("manual")
            or view.get("timeline") != "paused" or not arm or not pot or not hits.get("calibrated")
            or hits.get("forbidden_count") or not view.get("rmpflow", {}).get("ready")
            or tuple(arm["joints"]) != JOINTS or arm["asset_sha256"] != ASSET):
        raise Fault("ROBOT_NOT_READY", "需要匹配的茶具工作台、有效接触信号和可用的控制器")
    if (view["physics_step"] != 120 or (view.get("tracking") or {}).get("fault")
            or not pot["dynamic"] or pot["mass_kg"] != MASS or not pot["bench_hits"]
            or abs(pot["wxyz"][0]) < .99999 or math.hypot(*pot["velocity_m_s"]) > .001
            or math.hypot(*pot["omega_rad_s"]) > .01 or max(map(abs, arm["dq_rad_s"])) > .03
            or math.dist(pot["position_m"], (*POT[:2], 0.)) > .0005):
        raise Fault("RESET_REQUIRED", "请先观察当前茶具。需要重新试验时，显式复位至标定起点")
    liquid = view.get("liquid") or {}
    if wet and (liquid.get("ready") is not True or liquid.get("step") != view["physics_step"] or liquid.get("cup") != 0
                or liquid.get("count") != 3443 or liquid.get("outside_at_rest") != 0 or liquid.get("physics_hz") != 240
                or liquid.get("source") != "positions_unsmoothed"):
        raise Fault("LIQUID_NOT_READY", "物理粒子未初始化、静置时已经漏水或起点证据不全")
    if (view["tea_setup"]["water"] is not wet or math.dist(view["cup"]["position_m"], CUP) > 1e-6
            or math.dist(view["obstacle"]["center_m"], POST) > 1e-6 or tuple(view["obstacle"]["size_m"]) != SIZE):
        raise Fault("SCENE_CHANGED", "茶具或立柱已变化，本次对照失效")
    start = pot["position_m"][:2]
    path = route(start, args, solve)
    # 两组使用同一套归位参考。只改变带载去程，自变量不会混入返程路线的差异。
    path["return_controls"] = route(start, {**args, "route": "legacy"}, solve)["controls"]
    task = {"kind": "tea", "plan_id": new_id(), "request": dict(args), "frame": "world", "tool": "panda_hand",
            "rotation_lead_steps": {"tilt": 8, "upright": 12},
            "engine": "cuMotion.RmpFlowController", "epoch": view["epoch"], "revision": view["revision"],
            "start": arm, "start_step": view["physics_step"], "start_time_s": view["sim_time_s"],
            "start_payload": pot, "cup": view["cup"], "obstacle": view["obstacle"], "start_contacts": hits,
            "tea_setup": view["tea_setup"], **path}
    if wet:
        # 含水任务的瞄准点相对当前杯心给出，偏移只影响对准和绕壶嘴旋转。其余路线保持可比。
        task["pitch_feedback"] = "grasp_pitch_v1"
        task["start_liquid"] = liquid
        task["substeps"] = liquid["physics_hz"]//60
        task["pivot_m"] = [view["cup"]["position_m"][0]+args["offset_mm"]*.001, CUP[1], PIVOT[2]]
    phases = task["phases"] = []

    def add(name, pose, width, ticks):
        p, q = pose
        phases.append({"name": name, "hand_m": p, "wxyz": q, "width_m": width, "steps": ticks, "limit": ticks+140})

    grasp = _hand((*start, 0.))
    above = _hand((*start, .15))
    loaded = _hand((*start, .18))
    pivot = task.get("pivot_m", PIVOT)
    aim, tipped = _tilted(0., pivot), _tilted(math.radians(args.get("tilt_deg", TILT_DEG)), pivot)
    # 在取壶侧的高位打开夹爪并消除起始沉降偏差，再靠近把手。
    add("clear", ([.322, -.185, .505], [0., 1., 0., 0.]), .078, 144)
    add("approach", above, .078, 110)
    add("descend", grasp, .078, 110)
    # 22 毫米宽的把手实测保持开度约 22 毫米。含水试验增大夹紧预载，应对重心偏置的扭矩。
    # 主动指刚度 6000 N/m，名义预载为 6000×(.022-.002)/2 = 60 N，仍受 70 N 限幅。
    closed = .002 if wet else .010
    add("grasp", grasp, closed, 66)
    add("lift", loaded, closed, 135)
    add("outbound", _hand(DEST), closed, sum(path["spans"]))
    add("align", aim, closed, 100)
    add("tilt", tipped, closed, 300)
    add("pour", tipped, closed, 60)
    add("upright", aim, closed, 300)
    add("raise", _hand(DEST), closed, 100)
    add("return", loaded, closed, sum(path["spans"]))
    add("lower", grasp, closed, 135)
    add("release", grasp, .078, 65)
    add("retreat", above, .078, 110)
    add("settle", above, .078, 30)
    return task


def pitch_feedback(phase, previous, correction, orientation):
    """根据上一控制步的实测夹持偏转，得到下一步的校正角和手腕吸引姿态。

    壶轴取局部 +Z，手掌向下所以取 -Z。在世界 XZ 平面比较，消除整条手臂
    正在倾转的影响。角度单位为弧度，修正只发给手腕，原始参考、碰撞和验收不变。
    """
    if phase not in ("tilt", "pour", "upright", "raise"):
        return 0., orientation
    step = math.radians(.05)
    if phase == "raise":
        # 回正后用不超过半秒卸掉补偿，防止以带偏置的姿态开始返程。
        correction = math.copysign(max(0., abs(correction)-step), correction)
    else:
        def axis(w, i, j, k):
            # 与单位四元数的 R[0,2]、R[2,2] 同比例，atan2 会抵消归一化因子。
            return 2*(i*k+w*j), w*w-i*i-j*j+k*k

        x, y, z, w = previous["links_xyzw_e7"][8][3:]
        hx, hz = axis(w, x, y, z)
        px, pz = axis(*previous["payload"]["wxyz"])
        if min(math.hypot(hx, hz)*1e-14, math.hypot(px, pz)) < .95:
            raise Fault("TILT_SENSOR", "壶或手掌的倾转轴已离开标定平面")
        error = math.atan2(hx*pz-hz*px, -hx*px-hz*pz)
        # 小偏转保留在接触裕度内。每秒 60 次反馈，每次最多 0.05°，总量不超过 1.5°。
        amount = min(math.radians(1.5), max(0., abs(error)-math.radians(1.25)))
        change = (math.copysign(amount, error)-correction)/12
        correction += max(-step, min(step, change))
    # 左乘世界 Y 轴上的反向小旋转。该段向下手掌的四元数只有 X、Z 分量。
    c, s = math.cos(correction/2), math.sin(correction/2)
    _, x, _, z = orientation
    return correction, [0., c*x-s*z, 0., s*x+c*z]


def reference(task, index, tick):
    """给定阶段索引和该段从 1 开始的物理步，返回手掌目标、姿态和指间目标宽度。"""
    phases = task["phases"]
    phase = phases[index]
    start = task["start"]
    prior = phases[index-1] if index else {"hand_m": start["hand_position_m"], "wxyz": start["hand_quaternion_wxyz"],
                                         "width_m": sum(start["finger_positions_m"])}
    name, count = phase["name"], phase["steps"]
    t = min(tick/count, 1.)
    u = t**3*(10-15*t+6*t*t)
    width = prior["width_m"]+u*(phase["width_m"]-prior["width_m"])
    if name in ("outbound", "return"):
        k = min(tick, count)
        controls = task["controls"] if name == "outbound" else task["return_controls"]
        xy = position(controls, task["spans"], k if name == "outbound" else count-k)
        p, q = _hand((*xy, .18))
    elif name in ("tilt", "upright"):
        p, q = _tilted(math.radians(task["request"].get("tilt_deg", TILT_DEG))*(u if name == "tilt" else 1-u),
                       task.get("pivot_m", PIVOT))
    else:
        p = [a+(b-a)*u for a, b in zip(prior["hand_m"], phase["hand_m"])]
        sign = 1 if sum(x*y for x, y in zip(prior["wxyz"], phase["wxyz"])) >= 0 else -1
        q = [x*(1-u)+sign*y*u for x, y in zip(prior["wxyz"], phase["wxyz"])]
        q = [x/math.hypot(*q) for x in q]
    return p, q, width
