"""把用户给出的世界目标变成阶段契约。各阶段靠实测状态放行，时长只约束参考输入。"""

import math

from geometry.clearance import PARK
from geometry.panda import ASSET, JOINTS
from simctl.protocol import Fault, new_id
from .carry import route
from .panda import make_problem


def _phase(name, position, rotation, width, steps, extra=145):
    return {"name": name, "hand_m": list(position), "wxyz": list(rotation),
            "width_m": width, "steps": steps, "limit": steps+extra}


def _carry_length(source, target, ticks, solve):
    """沿水平线优化标量路程。对 12 次曲线的所有导数控制点限速、限加速度。

    只限定参考信号。载荷是否滑落、实际运动是否完成，须由物理读数另行证明。
    """
    distance = math.dist(source, target)
    if distance < .06:
        raise Fault("TOO_CLOSE", "搬运对照要求两点至少相距 6 厘米")
    duration = ticks/60
    model = make_problem(distance, duration, .28, acceleration=.75)
    result = solve(model)
    if result["verification"]["verdict"] != "passed":
        raise Fault("UNVERIFIED_PLAN", "搬运模型求解结果缺少证据")
    if result["solution"]["status"] != "solved":
        raise Fault("INFEASIBLE_PLAN", "当前平移时长不能满足参考速度与加速度约束，可延长时长重算",
                    distance_m=distance, seconds=duration, model=model, solution=result["solution"],
                    verification=result["verification"])
    return {"distance_m": distance, "model": model, **result}


def make_task(view, op, args, solve, *, continuation=None):
    """输入暂停时的完整视图和协议已校验的参数。返回无副作用预览，不调用 Kit。"""
    kind = op.split(".")[1]
    arm, contacts = view.get("robot"), view.get("contacts", {})
    if (not view.get("scene_valid") or view.get("timeline") != "paused" or not arm
            or arm.get("asset_sha256") != ASSET or tuple(arm["joints"]) != JOINTS
            or not contacts.get("calibrated") or contacts.get("forbidden_count")):
        raise Fault("ROBOT_NOT_READY", "需要暂停的标定工作台和有效接触信号")
    if continuation is None and kind in {"pick", "grip"} and (view.get("tracking") or {}).get("fault"):
        raise Fault("RESET_REQUIRED", "抓放任务发生中断，先观察并明确复位，禁止从中途继续")
    if kind != "grip" and not view.get("rmpflow", {}).get("ready"):
        raise Fault("RMP_UNAVAILABLE", "当前构建未就绪，请查看 RMPflow 诊断", diagnostic=view.get("rmpflow"))
    if (kind != "pick" or args.get("dynamic")) and math.dist(view["obstacle"]["center_m"][:2], PARK) > 1e-5:
        raise Fault("POST_ACTIVE", "位姿或动态试验要求先用 obstacle park 停放立柱")
    if max(map(abs, arm["dq_rad_s"])) > .03:
        raise Fault("NOT_AT_REST", "关节尚未稳定，先检查暂停原因")
    task = {"kind": kind, "request": args, "plan_id": new_id(), "start": arm,
            "start_step": view["physics_step"], "start_time_s": view["sim_time_s"],
            "start_contacts": contacts, "obstacle": view["obstacle"], "epoch": view["epoch"],
            "revision": view["revision"], "frame": "world", "tool": "panda_hand",
            "engine": "PhysX" if kind == "grip" else "cuMotion.RmpFlowController",
            "correction": kind != "grip" and args.get("correction", "on") == "on"}
    here = arm["hand_position_m"]
    if kind == "pose":
        x, y, z = args["position"]
        if not (.22 <= x <= .65 and abs(y) <= .38 and .18 <= z <= .68
                and math.hypot(x, y, z-.333) < .72):
            raise Fault("OUT_OF_WORKSPACE", "手掌目标在当前试验工作区之外")
        q = args["orientation"]
        q = [v/math.hypot(*q) for v in q]
        if max(map(abs, arm["finger_positions_m"])) > .001:
            raise Fault("GRIPPER_CHANGED", "空载位姿对照要求闭合夹爪")
        task["phases"] = [_phase("pose", (x, y, z), q, 0., round(60*args["seconds"]), 210)]
        return task

    # 物块只在独立抓取舞台出现，起点只能来自读回的刚体，禁止以预置坐标替代。
    block = view.get("payload")
    if continuation is not None:
        # 在空中接续时，只有经逐步复核的原停点才能替代普通抓放的台面起点。
        task["continuation"] = continuation
    elif (not block or not block.get("dynamic") or not block["bench_hits"]
            or abs(block["position_m"][2]-.023) > .002 or math.hypot(*block["velocity_m_s"]) > .01
            or math.hypot(*block["omega_rad_s"]) > .12 or abs(block["wxyz"][0]) < .998
            or here[2] < .21 or any(abs(x) > .005 for x in block["finger_speed_m_s"])):
        raise Fault("PAYLOAD_NOT_READY", "物块未稳定平放、夹爪未停稳或手掌过低，需检查现场或复位")
    if not view.get("pick_setup") or not block.get("impulse_sum_ns"):
        raise Fault("PAYLOAD_NOT_READY", "缺少抓放场景标定或接触冲量")
    task["pick_setup"] = view["pick_setup"]
    task["start_payload"] = block
    if kind == "grip":
        task["phases"] = [_phase("grip", here, arm["hand_quaternion_wxyz"], args["width"], 60, 150)]
        return task

    if continuation is None:
        x, y, z = block["position_m"]
    else:
        # 起点的水平投影来自实际手掌。原台面高度决定抬升、下降和松手目标。
        x, y = here[:2]
        z = continuation["origin_m"][2]
    u, v = args["to"]
    # 两指联动。夹紧量是目标开度比物块宽度小的总量，实际开度应由接触决定。
    closed = .05-args["compression"]
    move = round(60*args["seconds"])
    # 指根位于局部 +Z 58.4 毫米，向前 45 毫米为指垫工作点。朝下时手掌比物体中心高 103.4 毫米。
    task["grasp_offset_m"] = .1034
    down = [0., 1., 0., 0.]
    low = z+task["grasp_offset_m"]
    high = low+args["lift"]
    ready, goal = (x, y, high), (u, v, high)
    legs = route(task, ready, goal, move, lambda a, b, n: _carry_length(a, b, n, solve))
    if len(legs) == 1:
        task["optimization"] = legs[0][3]
    else:
        task["segments"] = [{"phase": name, "optimization": result} for name, _, _, result in legs]
    take = (x, y, low)
    # 在台面上方几毫米松开，留给重力和真实碰撞解算最后一小段。
    place = (u, v, low+.006)
    # 跨柱后的冗余轴仍可能慢速回中。给下降、撤离增加等待上限，保留速度阈值和连续十步要求。
    settle = 260 if len(legs) > 1 else 145
    initial_phases = [] if continuation is not None else [
        _phase("approach", ready, down, .076, 130),
        _phase("descend", take, down, .076, 100),
        _phase("close", take, down, closed, 54, 100),
        _phase("lift", ready, down, closed, 100),
    ]
    task["phases"] = [
        *initial_phases,
        *[_phase(name, point, down, closed, n) for name, point, n, _ in legs],
        _phase("lower", place, down, closed, 100, settle),
        _phase("release", place, down, .076, 56, 120),
        _phase("retreat", goal, down, .076, 96, settle),
    ]
    return task
