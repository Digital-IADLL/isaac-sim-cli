"""固定工作台上的 Panda 第一轴试验，其他六轴沿用原驱动目标。"""

import hashlib
import math

from simctl.protocol import Fault, encode, new_id


DEGREE = 12
HZ = 60
HOLD_STEPS = 90
MAX_SPEED = 0.55
MAX_ACCEL = 1.25
MARGIN = 0.05


def make_problem(delta, seconds, speed, acceleration=MAX_ACCEL):
    """求单个标量位移的 Bézier 控制点。关节输入弧度，搬运直线段输入米，导数限值须使用相同单位。
    导数也是 Bézier 曲线，约束所有导数控制点即可限制整段。

    令起点、终点各三个控制点重合，保证两端角速度和角加速度为零。
    目标是二阶差分的平方和，OSQP 的标准形式有 1/2，所以 P = 2 D₂ᵀ D₂。
    """
    d = DEGREE
    basis = [[int(i == j) for j in range(d + 1)] for i in range(d + 1)]

    def diff(rows):
        return [[b - a for a, b in zip(left, right)] for left, right in zip(rows, rows[1:])]

    first = diff(basis)
    second = diff(first)
    p = [[2 * sum(r[i] * r[j] for r in second) for j in range(d + 1)] for i in range(d + 1)]
    anchors = basis[:3] + basis[-3:]
    fixed = [0.0] * 3 + [delta] * 3
    dv = speed * seconds / d
    da = acceleration * seconds**2 / (d * (d - 1))
    lo, hi = (-dv, 0) if delta < 0 else (0, dv)
    return {"P": p, "q": [0.0] * (d + 1), "offset": 0.0,
            "A": anchors + first + second,
            "l": fixed + [lo] * d + [-da] * (d - 1),
            "u": fixed + [hi] * d + [da] * (d - 1)}


def sample(points, t):
    """de Casteljau 递推在 [0,1] 内只做凸组合，避免把关节量转到末端再逆解。"""
    row = list(points)
    while len(row) > 1:
        row = [(1 - t) * a + t * b for a, b in zip(row, row[1:])]
    return row[0]


def plan(snapshot, delta, seconds, solve):
    """以实测快照和当前驱动目标为输入，仅返回预览数据。此处没有写关节的权限。"""
    arm = snapshot.get("robot")
    if not arm or snapshot["timeline"] != "paused" or not snapshot["scene_valid"]:
        raise Fault("ROBOT_NOT_READY", "请暂停并复位到受测 Panda 场景")
    if arm["joints"] != [f"panda_joint{i}" for i in range(1, 8)]:
        raise Fault("JOINT_MISMATCH", "关节顺序或数量不符")
    q, targets = arm["q_rad"], arm["command_rad"]
    if max(map(abs, arm["dq_rad_s"])) > 0.02 or max(abs(x - y) for x, y in zip(q, targets)) > 0.01:
        raise Fault("NOT_AT_REST", "关节尚未稳定，先保持当前目标或复位")
    # 使用实测角加上目标增量。首个指令从当前驱动目标连续接入，避免切换时产生跳变。
    goal = q[0] + delta
    for i, (lo, hi) in enumerate(arm["limits_rad"]):
        for value in (q[i], targets[i], goal if i == 0 else targets[i]):
            if not lo + MARGIN <= value <= hi - MARGIN:
                raise Fault("JOINT_LIMIT", "起点或目标超出本次试验保留余量", joint=arm["joints"][i])
    speed = min(MAX_SPEED, arm["speed_limits_rad_s"][0])
    model = make_problem(goal - targets[0], seconds, speed)
    out = solve(model)
    solution = out["solution"]
    if out["verification"]["verdict"] != "passed":
        raise Fault("UNVERIFIED_PLAN", "求解结果未通过独立检查", evidence=out)
    if solution["status"] != "solved":
        raise Fault("INFEASIBLE_PLAN", "给定时长内没有合规解，可增大时长或减小角度", evidence=out)
    knots = solution["x"]
    count = HZ * seconds
    values = [round(targets[0] + sample(knots, j / count), 10) for j in range(count + 1)]
    if not all(math.isfinite(v) for v in values):
        raise Fault("UNVERIFIED_PLAN", "求解后的轨迹含非有限数值")
    return {"plan_id": new_id(), "model_sha256": hashlib.sha256(encode(model)).hexdigest(),
            "model": model, "joint": arm["joints"][0], "delta_rad": delta, "goal_rad": goal,
            "hz": HZ, "motion_steps": count, "hold_steps": HOLD_STEPS, "seconds": seconds,
            "velocity_bound_rad_s": speed, "acceleration_bound_rad_s2": MAX_ACCEL,
            "start_step": snapshot["physics_step"], "start": arm,
            "reference_rad": values, "positions_rad": values, "optimization": out}
