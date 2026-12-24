"""七轴同步轨迹。每段通过共同的进度变量求解，关节始终在该段两构型之间同步变化。"""

import hashlib
import math

from geometry.panda import ASSET, HAND, JOINTS, STRUCTURAL_FILTERS, forward
from simctl.protocol import Fault, encode, new_id
from .panda import DEGREE, HOLD_STEPS, HZ, MAX_SPEED, make_problem, sample
from .routes import inside, interpolate, route


def start_state(view):
    """需要静止的实测起点、完整的碰撞报告通路和同一份资产标定。"""
    a = view.get("robot")
    if not a or view.get("timeline") != "paused" or not view.get("scene_valid"):
        raise Fault("ROBOT_NOT_READY", "七轴规划要求暂停且有效的 Panda 工作台")
    if a["joints"] != list(JOINTS) or a["asset_sha256"] != ASSET:
        raise Fault("JOINT_MISMATCH", "受测资产或关节顺序不一致")
    contacts = view.get("contacts", {})
    if (not contacts.get("calibrated") or contacts.get("forbidden_count") != 0
            or not contacts.get("probe_hits") or not contacts.get("closed_finger_hits")
            or not contacts.get("self_collisions") or "obstacle" not in view
            or contacts.get("structural_filters") != [list(pair) for pair in STRUCTURAL_FILTERS]):
        raise Fault("CONTACT_UNAVAILABLE", "缺少接触报告校验或障碍实测位置")
    if max(map(abs, a["finger_positions_m"])) > .001:
        raise Fault("GRIPPER_CHANGED", "当前几何仅验证空载闭合双指")
    if (max(map(abs, a["dq_rad_s"])) > .02
            or max(abs(x-y) for x, y in zip(a["q_rad"], a["command_rad"])) > .01):
        raise Fault("NOT_AT_REST", "实测关节尚未停稳")
    return a


def _segment(begin, end, seconds, arm, solve):
    # q_i(t) = a_i + (b_i-a_i)*s(t)/L。L 为最大关节位移，故最紧的分量限制整条曲线。
    delta = [b-a for a, b in zip(begin, end)]
    length = max(map(abs, delta))
    if length < 1e-5:
        raise Fault("NO_MOTION", "起点与目标驱动角过于接近")
    speed = min(min(MAX_SPEED, limit)*length/abs(d)
                for d, limit in zip(delta, arm["speed_limits_rad_s"]) if d)
    model = make_problem(length, seconds, speed)
    out = solve(model)
    if out["verification"]["verdict"] != "passed":
        raise Fault("UNVERIFIED_PLAN", "该段未通过数值复核", evidence=out)
    if out["solution"]["status"] != "solved":
        raise Fault("INFEASIBLE_PLAN", "指定时长不满足逐轴速度或加速度限制", evidence=out)
    return {"from_rad": begin, "to_rad": end, "steps": int(HZ*seconds),
            "model_sha256": hashlib.sha256(encode(model)).hexdigest(), "model": model,
            "optimization": out}


def _sample(segments, lags):
    """分段采样只保留一次交点。滞后修正只改变驱动目标，参考样本仍按原始进度计算。"""
    references, drives = [], []
    for leg in segments:
        a, b = leg["from_rad"], leg["to_rad"]
        length = max(abs(x-y) for x, y in zip(a, b))
        x, steps = leg["optimization"]["solution"]["x"], leg["steps"]
        v = [DEGREE * (y-z) * HZ / steps for z, y in zip(x, x[1:])]
        for k in range(int(bool(references)), steps+1):
            s = sample(x, k / steps) / length
            ds = sample(v, k / steps) / length
            ref = interpolate(a, b, s)
            references.append([round(val, 10) for val in ref])
            drives.append([round(r + lag*(j-i)*ds, 10) for r, lag, i, j in zip(ref, lags, a, b)])
    return references, drives


def plan(view, args, solve):
    arm = start_state(view)
    q, u = arm["q_rad"], arm["command_rad"]
    if args["mode"] == "delta":
        # 没有要求运动的轴保持原目标，避免抵消静止时的重力偏差而悄悄改变关节。
        goal = [x+d if d else y for x, d, y in zip(q, args["angles"], u, strict=True)]
    else:
        goal = list(args["angles"])
    diff = [y-x for x, y in zip(q, goal)]
    if not all(inside(row, arm["limits_rad"]) for row in (q, u, goal)):
        raise Fault("JOINT_LIMIT", "起点或终点违反关节限位余量", goal_rad=goal)
    if not .01 - 1e-8 <= max(map(abs, diff)) <= 1.6 + 1e-8:
        raise Fault("SPAN_LIMIT", "单次七轴最大位移须在 0.01 至 1.6 弧度")
    post = view["obstacle"]["center_m"][:2]
    points, audit = route(arm, goal, post, args["route"], args["seconds"])
    duration = args["seconds"] / (len(points)-1)
    segments = [_segment(x, y, duration, arm, solve) for x, y in zip(points, points[1:])]
    refs, commands = _sample(segments, [0.]*7)
    path = [[round(v, 8) for v in forward(row, arm["finger_positions_m"])[HAND][0]] for row in refs]
    return {"kind": "panda7", "plan_id": new_id(), "joints": arm["joints"], "delta_rad": diff,
            "goal_rad": goal, "request": args, "seconds": args["seconds"], "hz": HZ,
            "motion_steps": len(refs)-1, "hold_steps": HOLD_STEPS, "start": arm,
            "start_step": view["physics_step"], "obstacle": view["obstacle"], "route": audit,
            "start_contacts": view["contacts"],
            "segments": segments, "reference_rad": refs, "positions_rad": commands, "hand_path_m": path}


def _fit(samples, i):
    """仅在运动样本充分时拟合该轴的 u-q≈τ·dq。静止轴或不适合一阶模型的轴保持原样。"""
    rows = [(s["dq_rad_s"][i], s["command_rad"][i] - s["q_rad"][i]) for s in samples
            if abs(s["dq_rad_s"][i]) >= .02]
    info = {"joint": JOINTS[i], "samples": len(rows), "lag_s": 0.0, "used": False}
    if len(rows) < 30:
        return {**info, "reason": "insufficient_motion"}
    tau = math.fsum(x*y for x, y in rows) / math.fsum(x*x for x, _ in rows)
    rms = math.sqrt(math.fsum((y-tau*x)**2 for x, y in rows) / len(rows))
    info.update(estimate_s=tau, residual_rmse_rad=rms)
    if not 0 < tau <= .22 or rms > .01:
        return {**info, "reason": "model_mismatch"}
    return {**info, "used": True, "lag_s": tau}


def refine(view, prior, request_id):
    arm = start_state(view)
    old = prior.get("trajectory", {})
    if (old.get("kind") != "panda7" or old.get("compensation") or not prior.get("samples")
            or prior.get("verification", {}).get("verdict") != "passed"):
        raise Fault("BAD_BASELINE", "仅能用已验收的七轴原始执行记录修订一次")
    if (arm != old["start"] or old["revision"] != view["revision"]
            or view["obstacle"] != old["obstacle"]):
        raise Fault("START_CHANGED", "复位后应与原起点、障碍和场景修订号一致")
    rows = prior["samples"][:old["motion_steps"]]
    axes = [_fit(rows, i) for i in range(7)]
    if not any(a["used"] for a in axes):
        raise Fault("MODEL_MISMATCH", "没有足够的可信运动样本", axes=axes)
    _, commands = _sample(old["segments"], [a["lag_s"] for a in axes])
    return {**old, "plan_id": new_id(), "start_step": view["physics_step"],
            "start_contacts": view["contacts"], "positions_rad": commands, "compensation": {"source_request_id": request_id,
            "method": "independent_first_order", "axes": axes}}
