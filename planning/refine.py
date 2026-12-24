"""由上轮实测记录识别第一轴的响应滞后，保留原参考轨迹、时长和最终验收标准。"""

import math

from simctl.protocol import Fault, new_id
from .panda import DEGREE, sample


def refine(snapshot, prior, request_id):
    """拟合 u - q ≈ τ·dq。仅允许从同一试验起点重跑一次，禁止把修订结果递归放大。"""
    old = prior.get("trajectory", {})
    if (not old or old.get("compensation") or prior.get("verification", {}).get("verdict") != "passed"
            or old.get("joint") != "panda_joint1" or not prior.get("samples")):
        raise Fault("BAD_BASELINE", "需要同一实例上已验收的未补偿跟踪记录")
    if (snapshot.get("timeline") != "paused" or not snapshot.get("scene_valid")
            or snapshot.get("robot") != old["start"] or snapshot["revision"] != old["revision"]):
        raise Fault("START_CHANGED", "当前姿态、资产或场景与原起点不符，复位后重新读取")
    # 使用运动段，丢弃静止段和极小速度，防止测量噪声主导估计。
    pairs = [(s["dq_rad_s"][0], s["command_rad"][0] - s["q_rad"][0])
             for s in prior["samples"][:old["motion_steps"]] if abs(s["dq_rad_s"][0]) >= 0.02]
    if len(pairs) < 30:
        raise Fault("INSUFFICIENT_MOTION", "有效运动样本不足以估计滞后")
    tau = math.fsum(x * y for x, y in pairs) / math.fsum(x * x for x, _ in pairs)
    residual = math.sqrt(math.fsum((y - tau * x) ** 2 for x, y in pairs) / len(pairs))
    if not 0 < tau <= 0.22 or residual > 0.01:
        raise Fault("MODEL_MISMATCH", "一阶近似不适用，未生成控制量", lag_s=tau, residual_rad=residual)
    # 对原始参考 r 使用 u = r + τ·dr/dt，导数由 Bernstein 控制点差分精确表示。
    points = old["optimization"]["solution"]["x"]
    velocity = [DEGREE * (b - a) / old["seconds"] for a, b in zip(points, points[1:])]
    n = old["motion_steps"]
    reference = old["reference_rad"]
    commands = [round(r + tau * sample(velocity, k / n), 10) for k, r in enumerate(reference)]
    return {**old, "plan_id": new_id(), "start_step": snapshot["physics_step"],
            "positions_rad": commands, "compensation": {
                "source_request_id": request_id, "lag_s": tau, "samples": len(pairs),
                "residual_rmse_rad": residual, "method": "first_order_feedforward"}}
