"""独立校验求解器和物理证据。这里不导入 OSQP、NumPy 或 Kit。"""

import json
import math
import sys


def finite(x):
    return type(x) in (int, float) and abs(x) <= 1e100 and math.isfinite(x)


def dot(a, b):
    return math.fsum(x * y for x, y in zip(a, b, strict=True))


def check_qp(model, result, tol=1e-6):
    """由原始系数重算可行性与一阶最优条件。无解时独立核对分离证书。"""
    p, q, a, lo, hi = (model[key] for key in ("P", "q", "A", "l", "u"))
    n, m = len(q), len(a)

    def vector(name, size):
        v = result.get(name)
        return v if isinstance(v, list) and len(v) == size and all(map(finite, v)) else None

    missing = {"verdict": "insufficient", "reason": "缺少可校验的数值解或不可行证书"}
    if result.get("status") == "primal infeasible":
        v = vector("certificate", m)
        if v is None:
            return missing
        # 先统一证书尺度，避免接近零的无效向量靠极大的约束系数蒙混过关。
        scale = max(map(abs, v))
        if not scale:
            return {"verdict": "failed", "reason": "零向量无法证明不可行"}
        v = [item / scale for item in v]
        # 无穷端的微小数值噪声必须先截成零，再用同一个向量重算残差和上界。
        v = [0.0 if abs(item) <= tol and (hi[i] if item > 0 else lo[i]) is None else item
             for i, item in enumerate(v)]
        residual = max(abs(dot(col, v)) for col in zip(*a, strict=True))
        support = 0.0
        for i, value in enumerate(v):
            bound = hi[i] if value > 0 else lo[i]
            if bound is None and abs(value) > tol:
                return {"verdict": "failed", "reason": "不可行证书方向与无界区间冲突"}
            if bound is not None:
                support += value * bound
        valid = residual <= tol and support < -tol
        return {"verdict": "passed" if valid else "failed", "kind": "infeasible",
                "certificate_residual": residual, "support_upper": support}

    if result.get("status") != "solved":
        return missing
    x, y = vector("x", n), vector("dual", m)
    if x is None or y is None or not finite(result.get("objective")):
        return missing
    primal = complement = 0.0
    for row, l, u, mult in zip(a, lo, hi, y, strict=True):
        value = dot(row, x)
        if l is not None:
            primal = max(primal, l - value)
        if u is not None:
            primal = max(primal, value - u)
        bound = u if mult > 0 else l
        complement = max(complement, abs(mult) if bound is None else abs(mult * (value - bound)))
    px = [dot(row, x) for row in p]
    stationarity = max(abs(px[i] + q[i] + dot(col, y)) for i, col in enumerate(zip(*a, strict=True)))
    objective = 0.5 * dot(px, x) + dot(q, x) + model["offset"]
    objective_error = abs(objective - result["objective"])
    passed = max(primal, stationarity, complement, objective_error) <= tol
    return {"verdict": "passed" if passed else "failed", "kind": "solution",
            "max_violation": primal, "stationarity": stationarity, "complementarity": complement,
            "objective": objective, "objective_error": objective_error, "tolerance": tol}


def check_drop(samples, end_step, expected_z=0.2):
    """必须连续 10 个不同的物理步均稳定。缺失、重复或跨轮记录不能补成通过。"""
    missing = {"verdict": "insufficient", "reason": "缺少末尾连续 10 步的高度或速度"}
    if not isinstance(samples, list) or len(samples) < 10 or type(end_step) is not int or end_step < 10:
        return missing
    window = samples[-10:]
    for i, row in enumerate(window):
        if (not isinstance(row, dict) or type(row.get("step")) is not int
                or row["step"] != end_step - 9 + i or type(row.get("epoch")) is not int
                or row["epoch"] != window[0].get("epoch") or not finite(row.get("z_m"))
                or not finite(row.get("vz_m_s"))):
            return missing
    height = max(abs(item["z_m"] - expected_z) for item in window)
    speed = max(abs(item["vz_m_s"]) for item in window)
    # 上边界 0.21 的二进制表示可能使差值略大于 0.01，速度仍采用严格小于。
    return {"verdict": "passed" if height <= 0.01 + 1e-12 and speed < 0.01 else "failed",
            "first_step": end_step - 9, "last_step": end_step,
            "max_height_error_m": height, "max_vertical_speed_m_s": speed}


def compare_fall(samples, *, hz=60, gravity=9.81, height=2.0):
    """对照首半秒无接触时的自由落体。区分半隐式欧拉的离散化误差和异常状态。

    此处的方程与输入来自已知测试场景。连续解与实测的差随步数增加，不能直接
    将误差归咎于求解器。只校验初始区间，避免用自由落体公式误判平台接触。
    """
    missing = {"verdict": "insufficient", "reason": "需要同一轮、从第一步起的半秒物理数据"}
    if not isinstance(samples, list) or len(samples) < hz // 2:
        return missing
    max_time = max_cont = max_discrete = max_velocity = 0.0
    for n, row in enumerate(samples[:hz // 2], 1):
        if (not isinstance(row, dict) or row.get("step") != n or type(row.get("epoch")) is not int
                or row["epoch"] != samples[0]["epoch"] or
                not all(finite(row.get(k)) for k in ("t_s", "z_m", "vz_m_s"))):
            return missing
        t = n / hz
        continuous = height - gravity * t * t / 2
        predicted = height - gravity * n * (n + 1) / (2 * hz * hz)
        max_time = max(max_time, abs(row["t_s"] - t))
        max_cont = max(max_cont, abs(row["z_m"] - continuous))
        max_discrete = max(max_discrete, abs(row["z_m"] - predicted))
        max_velocity = max(max_velocity, abs(row["vz_m_s"] + gravity * t))
    passed = max_time < 1e-6 and max_discrete < 1e-4 and max_velocity < 1e-4
    return {"verdict": "passed" if passed else "failed", "hz": hz, "steps": hz // 2,
            "max_time_error_s": max_time, "max_continuous_error_m": max_cont,
            "max_discrete_error_m": max_discrete, "max_speed_error_m_s": max_velocity}


if __name__ == "__main__":
    req = json.load(sys.stdin)
    if req["kind"] == "qp":
        verdict = check_qp(req["model"], req["solution"])
    else:
        verdict = check_drop(req["samples"], req["end_step"])
        # 中途恢复或缺少前半秒数据时，落稳仍可独立判定，单独说明自由落体验证覆盖范围。
        verdict["free_fall"] = compare_fall(req["samples"])
        if verdict["free_fall"]["verdict"] == "failed":
            verdict["verdict"] = "failed"
    print(json.dumps(verdict, ensure_ascii=False, allow_nan=False))
