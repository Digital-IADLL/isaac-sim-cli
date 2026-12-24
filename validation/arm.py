"""复核 Panda 轨迹。保留单轴验收口径，七轴使用独立的曲线和几何复算。"""

import json
import math
import sys
from pathlib import Path

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from validation import seven


def _vector(values, n):
    return (isinstance(values, list) and len(values) == n
            and all(type(v) in (int, float) and abs(v) < 1e6 and math.isfinite(v) for v in values))


def check_profile(plan):
    """按显式 Bernstein 多项式重新计算每个参考点，避免重复使用规划器的递推算法。"""
    if plan.get("kind") == "panda7":
        return seven.check_profile(plan)
    start = plan["start"]
    points = plan["optimization"]["solution"]["x"]
    samples = plan.get("reference_rad", plan["positions_rad"])
    commands = plan["positions_rad"]
    lag = plan.get("compensation", {}).get("lag_s", 0)
    n = plan["motion_steps"]
    duration = plan["seconds"]
    if (not _vector(points, 13) or type(duration) is not int or not 1 <= duration <= 4
            or plan["hz"] != 60 or n != 60 * duration or plan["hold_steps"] != 90
            or not _vector(samples, n + 1) or not _vector(commands, n + 1)
            or not _vector(start["q_rad"], 7) or not 0 <= lag <= 0.22
            or not _vector(start["command_rad"], 7)):
        return {"verdict": "insufficient", "reason": "轨迹格式、长度或数值异常"}
    x0 = start["command_rad"][0]
    goal = start["q_rad"][0] + plan["delta_rad"]
    lo, hi = start["limits_rad"][0]
    v = [(b - a) * 12 / duration for a, b in zip(points, points[1:])]
    acc = [(b - a) * 11 / duration for a, b in zip(v, v[1:])]
    # 将导数控制点从 11 次升到 12 次后与参考控制点相加，独立约束实际指令整条曲线。
    actual = [p + lag * ((v[i - 1] * i if i else 0) + (v[i] * (12 - i) if i < 12 else 0)) / 12
              for i, p in enumerate(points)]
    drive_v = [(b - a) * 12 / duration for a, b in zip(actual, actual[1:])]
    drive_a = [(b - a) * 11 / duration for a, b in zip(drive_v, drive_v[1:])]
    error = 0.0
    for k, x in enumerate(samples):
        t = k / n
        expected = x0 + math.fsum(math.comb(12, i) * (1 - t)**(12 - i) * t**i * p
                                  for i, p in enumerate(points))
        control = x0 + math.fsum(math.comb(12, i) * (1 - t)**(12 - i) * t**i * p
                                 for i, p in enumerate(actual))
        error = max(error, abs(expected - x), abs(control - commands[k]))
    # 独立固定窗口和限额，不能由模型的自报阈值扩大允许范围。
    ok = (plan["joint"] == "panda_joint1" and 0.01 <= abs(plan["delta_rad"]) <= 0.6
          and abs(plan["goal_rad"] - goal) <= 1e-6 and abs(samples[-1] - goal) <= 1e-6
          and abs(samples[0] - x0) <= 1e-6 and error <= 1e-6
          and min(points) + x0 >= lo + 0.05 - 1e-6 and max(points) + x0 <= hi - 0.05 + 1e-6
          and min(actual) + x0 >= lo + 0.05 - 1e-6 and max(actual) + x0 <= hi - 0.05 + 1e-6
          and max(map(abs, drive_v)) <= min(start["speed_limits_rad_s"][0], 0.55) + 1e-6
          and max(map(abs, drive_a)) <= 1.25 + 1e-6
          and max(abs(v[0]), abs(v[-1]), abs(acc[0]), abs(acc[-1])) < 1e-5
          and max(map(abs, v)) <= min(start["speed_limits_rad_s"][0], 0.55) + 1e-6
          and max(map(abs, acc)) <= 1.25 + 1e-6
          and min(x * plan["delta_rad"] for x in v) >= -1e-6)
    return {"verdict": "passed" if ok else "failed", "max_resample_error_rad": error,
            "drive_speed_upper_rad_s": max(map(abs, drive_v)),
            "drive_acceleration_upper_rad_s2": max(map(abs, drive_a)),
            "speed_upper_rad_s": max(map(abs, v)), "acceleration_upper_rad_s2": max(map(abs, acc))}


def check_tracking(plan, samples, slides=()):
    """分别核对计划、实际下发目标和七轴物理读数。停稳前的滞后与终点误差分开报告。"""
    if plan.get("kind") == "panda7":
        return seven.check_tracking(plan, samples, slides)
    profile = check_profile(plan)
    total, n = plan["motion_steps"] + plan["hold_steps"], plan["motion_steps"]
    if profile["verdict"] != "passed":
        return profile
    missing = {"verdict": "insufficient", "reason": "缺少同一轮的逐步指令、关节角、关节速度或仿真时间"}
    if not isinstance(samples, list) or len(samples) != total:
        return missing
    start = plan["start"]
    peak = [0.0] * 7
    worst = None
    commanded_error = speed_fraction = squared = worst_settled = late_speed = 0.0
    bounds_ok = True
    for k, row in enumerate(samples, 1):
        if (not isinstance(row, dict) or row.get("step") != plan["start_step"] + k
                or row.get("epoch") != plan["epoch"] or not _vector([row.get("t_s")], 1)
                or abs(row["t_s"] - (plan["start_time_s"] + k / 60)) > 1e-5
                or any(not _vector(row.get(field), 7) for field in ("command_rad", "q_rad", "dq_rad_s"))
                or not _vector(row.get("hand_position_m"), 3)):
            return missing
        expected = list(start["command_rad"])
        expected[0] = plan["positions_rad"][min(k, n)]
        for i in range(7):
            commanded_error = max(commanded_error, abs(expected[i] - row["command_rad"][i]))
            # 补偿改变驱动命令，不改变比较基准。测量值始终与原规划比较。
            reference = plan.get("reference_rad", plan["positions_rad"])[min(k, n)] if i == 0 else expected[i]
            err = abs(reference - row["q_rad"][i])
            if i == 0:
                squared += err * err
                if err >= peak[i]:
                    worst = row["step"]
            peak[i] = max(peak[i], err)
            lo, hi = start["limits_rad"][i]
            bounds_ok &= lo <= row["q_rad"][i] <= hi
            speed = abs(row["dq_rad_s"][i])
            speed_fraction = max(speed_fraction, speed / start["speed_limits_rad_s"][i])
            if k > total - 10:
                worst_settled = max(worst_settled, err)
                late_speed = max(late_speed, speed)
    ok = (bounds_ok and speed_fraction <= 1.0 and commanded_error < 1e-5 and max(peak) <= 0.20
          and worst_settled <= 0.01 and late_speed < 0.02)
    return {"verdict": "passed" if ok else "failed", "steps": total, "profile": profile,
            "max_command_error_rad": commanded_error, "max_tracking_error_rad": peak,
            "j1_peak_step": worst, "j1_rms_error_rad": math.sqrt(squared / total),
            "j1_final_error_rad": abs(samples[-1]["q_rad"][0] - plan["goal_rad"]),
            "last_10_max_error_rad": worst_settled, "last_10_peak_speed_rad_s": late_speed,
            "position_limits_ok": bounds_ok, "max_speed_fraction": speed_fraction,
            "scope": "position_tracking_only"}


if __name__ == "__main__":
    data = json.load(sys.stdin)
    if "interruption" in data:
        result = seven.check_interruption(data["interruption"])
    elif "samples" in data:
        result = check_tracking(data["plan"], data["samples"], data.get("slides", ()))
    else:
        result = check_profile(data["plan"])
    print(json.dumps(result, allow_nan=False, ensure_ascii=False))
