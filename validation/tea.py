"""独立复算茶具计划和完成证据。只依赖标准库、固定资产尺寸与验收模块。"""

import json
import math
import sys
from pathlib import Path

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from validation import kinematics as fk
from validation.tea_plan import profile
from validation.handling import require
from validation.tea_evidence import TeaEvidence


def execution(task, result):
    """时间轴、阶段窗口、停稳和最终快照齐备，才可返回空壶完成回执。"""
    wet = task["tea_setup"]["water"]
    if wet:
        # 旧版只读回归仍须逐步核对旧吸引姿态。不能从新版回执中删除反馈标识来绕开检查。
        old = result["extension"] in {"robotsimulation.simctl-0.8.1", "robotsimulation.simctl-0.8.2",
                                      "robotsimulation.simctl-0.8.3"}
        require(("pitch_feedback" in task) is not old, "夹持反馈和实测扩展版本不符")
    stride = task.get("substeps", 1)
    require(result["scene"] == ("pour" if wet else "tea") and result["timeline"] == "paused" and result["scene_valid"] is True
            and result["manual"] is False and result["start_step"] == task["start_step"]
            and all(task[k] == result[k] for k in ("epoch", "revision", "tea_setup", "cup", "obstacle"))
            and not result.get("slides") and not (result.get("tracking") or {}).get("fault"), "场景改变或终点未暂停")
    samples = result["samples"]
    require(len(samples)*stride == result["physics_step"]-task["start_step"] and len(samples) > 0
            and sum(item["ticks"] for item in result["completed"]) == len(samples)
            and len(result["completed"]) == len(task["phases"]), "末步或阶段缺失")
    last = samples[-1]
    arm, c = result["robot"], result["contacts"]
    start = task["start_contacts"]
    require(abs(last["t_s"]-result["sim_time_s"]) < 1e-7 and result["payload"] == last["payload"]
            and all(arm[k] == task["start"][k] for k in ("joints", "asset_sha256", "speed_limits_rad_s", "limits_rad"))
            and all(arm[k] == last[k] for k in ("q_rad", "dq_rad_s", "finger_positions_m", "command_rad"))
            and all(c[k] == start[k] for k in ("self_collisions", "structural_filters", "calibrated",
                                               "forbidden_count", "error", "pairs"))
            and c["probe_hits"] >= start["probe_hits"] and c["closed_finger_hits"] >= start["closed_finger_hits"],
            "暂停快照与末步实测不一致")
    palm = [x/1e7 for x in last["links_xyzw_e7"][8]]
    require(math.dist(arm["hand_position_m"], palm[:3]) < 1e-7
            and math.dist(arm["hand_quaternion_wxyz"], [palm[6], *palm[3:6]]) < 1.1e-7, "停稳手掌读数不符")
    refs = result["tea_landmarks"]
    pot = result["payload"]
    pose = pot["position_m"], pot["wxyz"]
    mouth = fk.transform(pose, (.12, 0., .094))
    rim = [.55, .25, .092]
    radius = math.dist(mouth[:2], rim[:2])
    require(math.dist(refs["spout_m"], mouth) < 1e-6 and math.dist(refs["rim_center_m"], rim) < 1e-6
            and math.dist(refs["handle_m"], fk.transform(pose, (-.103, 0., .078))) < 1e-6
            and abs(refs["radial_m"]-radius) < 1e-6 and abs(refs["above_rim_m"]-(mouth[2]-.092)) < 1e-6
            and abs(refs["distance_to_rim_center_m"]-math.dist(mouth, rim)) < 1e-6
            and refs["over_opening"] is (radius < .060 and mouth[2] > .092), "壶嘴、杯口或把手状态异常")
    ev = TeaEvidence(task)
    cursor = 0
    for index, (phase, end) in enumerate(zip(task["phases"], result["completed"], strict=True)):
        count = end["ticks"]
        require(type(count) is int and phase["steps"]+10 <= count <= phase["limit"]
                and end["phase"] == phase["name"] and end["end_step"] == task["start_step"]+(cursor+count)*stride,
                "阶段名称、时限或稳定窗口错误")
        for tick in range(1, count+1):
            row = samples[cursor]
            cursor += 1
            require(row["epoch"] == task["epoch"] and row["tick"] == tick and row["phase"] == phase["name"]
                    and row["step"] == task["start_step"]+cursor*stride
                    and abs(row["t_s"]-task["start_time_s"]-cursor/60) < .0002, "时间、轮次或步数不连续")
            ev.sample(row, index, phase, count-tick < 10)
    report = ev.report(cursor)
    if wet:
        # 关节回读为 60 Hz，物理步为 240 Hz。每个控制周期内的接触由 PhysX 回调累积。
        from validation.liquid import inspect
        water = inspect(task, result)
        report.update(water=True, scope="pour", liquid=water, control_ticks=cursor, steps=cursor*stride,
                      physics_hz=240, control_hz=60, motion_verified=True)
        if "pitch_feedback" in task:
            report.update(peak_pitch_correction_deg=ev.peak_correction, pitch_correction_ticks=ev.adjusted_ticks)
        if not water["met"]:
            report.update(verdict="failed", reason="CUP_FRACTION_LOW")
    elif "liquid" in result or "liquid_frames" in result:
        raise ValueError("空壶不可混入含水证据")
    return report


def check(task, result=None):
    try:
        summary = profile(task)
        if result is None:
            return summary
        require(task["profile"] == summary and result["trajectory"] == task, "计划或预验摘要发生变化")
        return execution(task, result)
    except (TypeError, ValueError, ArithmeticError, KeyError, IndexError, AttributeError) as exc:
        return {"verdict": "failed", "reason": str(exc)[:200] or type(exc).__name__}


if __name__ == "__main__":
    data = json.load(sys.stdin)
    result = data.get("result")
    print(json.dumps(check(result["trajectory"] if result else data["plan"], result), allow_nan=False))
