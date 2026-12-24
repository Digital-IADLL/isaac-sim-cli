"""反馈试验独立验收入口。预览只核对任务合法性，执行后再核对逐步控制与停稳读数。"""

import json
import math
import sys
from pathlib import Path

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from geometry.panda import ASSET, JOINTS, STRUCTURAL_FILTERS
from simctl.protocol import valid_id
from validation import kinematics as fk
from validation import loaded
from validation.handling import Evidence, require, vector
from validation.verify import check_qp


def _profile(solution, source, goal, ticks):
    """独立构造二阶差分的目标矩阵、固定端点和导数界，不能只验证提交的 QP 自洽。"""
    length = math.dist(source[:2], goal[:2])
    require(length >= .06 and abs(length-solution["distance_m"]) < 1e-9, "平移距离与目标不符")
    seconds = ticks/60
    eye = [[int(i == j) for j in range(13)] for i in range(13)]
    d1 = [[int(j == i+1)-int(j == i) for j in range(13)] for i in range(12)]
    d2 = [[1 if j in (i, i+2) else -2 if j == i+1 else 0 for j in range(13)] for i in range(11)]
    cost = [[2*sum(r[i]*r[j] for r in d2) for j in range(13)] for i in range(13)]
    dv, da = .28*seconds/12, .75*seconds**2/132
    start_end = [0.]*3 + [length]*3
    model = {"P": cost, "q": [0.]*13, "offset": 0., "A": eye[:3]+eye[-3:]+d1+d2,
             "l": start_end+[0.]*12+[-da]*11, "u": start_end+[dv]*12+[da]*11}
    require(solution["model"] == model and solution["solution"]["status"] == "solved"
            and check_qp(model, solution["solution"])["verdict"] == "passed", "平移曲线或最优性证据不符")
    knots = solution["solution"]["x"]
    require(vector(knots, 13), "平移控制点无效")
    return {"distance_m": length,
            "speed_bound_m_s": 12*max(abs(b-a) for a, b in zip(knots, knots[1:]))/seconds,
            "acceleration_bound_m_s2": 132*max(abs(c-2*b+a) for a, b, c in zip(knots, knots[1:], knots[2:]))/seconds**2}


def _carry(task, start, goal, ticks, width, report):
    """对独立重建的水平线段和停点做检查，不从预览里读取规划器给出的间距结论。"""
    center = task["obstacle"]["center_m"]
    request = task["request"]
    mode = request.get("route", "direct")
    require(mode in ("auto", "direct"), "路线类型无效")
    clear = ("continuation" in task and loaded.margin(start, goal, center, center) > 1e-9)
    if clear or math.dist(center, [.65, -.56, .2125]) < 1e-5:
        require("segments" not in task, "直达路线畅通时不应引入绕行")
        report.update(_profile(task["optimization"], start, goal, ticks))
        return [("carry", goal, width, ticks, 145)]

    require(mode == "auto" and "optimization" not in task and "retune" not in task
            and math.dist(task["start"]["hand_position_m"], start) <= .008, "带载绕行模式或起点错误")
    px, py, _ = center
    left, right = start[1]-py, goal[1]-py
    x = round(px-.17, 7)
    require(.32 <= x <= .42 and left*right < 0 and min(abs(left), abs(right)) > .19
            and px-x > .15, "横向或纵向保留间距不足")
    # 两侧端点的 y 投影在禁区外。用直线与两条水平边的交点区间证明直达确实穿越。
    at_edge = [start[0]+(goal[0]-start[0])*(py+d-start[1])/(goal[1]-start[1]) for d in (-.19, .19)]
    require(min(at_edge) <= px+.15 and max(at_edge) >= px-.15, "原直线路径未被阻挡")
    points = [start, [x, start[1], start[2]], [x, goal[1], start[2]], goal]
    weights = [math.sqrt(math.dist(a, b)) for a, b in zip(points, points[1:])]
    counts = [round(ticks*w/sum(weights)) for w in weights[:2]]
    counts.append(ticks-sum(counts))
    details, phases = [], []
    for i, (leg, name) in enumerate(zip(task["segments"], ("carry_in", "carry_pass", "carry"), strict=True)):
        require(leg["phase"] == name, "绕行分段顺序错误")
        details.append(_profile(leg["optimization"], points[i], points[i+1], counts[i]))
        phases.append((name, points[i+1], width, counts[i], 145))
    report.update(route="inside", via_m=points[1:3], distance_m=sum(d["distance_m"] for d in details),
                  speed_bound_m_s=max(d["speed_bound_m_s"] for d in details),
                  acceleration_bound_m_s2=max(d["acceleration_bound_m_s2"] for d in details))
    return phases


def _block(p):
    require(p["dynamic"] is True and p["path"] == "/World/SimCtl/Load" and p["dimensions_m"] == [.05]*3
            and p["mass_kg"] == .05 and p["bench_hits"] > 0, "无起始台面接触或物块属性不符")
    counts = [p[key] for key in ("left_hits", "right_hits", "bench_hits")]
    require(all(type(v) is int and v >= 0 for v in counts) and vector(p["impulse_sum_ns"], 3)
            and all((x == 0. and c == 0) or (x > 0. and c > 0) for x, c in zip(p["impulse_sum_ns"], counts))
            and vector(p["velocity_m_s"], 3) and vector(p["omega_rad_s"], 3)
            and vector(p["finger_speed_m_s"], 2), "起点缺少实测速度或接触证据")
    require(vector(p["position_m"], 3) and abs(p["position_m"][2]-.023) < .002
            and vector(p["wxyz"], 4) and abs(p["wxyz"][0]) >= .998 and abs(math.hypot(*p["wxyz"])-1) < 1e-4
            and math.hypot(*p["velocity_m_s"]) <= .01 and math.hypot(*p["omega_rad_s"]) <= .12
            and max(map(abs, p["finger_speed_m_s"])) <= .005, "物块或夹爪未稳定")


def _retune(task):
    """只校验从原始对照数据推导出的单次候选，禁止改写其他目标或标准。"""
    info = task["retune"]
    old, new = info["prior_request"], task["request"]
    forces = info["mean_effort_n"]
    require(task["kind"] == "pick" and info["scope"] == "one_regrasp_preview"
            and task["epoch"] == info["prior_epoch"]+1 and task["start_step"] == 120
            and valid_id(info["based_on"]) and info["prior_slip_m"] > .008
            and vector(forces, 2) and min(forces) > 0, "修订来源或轮次无效")
    # 两侧对称，按合计摩擦力至少覆盖两倍等效载荷，逐个枚举毫米档找首个满足值。
    needed = .05*10.56/.85
    prior = old["compression"]
    require(.001 <= prior < .008 and min(forces) < needed
            and abs(needed-info["min_effort_target_n"]) < 1e-9, "修订依据不成立")
    candidates = [mm/1000 for mm in range(1, 9) if mm/1000*min(forces) >= needed*prior]
    require(candidates and new == {**old, "compression": candidates[0]}, "修订改变任务或超出夹紧量预算")


def profile(task, prior=None):
    """按请求重建各阶段的目标、开度、步数和预算。只接受已登记的工具和工作台。"""
    kind, req, arm, c = (task[k] for k in ("kind", "request", "start", "start_contacts"))
    require(kind in {"pose", "pick", "grip"} and task["tool"] == "panda_hand" and task["frame"] == "world"
            and task["engine"] == ("PhysX" if kind == "grip" else "cuMotion.RmpFlowController")
            and task["correction"] is (kind != "grip" and req.get("correction", "on") == "on"), "任务接口不匹配")
    require(arm["asset_sha256"] == ASSET and list(JOINTS) == arm["joints"] and c["calibrated"] is True
            and c["probe_hits"] > 0 and c["closed_finger_hits"] > 0 and c["forbidden_count"] == 0
            and c["self_collisions"] is True and c["structural_filters"] == [list(v) for v in STRUCTURAL_FILTERS]
            and not c["error"] and max(map(abs, arm["dq_rad_s"])) <= .03, "起点状态或接触通道未校准")
    post = task["obstacle"]["center_m"]
    require(vector(post, 3) and task["obstacle"]["size_m"] == [.06, .06, .425] and abs(post[2]-.2125) < 1e-5
            and (kind == "pick" or math.dist(post, [.65, -.56, .2125]) < 1e-5), "立柱位置或尺寸不符")
    outer = [-2.8973, 2.8973]
    limits = [outer, [-1.7628, 1.7628], outer, [-3.0718, -.0698], outer, [-.0175, 3.7525], outer]
    require(all(vector(arm[key], 7) for key in ("q_rad", "dq_rad_s", "command_rad", "speed_limits_rad_s"))
            and all(vector(row, 2) and math.dist(row, target) < 1e-5
                    for row, target in zip(arm["limits_rad"], limits, strict=True))
            and math.dist(arm["speed_limits_rad_s"], [2.175]*4+[2.61]*3) < 1e-5
            and all(lo <= q <= hi for (lo, hi), q in zip(arm["limits_rad"], arm["q_rad"]))
            and vector(arm["finger_positions_m"], 2) and all(-.001 <= f <= .041 for f in arm["finger_positions_m"]),
            "起点或标定关节约束改变")
    initial = fk.chain(arm["q_rad"], arm["finger_positions_m"])[8]
    pos, ori = arm["hand_position_m"], arm["hand_quaternion_wxyz"]
    de, ae = fk.pose_error(initial, (pos, ori))
    require(de < .0002 and ae < .001, "起始手掌与七轴运动学不一致")
    report = {"scope": "task_preview_only", "verdict": "passed"}
    if "dynamic" in req:
        require(kind == "pick" and req["dynamic"] is True and req.get("route", "direct") == "direct"
                and math.dist(post, [.65, -.56, .2125]) < 1e-5 and "continuation" not in task,
                "动态试验必须由停放柱直达起步")
        report["dynamic"] = True
    if "continuation" in task:
        require(prior is not None and prior["trajectory"].get("continuation") is None
                and prior["stop_verification"]["verdict"] == "passed"
                and check_loaded(prior) == prior["stop_verification"], "缺少可复算的原停车证据")
        loaded.same_hold(task, prior)
        report.update(based_on=task["continuation"]["based_on"], route="direct")
    else:
        require(prior is None, "接续缺少原停车来源")
    if "retune" in task:
        _retune(task)
        report["based_on"] = task["retune"]["based_on"]
    if kind != "grip":
        upper = 8 if kind == "pick" and req.get("route") == "auto" else 5
        require(1 <= req["seconds"] <= upper, "参考时长越界")
        ticks = round(req["seconds"]*60)
    if kind != "pose":
        require(task["pick_setup"] == {
            "solver": "PGS", "iterations": [64, 16], "armature_kg_m2": [.02, .02, .005, .005, .005],
            "armature_joints": [1, 3, 5, 6, 7], "mu_dynamic": .85, "mu_static": 1.,
            "drive": [900., 48., 12.], "contact_offset_m": [.0015]*5}, "抓取场景的物理标定已改变")
        if "continuation" not in task:
            _block(task["start_payload"])
        require(pos[2] >= .21, "起始手掌太低")
    if kind == "pose":
        x, y, z = req["position"]
        q = req["orientation"]
        require(.22 <= x <= .65 and abs(y) <= .38 and .18 <= z <= .68 and math.hypot(x, y, z-.333) < .72
                and vector(q, 4) and abs(math.hypot(*q)-1) <= .001 and max(map(abs, arm["finger_positions_m"])) < .001
                and req["correction"] in ("on", "off"), "手掌请求越界")
        expected = [("pose", [x, y, z], [r/math.hypot(*q) for r in q], 0., ticks, 210)]
    elif kind == "grip":
        require(0 <= req["width"] <= .078, "开度越界")
        expected = [("grip", pos, ori, req["width"], 60, 150)]
    else:
        source = task.get("continuation", {}).get("origin_m", task["start_payload"]["position_m"])
        u, v = req["to"]
        require(.32 <= u <= .57 and abs(v) <= .26 and .10 <= req["lift"] <= .22
                and .001 <= req["compression"] <= .012 and task["grasp_offset_m"] == .1034, "抓放几何不匹配")
        low = source[2]+.1034
        high = low+req["lift"]
        loaded_start = "continuation" in task
        a, b = (pos if loaded_start else source)[:2]+[high], source[:2]+[low]
        end, place = [u, v, high], [u, v, low+.006]
        closed = .05-req["compression"]
        settle = 260 if "segments" in task else 145
        pickup = [] if loaded_start else [
            ("approach", a, .076, 130, 145), ("descend", b, .076, 100, 145), ("close", b, closed, 54, 100),
            ("lift", a, closed, 100, 145)]
        expected = [(phase, xyz, [0., 1., 0., 0.], width, steps, extra) for phase, xyz, width, steps, extra in (
            *pickup, *_carry(task, a, end, ticks, closed, report),
            ("lower", place, closed, 100, settle),
            ("release", place, .076, 56, 120), ("retreat", end, .076, 96, settle))]
    for phase, (name, xyz, quat, width, steps, extra) in zip(task["phases"], expected, strict=True):
        require(phase == {"name": name, "hand_m": xyz, "wxyz": quat, "width_m": width,
                          "steps": steps, "limit": steps+extra}, "阶段目标、顺序或时限改变")
    return report

def _control(task, row, phase, origin, actual, bias):
    """独立按 Bernstein 基和多项式复原参考。校正源必须是上一拍实测值，不允许引用未来帧。"""
    start, q0, opening = origin
    t = min(1., row["tick"]/phase["steps"])
    a = 10*t**3 - 15*t**4 + 6*t**5
    if phase["name"].startswith("carry"):
        if "segments" in task:
            number = ("carry_in", "carry_pass", "carry").index(phase["name"])
            opt = task["segments"][number]["optimization"]
        else:
            opt = task["optimization"]
        a = math.fsum(math.comb(12, j) * t**j * (1-t)**(12-j) * x
                      for j, x in enumerate(opt["solution"]["x"])) / opt["distance_m"]
    ref = [(1-a)*l+a*r for l, r in zip(start, phase["hand_m"])]
    q1 = phase["wxyz"]
    sign = 1 if sum(x*y for x, y in zip(q0, q1)) >= 0 else -1
    rot = [x*(1-a)+sign*y*a for x, y in zip(q0, q1)]
    rot = [v/math.hypot(*rot) for v in rot]
    error = [x-y for x, y in zip(ref, actual)]
    target = list(ref)
    if task["correction"]:
        for i, value in enumerate(error):
            if t == 1 and math.hypot(*error) < .006:
                bias[i] = min(.005, max(-.005, bias[i]+value/40))
            target[i] += min(.008, max(-.008, bias[i]+.16*value))
    require(math.dist(ref, row["reference_m"]) < 1e-7 and math.dist(target, row["attractor_m"]) < 1e-7
            and math.dist(rot, row["attractor_wxyz"]) < 1e-7
            and abs(row["command_width_m"]-((1-a)*opening+a*phase["width_m"])) < 1e-7,
            "任务参考、校正输入或手指指令被改写")


def execution(task, result, *, slip=None, interruption=None):
    """逐步核对时间、阶段、指令和实测。首次滑移只复核至失败步，不能进入成功分支。"""
    require(result["trajectory"] == task and result["start_step"] == task["start_step"]
            and result["timeline"] == "paused" and result["scene_valid"] and not result["manual"]
            and result["epoch"] == task["epoch"] and result.get("pick_setup") == task.get("pick_setup"),
            "执行与起始快照不符")
    dynamic = task["request"].get("dynamic") is True
    if dynamic:
        observed = loaded.trajectory(task, result, interruption)
    else:
        require(result["revision"] == task["revision"] and result["obstacle"] == task["obstacle"]
                and not result.get("slides") and interruption is None, "静态任务的柱位或版本已变化")
    source = task["start"]
    opening = sum(source["finger_positions_m"])
    if "continuation" in task:
        require(result["instance_id"] == task["continuation"]["instance_id"], "接续执行实例不符")
        opening = .05-task["request"]["compression"]
    start = source["hand_position_m"], source["hand_quaternion_wxyz"], opening
    actual = start[0]
    bias = [0.]*3
    ev = Evidence(task)
    samples = result["samples"]
    cursor = 0
    phases = task["phases"]
    ends = result["completed"]
    if slip is not None:
        require(task["kind"] == "pick" and len(ends) == 3 and slip["phase"] == "lift"
                and slip["step"] == samples[-1]["step"] and slip["plan_id"] == task["plan_id"],
                "停止位置或任务编号不符")
        # 只合成遍历上界，不向原始完成列表写入失败的阶段。
        phases = phases[:4]
        ends = ends + [{"phase": "lift", "ticks": samples[-1]["tick"], "end_step": slip["step"]}]
    if interruption is not None:
        trigger = interruption["risk"]["trigger_step"]
        require(len(ends) == 4 and task["plan_id"] == interruption["plan_id"]
                and interruption["phase"] == "carry_hold" and interruption["step"] == trigger+150,
                "受阻位置、阶段或预览编号不符")
        phases = phases[:5]
        ends = ends + [{"phase": "carry", "ticks": trigger-ends[3]["end_step"], "end_step": trigger}]
    for phase, completion in zip(phases, ends, strict=True):
        partial = ((slip is not None and phase["name"] == "lift")
                   or (interruption is not None and phase["name"] == "carry"))
        count = completion["ticks"]
        require(type(count) is int and (1 if partial else phase["steps"]+10) <= count <= phase["limit"]
                and completion["phase"] == phase["name"]
                and completion["end_step"] == task["start_step"]+cursor+count
                and (phase["name"] != "pose" or count >= phase["steps"]+60), "完成阶段、步数或时限异常")
        hold = 0
        # 独立验证进入保持前已连续稳定，不能只看撤掉速度前馈后的结束读数。
        servo_end = next((i for i, s in enumerate(samples[cursor:cursor+count]) if s["holding"]), None)
        for k in range(1, count+1):
            row = samples[cursor]
            cursor += 1
            require(row["phase"] == phase["name"] and row["tick"] == k and row["epoch"] == task["epoch"]
                    and row["step"] == task["start_step"]+cursor
                    and abs(row["t_s"]-task["start_time_s"]-cursor/60) < .0002, "跨轮、缺步或时间轴异常")
            if row["holding"] is True:
                require(phase["name"] in ("pose", "retreat") and k > phase["steps"]+10, "提前进入保持状态")
                hold += 1
                prior = samples[cursor-2]
                require(all(row[key] == prior[key] for key in ("reference_m", "attractor_m", "attractor_wxyz",
                                                               "command_width_m", "command_rad"))
                        and row["command_rad_s"] == [0.]*7, "末段保持指令被改变")
                if count-k < 10:
                    require(max(map(abs, row["dq_rad_s"])) <= .015, "末段仍在运动")
            else:
                require(row["holding"] is False and not hold, "保持后不可恢复原指令")
                _control(task, row, phase, start, actual, bias)
            steady = count-k < 10 or (servo_end is not None and 0 <= servo_end-k < 10)
            actual = ev.sample(row, phase, not partial and steady, not partial and k == count,
                               slipping=slip is not None and partial and k == count)
        if phase["name"] in ("pose", "retreat"):
            require(hold >= 25 and count-hold >= phase["steps"]+(60 if phase["name"] == "pose" else 10),
                    "缺少完整末端保持窗口")
        start = phase["hand_m"], phase["wxyz"], phase["width_m"]
    if interruption is not None:
        actual = loaded.brake(task, samples, cursor, ev)
        cursor += 150
    require(cursor == len(samples) and cursor > 0 and result["physics_step"] == task["start_step"]+cursor
            and abs(result["sim_time_s"]-samples[-1]["t_s"]) < 1e-6, "缺少终点或额外样本")
    last = samples[-1]
    arm = result["robot"]
    require(all(arm[k] == source[k] for k in ("joints", "asset_sha256", "limits_rad", "speed_limits_rad_s"))
            and all(arm[key] == last[key] for key in ("q_rad", "dq_rad_s", "command_rad", "finger_positions_m"))
            and arm["hand_position_m"] == actual and arm["hand_quaternion_wxyz"] == [
                last["links_xyzw"][8][6], *last["links_xyzw"][8][3:6]]
            and result.get("payload") == last.get("payload") and result["contacts"]["forbidden_count"] == 0
            and result["contacts"]["closed_finger_hits"] == last["finger_hits"]
            and result["contacts"]["calibrated"] is True and not result["contacts"]["error"]
            and result["contacts"]["self_collisions"] is True
            and result["contacts"]["structural_filters"] == task["start_contacts"]["structural_filters"]
            and result["contacts"]["probe_hits"] >= task["start_contacts"]["probe_hits"]
            and not result["contacts"]["pairs"], "暂停读数与物理末步不符")
    if interruption is not None:
        return loaded.stop_report(task, interruption, observed, ev)
    if slip is None:
        summary = ev.report(cursor)
        if dynamic:
            summary.update(observed_steps=observed, monitored=True)
        if "continuation" in task:
            summary["resumed_from"] = task["continuation"]["based_on"]
        return summary
    require(ev.failed_slip is not None and abs(ev.failed_slip-slip["slip_m"]) < 1e-6
            and slip["left"] is True and slip["right"] is True
            and abs(slip["width_m"]-sum(last["finger_positions_m"])) < 1e-7, "滑移证据与停机原因不符")
    close_end = samples[ends[2]["end_step"]-task["start_step"]-1]["payload"]["impulse_sum_ns"]
    force = [(a-b)*6 for a, b in zip(close_end[:2], ev.inputs, strict=True)]
    require(vector(force, 2) and min(force) > 0, "缺少连续十步的夹持冲量")
    return {"verdict": "passed", "scope": "slip_diagnosis_only", "slip_m": ev.failed_slip,
            "mean_effort_n": force, "steps": cursor, "stop_step": slip["step"]}


def check_slip(error):
    """仅为可诊断的反例出具证据。回执本身仍为失败，不允许直接续动。"""
    try:
        task = error["trajectory"]
        require(error["code"] == "SLIP_STOP" and profile(task) == task["profile"], "缺少原始预览或失败编号")
        incomplete = {**error["stopped"], "trajectory": task, "start_step": task["start_step"],
                      "samples": error["samples"], "completed": error["completed"], "slides": error.get("slides", [])}
        return execution(task, incomplete, slip=error)
    except (TypeError, ValueError, ArithmeticError, KeyError, IndexError, AttributeError) as exc:
        return {"verdict": "failed", "reason": str(exc)[:200] or type(exc).__name__}


def check_loaded(error):
    """仅从原始受阻证据重建停点，不允许中断记录自行变成搬运成功。"""
    try:
        task = error["trajectory"]
        require(error["code"] == "LOAD_INTERRUPTED" and "continuation" not in task
                and task["request"].get("dynamic") is True and profile(task) == task["profile"]
                and error.get("request_id", error["execution_id"]) == error["execution_id"],
                "缺少带载停车预览或来源不符")
        result = {**error["stopped"], "trajectory": task, "start_step": task["start_step"],
                  "samples": error["samples"], "completed": error["completed"], "slides": error["slides"]}
        return execution(task, result, interruption=error)
    except (TypeError, ValueError, ArithmeticError, KeyError, IndexError, AttributeError) as exc:
        return {"verdict": "failed", "reason": str(exc)[:200] or type(exc).__name__}


def check(task, result=None, *, prior=None):
    try:
        summary = profile(task, prior)
        if result is not None:
            require(task["profile"] == summary, "预验摘要发生变化")
            return execution(task, result)
        return summary
    except (TypeError, ValueError, ArithmeticError, KeyError, IndexError, AttributeError) as exc:
        return {"verdict": "failed", "reason": str(exc)[:200] or type(exc).__name__}


if __name__ == "__main__":
    packet = json.load(sys.stdin)
    if "interruption" in packet:
        report = check_loaded(packet["interruption"])
    elif "slip" in packet:
        report = check_slip(packet["slip"])
    else:
        report = check(packet["plan"], packet.get("result"), prior=packet.get("prior"))
    print(json.dumps(report, allow_nan=False))
