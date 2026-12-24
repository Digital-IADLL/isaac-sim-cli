"""独立验证同步七轴规划、驱动目标和实际运行证据。接收纯数据，不能改场景和评分。"""

import hashlib
import json
import math

from geometry.panda import ASSET, JOINTS, LINKS
from .kinematics import chain, pose_error, separation, tensor_pose
from .verify import check_qp


class _Rejected(Exception):
    def __init__(self, reason, verdict="failed"):
        self.value = {"verdict": verdict, "reason": reason}


def _check(condition, reason, *, missing=False):
    if not condition:
        raise _Rejected(reason, "insufficient" if missing else "failed")


def _number(x):
    return type(x) in (int, float) and abs(x) < 1e5 and math.isfinite(x)


def _row(x, n=7):
    _check(isinstance(x, list) and len(x) == n and all(_number(a) for a in x), "向量缺项或数值无效", missing=True)
    return x


def _match(a, b, tol=1e-6):
    return all(abs(x-y) <= tol for x, y in zip(_row(a, len(b)), b, strict=True))


def _bernstein(controls, t):
    return math.fsum(math.comb(12, i)*v*t**i*(1-t)**(12-i) for i, v in enumerate(controls))


def _difference(row, seconds):
    degree = len(row)-1
    return [degree*(b-a)/seconds for a, b in zip(row, row[1:])]


def _verify_model(leg, span, seconds, cap):
    """独立构造二阶差分目标、三点端部固定条件及两级差分上下界，防止换题后仍报最优。"""
    model = leg["model"]
    raw = json.dumps(model, sort_keys=True, ensure_ascii=False, separators=(",", ":"), allow_nan=False).encode()
    _check(hashlib.sha256(raw).hexdigest() == leg["model_sha256"], "模型摘要与提交值不符")
    eye = [[int(i == j) for j in range(13)] for i in range(13)]
    diff = [[int(j == i+1)-int(j == i) for j in range(13)] for i in range(12)]
    second = [[(1 if j in (i, i+2) else -2 if j == i+1 else 0) for j in range(13)] for i in range(11)]
    matrix = [[sum(2*r[i]*r[j] for r in second) for j in range(13)] for i in range(13)]
    v, acc = cap*seconds/12, 1.25*seconds**2/132
    fixed = [0.]*3 + [span]*3
    _check(model["P"] == matrix and model["A"] == eye[:3]+eye[-3:]+diff+second
           and model["q"] == [0.]*13 and model["offset"] == 0
           and _match(model["l"], fixed + [0.]*12 + [-acc]*11, 1e-10)
           and _match(model["u"], fixed + [v]*12 + [acc]*11, 1e-10), "原始数学约束或成本项改变")
    solution = leg["optimization"]["solution"]
    evidence = check_qp(model, solution)
    _check(evidence["verdict"] == "passed" and evidence.get("kind") == "solution", "求解证据无效")
    return _row(solution["x"], 13)


def _axis_controls(points, i, a, b, span, seconds, lag, start):
    values = [a + p*(b-a)/span for p in points]
    velocity = _difference(values, seconds)
    acceleration = _difference(velocity, seconds)
    _check(max(abs(velocity[0]), abs(velocity[-1]), abs(acceleration[0]), abs(acceleration[-1])) < 1e-5,
           "段首尾速度或加速度不为零")
    # 把参考速度升阶后与位置相加，故补偿命令也能在采样点之间独立限幅。
    drive = [p + lag*((velocity[k-1]*k if k else 0)+(velocity[k]*(12-k) if k < 12 else 0))/12
             for k, p in enumerate(values)]
    lo, hi = start["limits_rad"][i]
    speed, acc = 0., 0.
    for line in (values, drive):
        v = _difference(line, seconds)
        speed = max(speed, max(map(abs, v)))
        acc = max(acc, max(map(abs, _difference(v, seconds))))
        _check(min(line) >= lo + .05 - 1e-6 and max(line) <= hi - .05 + 1e-6, "曲线超出关节限位余量")
    _check(speed <= min(.55, start["speed_limits_rad_s"][i])+1e-6 and acc <= 1.25+1e-6,
           "某轴参考或驱动目标的速度、加速度超限")
    return values, drive, speed, acc


def _contacts(data):
    """双阳性对照仅适用于当前空载、闭合双指工作台，不能直接套用到抓取场景。"""
    _check(data["calibrated"] is True and data["self_collisions"] is True
           and data["structural_filters"] == [["panda_link5", "panda_link7"], ["panda_link6", "panda_hand"]]
           and all(type(data[key]) is int and data[key] > 0 for key in ("probe_hits", "closed_finger_hits")),
           "接触通路或结构件过滤范围未证实", missing=True)
    _check(data["forbidden_count"] == 0 and not data["pairs"] and not data["error"], "起始或恢复时存在异常接触")
    return data["closed_finger_hits"]


def _proof(plan):
    a = plan["start"]
    _check(plan["kind"] == "panda7" and a["asset_sha256"] == ASSET
           and a["joints"] == plan["joints"] == list(JOINTS), "资产或顺序不匹配")
    _contacts(plan["start_contacts"])
    _check(all(type(plan[k]) is int and plan[k] >= 0 for k in ("start_step", "epoch", "revision"))
           and _number(plan["start_time_s"]) and plan["start_time_s"] >= 0, "计划起点缺少仿真时基")
    q, u = _row(a["q_rad"]), _row(a["command_rad"])
    _check(len(a["limits_rad"]) == 7 and all(_row(pair, 2)[0] < pair[1] for pair in a["limits_rad"])
           and min(_row(a["speed_limits_rad_s"])) > 0, "关节边界缺失", missing=True)
    _check(max(map(abs, _row(a["dq_rad_s"]))) <= .02 and _match(q, u, .01)
           and max(map(abs, _row(a["finger_positions_m"], 2))) <= .001, "起点不稳定或夹爪状态改变")
    # 输入限额与已锁定资产对照，不能由候选通过放宽实物限额来绕过检查。
    outer = [-2.8973, 2.8973]
    bounds = (outer, [-1.7628, 1.7628], outer, [-3.0718, -.0698], outer, [-.0175, 3.7525], outer)
    _check(all(_match(lim, expected) for lim, expected in zip(a["limits_rad"], bounds))
           and _match(a["speed_limits_rad_s"], [2.175]*4 + [2.61]*3), "关节边界与资产标定不一致")
    poses0 = chain(q, a["finger_positions_m"])
    measured = (_row(a["hand_position_m"], 3), _row(a["hand_quaternion_wxyz"], 4))
    ep, ea = pose_error(poses0[8], measured)
    _check(abs(math.hypot(*measured[1])-1) <= 1e-4 and ep < .001 and ea < .005,
           "起点手掌位姿与关节读数不一致")
    args, n, legs = plan["request"], plan["motion_steps"], plan["segments"]
    seconds = plan["seconds"]
    _check(type(seconds) is int and 1 <= seconds <= 8 and args["seconds"] == seconds
           and n == seconds*60 and plan["hz"] == 60 and plan["hold_steps"] == 90, "运动预算异常")
    _check(args["mode"] in ("delta", "goal") and args["route"] in ("direct", "auto"), "指令格式异常")
    requested = _row(args["angles"])
    goal = requested if args["mode"] == "goal" else [p+d if d else y for p, y, d in zip(q, u, requested)]
    _check(_match(plan["goal_rad"], goal) and _match(plan["delta_rad"], [b-x for b, x in zip(goal, q)])
           and .01-1e-8 <= max(map(abs, plan["delta_rad"])) <= 1.6+1e-8, "原始目标不符")
    _check(len(legs) in (1, 2) and (args["route"] == "auto" or len(legs) == 1)
           and plan["route"]["chosen"] == ("direct" if len(legs) == 1 else "via"), "路径段数或模式异常")
    obstacle = plan["obstacle"]
    xyz = _row(obstacle["center_m"], 3)
    _check(abs(xyz[2]-.2125)<1e-5 and _match(obstacle["size_m"], [.06, .06, .425]), "立柱尺寸或高度不符")
    _check(.18-1e-6 <= xyz[0] <= .66+1e-6 and abs(xyz[1]) <= .57+1e-6
           and separation(poses0, xyz)[0] >= .025, "实测起点外部间距或立柱坐标超出范围")
    _check(all(len(plan[k]) == n+1 for k in ("reference_rad", "positions_rad", "hand_path_m")),
           "参考序列长度不符", missing=True)
    lags = [0.]*7
    if "compensation" in plan:
        axes = plan["compensation"]["axes"]
        lags = _row([t["lag_s"] for t in axes])
        _check([t["joint"] for t in axes] == list(JOINTS) and 0 <= min(lags) <= max(lags) <= .22
               and max(lags) > 0 and all(r["used"] == (r["lag_s"] > 0) and
               (not r["used"] or (r["samples"] >= 30 and 0 <= r["residual_rmse_rad"] <= .01
               and r["lag_s"] == r["estimate_s"])) for r in axes), "补偿证据不合规")
    last, offset = u, 0
    speeds, accelerations = [0.]*7, [0.]*7
    minimum = (math.inf, "", "", 0)
    for leg in legs:
        steps = leg["steps"]
        target = _row(leg["to_rad"])
        _check(type(steps) is int and steps*len(legs) == n and _match(leg["from_rad"], last),
               "段时间或接续角不符")
        delta = [abs(y-x) for x, y in zip(last, target)]
        span = max(delta)
        _check(span >= 1e-5, "存在无运动段")
        cap = min(min(.55, v)*span/d for d, v in zip(delta, a["speed_limits_rad_s"]) if d)
        points = _verify_model(leg, span, steps/60, cap)
        controls = [_axis_controls(points, i, last[i], target[i], span, steps/60, lags[i], a) for i in range(7)]
        for i, (_, _, v, acc) in enumerate(controls):
            speeds[i], accelerations[i] = max(speeds[i], v), max(accelerations[i], acc)
        # 关节速度上界乘下游长度界，按半个物理步扣除扫掠余量。独立覆盖驱动与参考。
        guard = sum(c[2]*r for c, r in zip(controls, (1.54, 1.54, 1.16, 1.08, .68, .68, .51))) / 120
        for j in range(steps+1):
            k = j + offset
            for index, name in enumerate(("reference_rad", "positions_rad")):
                row = plan[name][k]
                _check(_match(row, [_bernstein(c[index], j/steps) for c in controls]), "逐轴重采样不一致")
                if index and row == plan["reference_rad"][k]:
                    continue
                poses = chain(row, a["finger_positions_m"])
                if index == 0:
                    _check(_match(plan["hand_path_m"][k], poses[8][0]), "手部预览与关节不一致")
                distance, link, other = separation(poses, xyz)
                minimum = min(minimum, (distance-guard, link, other, k))
        offset += steps
        last = target
    _check(_match(last, goal) and _match(plan["positions_rad"][-1], goal), "末段偏离目标")
    _check(minimum[0] >= .025, "独立检查发现扫掠余量不足")
    return {"verdict": "passed", "checked_segments": len(legs), "speed_upper_rad_s": speeds,
            "acceleration_upper_rad_s2": accelerations, "min_clearance_lower_m": minimum[0],
            "closest_link": minimum[1], "closest_object": minimum[2], "closest_index": minimum[3]}


def check_profile(plan):
    try:
        return _proof(plan)
    except _Rejected as exc:
        return exc.value
    except (TypeError, ValueError, KeyError, IndexError, ArithmeticError):
        return {"verdict": "insufficient", "reason": "七轴候选证据不完整或格式不符"}


def _obstacle_path(plan, slides, total):
    """从独立的移动请求重建逐步立柱位置，防止只凭两次读数接受中途静止或跳跃。"""
    xy = plan["obstacle"]["center_m"][:2]
    cursor = plan["start_step"]
    result = []
    for slide in slides:
        n, first, accepted = slide["steps"], slide["first_step"], slide["accepted_step"]
        start, end = _row(slide["from_m"], 2), _row(slide["to_m"], 2)
        _check(all(type(v) is int for v in (n, first, accepted)) and 1 <= n <= 120
               and slide["plan_id"] == plan["plan_id"] and cursor <= accepted < first <= accepted+2
               and first+n-1 <= plan["start_step"]+min(total, plan["motion_steps"])
               and _match(xy, start) and .18 <= end[0] <= .66 and -.57 <= end[1] <= .57
               and .001 <= math.dist(start, end) <= .012*n, "立柱请求与执行窗口不符")
        # 早期归档没有读回计数，仍按下面的逐步插值复核。有计数的回执还必须与末步匹配。
        if "observed_steps" in slide or "last_step" in slide:
            _check(slide.get("observed_steps") == n and slide.get("last_step") == first+n-1,
                   "立柱读回计数或末步与轨迹不符")
        result.extend([xy]*(first-cursor-1))
        for j in range(1, n+1):
            result.append([a+(b-a)*j/n for a, b in zip(start, end)])
        xy = end
        cursor = first+n-1
    return result + [xy]*(total-len(result))


def _feedback(plan, samples, slides=(), stop_after=None):
    proof = _proof(plan)
    n, total = plan["motion_steps"], plan["motion_steps"] + 90
    if stop_after is not None:
        # 停车只验证触发前的前缀和之后的保持指令，不把撤回的原目标算作已经到达。
        _check(0 < stop_after < n and slides, "无有效的制动时点或移动请求", missing=True)
        stop = _row(samples[stop_after-1]["q_rad"])
        last = slides[-1]["first_step"] + slides[-1]["steps"] - 1
        total = stop_after + max(90, last - plan["start_step"] - stop_after + 10)
    _check(isinstance(samples, list) and len(samples) == total, "七轴运动缺步", missing=True)
    expected_post = _obstacle_path(plan, slides, total)
    a = plan["start"]
    prior = plan["obstacle"]["center_m"]
    finger_hits = plan["start_contacts"]["closed_finger_hits"]
    peak, rms, peak_step = [0.]*7, [0.]*7, [0]*7
    max_command = settle = late_speed = ratio = hand_peak = rotation_peak = 0.
    position_error = angle_error = 0.
    closest = (math.inf, "", "", 0)
    changes = 0
    for k, sample in enumerate(samples, 1):
        _check(sample["epoch"] == plan["epoch"] and sample["step"] == plan["start_step"]+k
               and _number(sample["t_s"]) and abs(sample["t_s"]-plan["start_time_s"]-k/60) < 1e-5,
               "样本跨轮次或时间不连续", missing=True)
        q, dq, u = (_row(sample[name]) for name in ("q_rad", "dq_rad_s", "command_rad"))
        fingers = _row(sample["finger_positions_m"], 2)
        _check(max(map(abs, fingers)) < .001, "空载夹爪已改变")
        idx = min(k, n)
        goals, commands = plan["reference_rad"][idx], plan["positions_rad"][idx]
        if stop_after is not None and k > stop_after:
            goals = commands = stop
        for i, (lo, hi) in enumerate(a["limits_rad"]):
            _check(lo <= q[i] <= hi and abs(q[i]-commands[i]) <= .20, "测量越限或驱动跟踪异常")
            ratio = max(ratio, abs(dq[i]) / a["speed_limits_rad_s"][i])
            max_command = max(max_command, abs(u[i]-commands[i]))
            err = abs(goals[i]-q[i])
            rms[i] += err*err
            if err >= peak[i]:
                peak[i], peak_step[i] = err, sample["step"]
            if k > total-10:
                settle, late_speed = max(settle, err), max(late_speed, abs(dq[i]))
        links = sample["links_xyzw"]
        _check(len(links) == len(LINKS), "连杆反馈缺失", missing=True)
        actual = [tensor_pose(_row(t)) for t in links]
        for measured_pose, predicted_pose in zip(actual, chain(q, fingers), strict=True):
            ep, ea = pose_error(measured_pose, predicted_pose)
            position_error, angle_error = max(position_error, ep), max(angle_error, ea)
        _check(_match(sample["hand_position_m"], actual[8][0]), "手掌读数与连杆张量不一致")
        hand_error, rotation = pose_error(actual[8], chain(goals, a["finger_positions_m"])[8])
        hand_peak, rotation_peak = max(hand_error, hand_peak), max(rotation, rotation_peak)
        post = _row(sample["post_m"], 3)
        _check(abs(post[2]-.2125) <= 1e-5 and math.dist(post, prior) <= .01201
               and _match(post[:2], expected_post[k-1]), "障碍物位置不连续或偏离指令")
        changes += int(math.dist(prior, post) > 1e-6)
        prior = post
        _check(sample["contact_ready"] is True, "接触报告通路未完成标定", missing=True)
        _check(type(sample["closed_finger_hits"]) is int and sample["closed_finger_hits"] > finger_hits,
               "缺少本步的闭合双指接触证据", missing=True)
        finger_hits = sample["closed_finger_hits"]
        _check(type(sample["contact_count"]) is int and sample["contact_count"] == 0, "检测到禁碰物体接触")
        d, who, what = separation(actual, post)
        _check(_number(sample["gap_m"]) and abs(max(0., d)-max(0., sample["gap_m"])) <= 2e-5,
               "实测间距复算不一致")
        closest = min(closest, (d, who, what, sample["step"]))
    _check(max_command < 1e-5 and ratio <= 1.0 and max(peak) <= .2, "驱动目标、跟踪或速度超限")
    _check(settle <= .01 and late_speed < .02, "最后十步没有稳定")
    _check(position_error < .001 and angle_error < .005, "实测连杆变换与关节几何不符")
    _check(closest[0] >= .012, "实测包围盒间距不足")
    scope = "controlled_stop_only" if stop_after is not None else "panda7_closed_gripper_post_bench_probe"
    return {"verdict": "passed", "scope": scope, "profile": proof,
            "steps": total, "peak_step": peak_step, "max_tracking_error_rad": peak,
            "rms_error_rad": [math.sqrt(s/total) for s in rms],
            "final_error_rad": [abs(x-y) for x, y in zip(q, goals)],
            "last_10_max_error_rad": settle, "last_10_peak_speed_rad_s": late_speed,
            "max_command_error_rad": max_command, "max_speed_fraction": ratio,
            "max_fk_discrepancy_m": position_error, "max_fk_discrepancy_rad": angle_error,
            "hand_peak_m": hand_peak, "hand_peak_rad": rotation_peak, "hand_final_m": hand_error,
            "hand_final_rad": rotation, "obstacle_motion_steps": changes, "contact_count": 0,
            "closed_finger_events": finger_hits - plan["start_contacts"]["closed_finger_hits"],
            "min_clearance_lower_m": closest[0], "closest_link": closest[1], "closest_object": closest[2],
            "closest_step": closest[3]}


def check_tracking(plan, samples, slides=()):
    try:
        return _feedback(plan, samples, slides)
    except _Rejected as exc:
        return exc.value
    except (TypeError, ValueError, KeyError, IndexError, ArithmeticError):
        return {"verdict": "insufficient", "reason": "七轴反馈缺少逐步关节、张量或接触读数"}


def _interruption(error):
    """复算风险、停车与暂停快照的绑定。仅这一小段通过后才允许按原目标接续求解。"""
    plan, risk, recovery = error["trajectory"], error["risk"], error["recovery"]
    prefix, holds = error["samples"], error["brake_samples"]
    _check(error["code"] == "PATH_INTERRUPTED" and error["plan_id"] == plan["plan_id"]
           and isinstance(prefix, list) and isinstance(holds, list) and prefix and holds,
           "缺少中断过程或原计划", missing=True)
    report = _feedback(plan, prefix + holds, error["slides"], len(prefix))
    # 使用独立四元数几何复原触发时的立柱，以及当时尚未执行的参考和驱动曲线。
    trigger, last = prefix[-1], holds[-1]
    k = risk["threatened_index"]
    xyz = trigger["post_m"]
    _check(type(k) is int and len(prefix) <= k <= plan["motion_steps"]
           and trigger["step"] == risk["trigger_step"] and _match(risk["post_m"], xyz[:2])
           and math.dist(xyz, (prefix[-2] if len(prefix) > 1 else
                         {"post_m": plan["obstacle"]["center_m"]})["post_m"]) > 1e-6,
           "风险步或立柱读数不匹配")
    reserve = .025 + sum(r*v for r, v in zip((1.54, 1.54, 1.16, 1.08, .68, .68, .51),
                                             report["profile"]["speed_upper_rad_s"]))/120
    distance = min(separation(chain(plan[name][k], plan["start"]["finger_positions_m"]), xyz,
                              post_only=True)[0] for name in ("positions_rad", "reference_rad"))
    _check(abs(reserve - risk["reserve_m"]) < 1e-7 and distance < reserve
           and abs(distance - max(0., risk["predicted_gap_m"])) <= 1e-5, "复算未发现所报风险")
    arm, contacts = recovery["robot"], recovery["contacts"]
    _check(recovery["physics_step"] == last["step"] == error["step"]
           and recovery["timeline"] == "paused" and recovery["epoch"] == plan["epoch"]
           and recovery["sim_time_s"] == last["t_s"] and recovery["revision"] > plan["revision"]
           and recovery["goal_rad"] == plan["goal_rad"] and recovery["instance_id"]
           and recovery["obstacle"]["center_m"] == last["post_m"]
           and recovery["obstacle"]["size_m"] == plan["obstacle"]["size_m"]
           and _contacts(contacts) == last["closed_finger_hits"],
           "恢复状态、任务目标或接触校验不一致")
    _check(all(arm[field] == last[field] for field in ("q_rad", "dq_rad_s", "command_rad",
                                                        "finger_positions_m", "hand_position_m"))
           and all(arm[field] == plan["start"][field] for field in ("asset_sha256", "joints",
                                                                     "limits_rad", "speed_limits_rad_s"))
           and _match(arm["hand_quaternion_wxyz"], [last["links_xyzw"][8][6], *last["links_xyzw"][8][3:6]]),
           "恢复关节状态与最后的张量记录不符")
    report.update(trigger_step=trigger["step"], stop_step=last["step"], hold_steps=len(holds),
                  predicted_gap_m=distance, threatened_index=k)
    return report


def check_interruption(error):
    try:
        return _interruption(error)
    except _Rejected as exc:
        return exc.value
    except (TypeError, ValueError, KeyError, IndexError, AttributeError, ArithmeticError):
        return {"verdict": "insufficient", "reason": "停车证据不完整，禁止自动接续"}
