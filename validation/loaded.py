"""独立复算移动柱与带载停车。只依赖物理记录和已登记的任务边界，不执行控制器代码。"""

import math

from simctl.protocol import valid_id
from validation.handling import require, vector


def margin(start, goal, old, new):
    """在相对坐标中计算分离余量。两个线段扫过的相对位置是四个端点差张成的平行四边形。

    将这个集合和原点周围的腕部保留矩形投影到世界轴及边法线上。
    两实体交叠时所有轴的余量都非正。退化为一条线或一点时忽略零向量。
    """
    corners = [(x[0]-y[0], x[1]-y[1]) for x in (start, goal) for y in (old, new)]
    a, b, c, _ = corners
    directions = [(0., 1.), (1., 0.)] + [(p[1]-a[1], a[0]-p[0]) for p in (b, c)]
    best = -math.inf
    for u, v in directions:
        length = math.sqrt(u*u+v*v)
        if length <= 1e-12:
            continue
        values = [u*x+v*y for x, y in corners]
        width = abs(u)*.15+abs(v)*.19
        best = max(best, (max(min(values), -max(values))-width)/length)
    return best


def trajectory(task, result, interruption):
    """逐步重建移柱指令，核对已接收、首次观察、末次观察、速度及最早阻挡时刻。"""
    samples, slides = result["samples"], result["slides"]
    n = task["start_step"]
    require(type(slides) is list and len(slides) <= 2 and len(samples) > 0,
            "移动柱次数或运行证据不符")
    require(task["request"].get("dynamic") is True and "segments" not in task
            and result["revision"] == task["revision"]+bool(slides), "试验类型或柱位修订号不符")
    position = task["obstacle"]["center_m"]
    scheduled = {}
    previous_end = n
    for s in slides:
        count, first, last, accepted = (s[k] for k in ("steps", "first_step", "last_step", "accepted_step"))
        require(all(type(v) is int for v in (first, last, count, accepted, s["observed_steps"]))
                and 1 <= count <= 120 and s["plan_id"] == task["plan_id"] and previous_end <= accepted
                and n < accepted < first <= accepted+2 and last == first+count-1 <= n+len(samples)
                and s["observed_steps"] == count, "移柱计划、进度或时序不符")
        row = samples[accepted-n-1]
        phase = row["phase"]
        # 第一次侵入应让机械臂切到保持，已受理的柱运动仍会继续，不能要求首末步都在平移段。
        phases = {phase}
        if interruption and phase == "carry":
            phases.add("carry_hold")
        budget = 150 if phase == "carry_hold" else task["phases"][4]["steps"]
        reserve = 30 if phase == "carry_hold" else 3
        require(phase in ("carry", "carry_hold") and budget >= row["tick"]+count+reserve
                and all(r["phase"] in phases for r in samples[first-n-1:last-n]),
                "移动越过允许窗口")
        start, end = s["from_m"], s["to_m"]
        require(vector(start, 2) and vector(end, 2) and .18 <= end[0] <= .66 and -.57 <= end[1] <= .57
                and .001 <= math.dist(start, end) <= .012*count and start == row["post_m"][:2], "立柱移动参数不合法")
        for i in range(1, count+1):
            scheduled[first+i-1] = ([(x*(count-i)+y*i)/count for x, y in zip(start, end)], end)
        previous_end = last

    risk = None
    for tick, row in enumerate(samples, n+1):
        post = row["post_m"]
        target, destination = scheduled.get(tick, (position[:2], post[:2]))
        require(vector(post, 3) and abs(post[2]-.2125) < 1e-5 and math.dist(post[:2], target) <= 1e-5
                and (tick in scheduled or post == position), "未登记的柱位、移动时序或实测偏差")
        if row["phase"] == "carry":
            goal = task["request"]["to"]
            gap = margin(row["links_xyzw"][8], goal, position, destination)
            require(type(row["sweep_margin_m"]) in (float, int) and abs(gap-row["sweep_margin_m"]) < 1e-8,
                    "移动柱预测间距不符")
            if gap <= 1e-9 and risk is None:
                risk = (tick, gap, destination, post)
        position = post
    require(result["obstacle"] == {"center_m": position, "size_m": [.06, .06, .425]},
            "停点立柱与末步不同")
    if interruption is None:
        require(risk is None, "检测到潜在阻挡后仍执行了旧指令")
    else:
        record = interruption["risk"]
        require(risk is not None and slides and record["trigger_step"] == risk[0]
                and abs(record["predicted_margin_m"]-risk[1]) < 1e-8
                and record["target_m"] == risk[2] and record["post_m"] == risk[3]
                and record["goal_m"] == task["request"]["to"], "没有在首次预测侵入时触发")
    return sum(s["observed_steps"] for s in slides)


def brake(task, rows, cursor, ev):
    """复核保持段。之前的滑移和抓取偏移仍由同一验收器累计，不依赖停机端自报。"""
    before = rows[cursor-1]
    actual = before["links_xyzw"][8]
    anchor, quat = actual[:3], [actual[6], *actual[3:6]]
    phase = {"name": "carry_hold", "hand_m": anchor, "wxyz": quat, "width_m": before["command_width_m"]}
    tail = rows[cursor:]
    require(len(tail) == 150, "缺少完整的带载保持窗口")
    for k, row in enumerate(tail, 1):
        require(row["phase"] == "carry_hold" and row["holding"] is True and row["tick"] == k
                and row["epoch"] == task["epoch"] and row["step"] == before["step"]+k
                and abs(row["t_s"]-task["start_time_s"]-(cursor+k)/60) < .0002, "保持段时间、步数或轮次异常")
        require(row["reference_m"] == anchor == row["attractor_m"] and row["attractor_wxyz"] == quat
                and row["command_width_m"] == phase["width_m"] and row["command_rad_s"] == [0.]*7
                and vector(row["command_rad"], 7) and math.dist(row["command_rad"], before["q_rad"]) < 1e-5,
                "撤回后又改变了关节保持指令、指间目标或速度前馈")
        require(math.dist(row["payload"]["position_m"], before["payload"]["position_m"]) <= .005,
                "保持时物块偏离触发位置超过 5 毫米")
        stable = k > len(tail)-10
        actual = ev.sample(row, phase, stable, False)
        if stable:
            require(max(map(abs, row["dq_rad_s"])) <= .015
                    and max(map(abs, row["payload"]["finger_speed_m_s"])) < .004
                    and max(abs(q-r) for q, r in zip(before["q_rad"], row["q_rad"])) < .01
                    and row["post_m"] == tail[-1]["post_m"], "末十步夹持或障碍尚未稳定")
    return actual


def stop_report(task, error, observed, ev):
    """只认证受控停车及其可供重算的实测条件，原抓放仍未完成。"""
    stopped = error["stopped"]
    trigger = error["risk"]["trigger_step"]
    rid = error["execution_id"]
    tracking = stopped["tracking"]
    require(valid_id(rid) and valid_id(error["instance_id"]) and valid_id(task["plan_id"])
            and tracking["fault"] == "LOAD_INTERRUPTED" and tracking["execution_id"] == rid
            and tracking["support"] == {"left": True, "right": True, "bench": False}
            and tracking["phase"] == "carry_hold" and tracking["stopped"] is True
            and tracking["post_steps"] == observed and stopped["running_plan_id"] is None
            and abs(tracking["slip_m"]-ev.last_slip) < 1e-6 and abs(tracking["arm_post_gap_m"]
                - error["samples"][-1]["arm_post_gap_m"]) < 1e-6
            and stopped["preview_id"] is None and ev.pinch is not None, "停机身份、双指状态或预览不符")
    samples = error["samples"]
    stopped_rows = samples[-150:]
    tip = samples[-151]["payload"]["position_m"]
    # 用首个连续十步低速窗口的末步表示已确认低速。柱运动、机械臂低速与时间线暂停分别计时。
    low_speed = 0
    settled_step = None
    for row in stopped_rows:
        p = row["payload"]
        slow = (max(map(abs, row["dq_rad_s"])) <= .015 and math.hypot(*p["velocity_m_s"]) < .012
                and max(map(abs, p["finger_speed_m_s"])) < .004 and math.hypot(*p["omega_rad_s"]) < .25)
        low_speed = low_speed+1 if slow else 0
        if low_speed >= 10:
            settled_step = row["step"]
            break
    require(settled_step is not None, "保持中未出现连续十步低速窗口")
    # 重新规划时必须保留夹紧末步的基准。初始台面高度取原物块状态，禁止用悬空高度代替。
    handoff = {"based_on": rid, "instance_id": error["instance_id"], "source_plan_id": task["plan_id"],
               "grip_offset_m": ev.pinch, "origin_m": task["start_payload"]["position_m"],
               "original": task["request"], "stop_step": error["step"]}
    return {"verdict": "passed", "scope": "loaded_hold_only", "trigger_step": trigger,
            "stop_step": error["step"], "hold_steps": 150, "observed_steps": observed,
            "low_speed_confirmed_step": settled_step,
            "trigger_speed_m_s": math.hypot(*samples[-151]["payload"]["velocity_m_s"]),
            "peak_slip_m": ev.max_slip, "min_arm_post_gap_m": ev.min_post, "min_payload_gap_m": ev.min_external,
            "min_carry_bottom_m": ev.min_floor, "bilateral_steps": ev.bilateral,
            "max_hold_shift_m": max(math.dist(tip, r["payload"]["position_m"]) for r in stopped_rows),
            "max_final_joint_speed_rad_s": max(max(map(abs, r["dq_rad_s"])) for r in stopped_rows[-10:]),
            "forbidden": 0, "handoff": handoff}


def same_hold(plan, prior):
    """重规划只能调整水平参考时间和路线，原动作与当前执行须在同一个物理步无缝交接。"""
    state = prior["stopped"]
    context = plan["continuation"]
    original = prior["trajectory"]["request"]
    require(prior["stop_verification"]["handoff"] == context and plan["kind"] == "pick"
            and "retune" not in plan and plan["plan_id"] != context["source_plan_id"]
            and plan["request"] == {"to": original["to"], "compression": original["compression"],
                                    "lift": original["lift"], "route": "auto", "seconds": plan["request"]["seconds"]}
            and plan["start_step"] == state["physics_step"] and plan["start_time_s"] == state["sim_time_s"]
            and plan["start"] == state["robot"] and plan["start_contacts"] == state["contacts"]
            and plan["start_payload"] == state["payload"]
            and all(plan[k] == state[k] for k in ("obstacle", "revision", "epoch", "pick_setup")),
            "接续更换了起点、目标、滑移基准或夹紧量")
