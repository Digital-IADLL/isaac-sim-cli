"""实验验收。只读冻结规则、逐段独立验收结果和实测起点，任何代理代价都不能替代物理指标。"""

import math

from simctl.protocol import Fault, numeric


def require(ok, why):
    if not ok:
        raise Fault("STUDY_MISMATCH", why)


def compare_start(a, b):
    """含水初态会因 GPU 并行接触有小幅波动，保留差异和容差，不要求逐粒子逐位相等。"""
    require(all(a.get(k) == b.get(k) for k in ("scene", "build", "engine", "extensions", "obstacle", "tea_setup",
                                                "pick_setup", "cup", "physics_step", "sim_time_s")), "版本、布局或负载标定变化")
    for v in (a, b):
        require(v["scene_valid"] and v["timeline"] == "paused" and not v["manual"] and not v.get("preview_id")
                and v["physics_step"] == 120 and not (v.get("tracking") or {}).get("fault")
                and v["contacts"]["calibrated"] and not v["contacts"]["forbidden_count"]
                and v["payload"]["dynamic"] and v["payload"]["bench_hits"] and v["rmpflow"]["ready"],
                "需要独立专用场景的暂停初态和有效接触信号")
    require(all(a["robot"][k] == b["robot"][k] for k in ("asset_sha256", "joints", "limits_rad", "speed_limits_rad_s"))
            and all(a["payload"].get(k) == b["payload"].get(k) for k in ("path", "mass_kg", "dimensions_m")),
            "资产、限位、负载质量或尺寸不符")
    delta = {}
    for obj, key, tol in (("robot", "q_rad", .0005), ("robot", "dq_rad_s", .005),
                          ("robot", "finger_positions_m", .0002), ("payload", "position_m", .0005),
                          ("payload", "velocity_m_s", .002), ("payload", "omega_rad_s", .02)):
        diff = math.dist(a[obj][key], b[obj][key])
        require(diff <= tol, "初始偏差超过对照容差 "+key)
        delta[key] = {"measured": diff, "tolerance": tol}
    q, p = a["payload"]["wxyz"], b["payload"]["wxyz"]
    rotation = min(math.dist(q, p), math.dist(q, [-x for x in p]))
    require(rotation <= .001, "负载初始旋转不符")
    delta["quaternion_chord"] = {"measured": rotation, "tolerance": .001}
    if a["scene"] == "pour":
        for v in (a["liquid"], b["liquid"]):
            require(v["count"] == 3443 and v["cup"] == 0 and v["ready"] and v["outside_at_rest"] == 0
                    and v["source"] == "positions_unsmoothed" and v["physics_hz"] == 240, "初始水量或采样源不符")
        drift = math.dist(a["liquid"]["position_m"], b["liquid"]["position_m"])
        require(drift <= .001, "初始液体质心偏差超过一毫米")
        delta["water_center_m"] = {"measured": drift, "tolerance": .001}
    return delta


def check_prediction(row, payload):
    """由原始物理读数比较登记的假设。预测被反驳和任务失败分别报告，不允许互相替代。"""
    forecast = row.get("prediction")
    if not forecast:
        return
    if forecast["metric"] == "weak_effort_n":
        # 60 Hz 下 10 步是 1/6 秒，用窗口首步前和末步的累积冲量差求两侧平均力。
        close = [s["payload"]["impulse_sum_ns"] for s in payload["samples"] if s["phase"] == "close"]
        require(len(close) >= 11 and forecast["window"] == "close_last_10", "缺少夹持冲量窗口")
        value = min((close[-1][i]-close[-11][i])*6 for i in (0, 1))
    else:
        require(forecast["metric"] == "minimum_window_fraction" and forecast["window"] == "pour_and_settle_min",
                "未知的模型预测指标")
        liquid = payload["verification"]["liquid"]
        value = min(liquid["tilted_fraction"], liquid["retained_fraction"])
    require(numeric(value, 0., 1000.) and numeric(forecast["tolerance"], 0., 1000.), "预测或观测值无效")
    error = value-forecast["expected"]
    row["metrics"]["prediction_check"] = dict(measured=value, error=error, within_tolerance=abs(error) <= forecast["tolerance"])


def assess(task, row, answer):
    """只在已通过独立停车验证的中转段允许接续。滑移和低入杯虽然能提供反馈，本轮仍失败。"""
    error = answer.get("error", {})
    code = error.get("code")
    outcome = answer.get("result", error.get("evidence", {}))
    proof = outcome.get("verification", {})
    stop = error.get("stop_verification", {})
    verified = stop.get("verdict") == "passed"
    n = len(row["receipts"])
    metrics = row["metrics"]
    if code == "SLIP_STOP" and task == "transfer" and verified and stop.get("scope") == "slip_diagnosis_only":
        check_prediction(row, error)
        metrics.update(mean_effort_n=stop["mean_effort_n"], slip_m=stop["slip_m"])
        row.update(outcome="SLIP_STOP" if "retune" not in error["trajectory"] else "RETRY_SLIPPED",
                   simulation_seconds=stop["steps"]/60.)
        return True
    if task == "relay" and n == 2 and code == "LOAD_INTERRUPTED" and verified and stop.get("scope") == "loaded_hold_only":
        require(row.get("slide") and error["execution_id"] == answer["request_id"], "中转停车来源不符")
        metrics.update(trigger_step=stop["trigger_step"], stop_step=stop["stop_step"], hold_slip_m=stop["peak_slip_m"])
        row["simulation_seconds"] += (stop["stop_step"]-error["trajectory"]["start_step"])/60.
        row["interruption"] = answer["request_id"]
        return False
    low = (task == "pour" and code == "VERIFICATION_FAILED" and proof.get("reason") == "CUP_FRACTION_LOW"
           and proof.get("motion_verified") is True and proof.get("verdict") == "failed")
    if not low and (not answer["ok"] or proof.get("verdict") != "passed"):
        row["outcome"] = code or "MISSING_PROOF"
        if error.get("trajectory") and error.get("samples"):
            # 保留保护中断的位置和原因，不把未完成的片段当成完整任务认证。
            metrics["unverified_stop"] = {k: error[k] for k in
                                          ("code", "phase", "step", "gap_m", "link", "message") if k in error}
            row["simulation_seconds"] += len(error["samples"])/60.
        return True
    require(proof["forbidden"] == 0 and outcome["timeline"] == "paused" and outcome["scene_valid"] is True
            and outcome["epoch"] == row["epoch"], "本段存在禁止接触、轮次或停稳异常")
    check_prediction(row, outcome)
    row["simulation_seconds"] += proof["steps"]/proof.get("physics_hz", 60)
    if task == "pour":
        water = proof["liquid"]
        require(proof["scope"] == "pour" and proof["motion_verified"] and proof["water"]
                and water["rule"] == "pour-pbd-v1" and water["count"] == 3443 and water["threshold"] == .25
                and len(water["samples"]) == 13 and water["met"] is (not low), "液体或动作证据不完整")
        metrics.update({k: water[k] for k in ("tilted_fraction", "retained_fraction", "spilled_fraction", "remaining_fraction")})
        metrics.update({k: proof[k] for k in ("max_slip_m", "return_error_m", "outbound_m", "min_pot_gap_m", "mean_dwell_deg")})
        metrics["terminal_counts"] = water["samples"][-1]
        row.update(outcome="CUP_FRACTION_LOW" if low else "passed", score=water["retained_fraction"], feasible=not low)
    else:
        require(proof["scope"] == "pick", "方块任务缺少独立抓放验证")
        if task == "relay":
            if n == 1:
                metrics["first_error_m"] = proof["placement_error_m"]
                return False
            if n != 3 or not row.get("interruption") or proof.get("resumed_from") != row["interruption"]:
                row["outcome"] = "MISSING_REPLAN"
                return True
        metrics.update(placement_error_m=proof["placement_error_m"], peak_slip_m=proof["peak_slip_m"])
        row.update(outcome="passed", score=max(metrics.get("first_error_m", 0.), metrics["placement_error_m"]), feasible=True)
    return True


def recompute(task, receipt, prior=None):
    """离线读取原始测量再走验收器，拒绝只替换 verdict 或指标的归档。"""
    from validation import tasks, tea
    error = receipt.get("error", {})
    if error.get("code") in ("SLIP_STOP", "LOAD_INTERRUPTED"):
        verify = tasks.check_slip if error["code"] == "SLIP_STOP" else tasks.check_loaded
        expected = verify(error)
        require(expected == error.get("stop_verification") and expected["verdict"] == "passed", "物理中断证据复算不符")
        return
    if (not receipt["ok"] and "evidence" not in error and error.get("samples")
            and error.get("code") not in (None, "VERIFICATION_FAILED", "VERIFICATION_MISSING")):
        # 仅核对失败记录的现场和时间顺序，缺少终态没有资格进入排名。
        plan, samples = error["trajectory"], error["samples"]
        stride = plan.get("substeps", 1)
        require(all(s["epoch"] == plan["epoch"] and s["step"] == plan["start_step"]+i*stride
                    for i, s in enumerate(samples, 1)) and error["plan_id"] == plan["plan_id"],
                "中断轨迹与预览或物理步不一致")
        return
    payload = receipt.get("result", error.get("evidence"))
    require(payload is not None and "samples" in payload, "没有可复算的物理证据")
    plan = payload["trajectory"]
    proof = tea.check(plan, payload) if task == "pour" else tasks.check(plan, payload, prior=prior)
    require(proof == payload["verification"] and (proof["verdict"] == "passed") == receipt["ok"], "实测指标与独立复算不一致")
