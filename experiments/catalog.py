"""本机与服务端共用的实验合同。任务只组合白名单操作，模型没有覆盖评分或扩大授权的字段。"""

from copy import deepcopy
import hashlib
import statistics

from simctl.protocol import Fault, encode, numeric


TASKS = {
    "pour": dict(scene="pour", title="带水倒茶", version="pour-pbd-v1", metric="retained_fraction",
                 unit="1", direction="max", tolerance=.005, goal=.25, minimum=.25, maximum=1.,
                 hard=["motion_verified", "no_forbidden_contact", "both_windows_ge_25pct", "returned"]),
    "transfer": dict(scene="pick", title="方块定位搬运", version="pick-xy-v1", metric="placement_error_m",
                     unit="m", direction="min", tolerance=.0005, goal=.01, minimum=0., maximum=.01,
                     hard=["verified_pick", "no_forbidden_contact", "released_at_target"]),
    "relay": dict(scene="pick", title="经中转点搬运并响应移柱", version="two-stops-v1", metric="worst_error_m",
                  unit="m", direction="min", tolerance=.0005, goal=.01, minimum=0., maximum=.01,
                  hard=["verified_pick", "measured_interruption", "verified_hold", "continuous_resume", "released_at_target"]),
}
MODES = ("collaborative", "auto", "experiment")
KEYS = {"task", "mode", "trials", "seconds", "attempt_seconds", "patience", "goal", "allow_reset", "probe",
        "route", "solver", "model", "video"}


def contract(options):
    """用户只选已公开的参数。实际门槛、版本和主指标由服务端固定，另存摘要供异机复查。"""
    if (not isinstance(options, dict) or set(options) != KEYS or not isinstance(options.get("task"), str)
            or options["task"] not in TASKS or options["mode"] not in MODES):
        raise Fault("BAD_STUDY", "需要任务名、模式及完整的实验预算")
    # 规则和用户模型在开局时冻结，防止调用者稍后原地修改对象而影响验收。
    options = deepcopy(options)
    task, mode, count = options["task"], options["mode"], options["trials"]
    rule = deepcopy(TASKS[task])
    for key, least, most in (("trials", 1, 16), ("seconds", 1, 14400), ("attempt_seconds", 1, 1200),
                             ("patience", 1, 15)):
        x = options[key]
        if type(x) is not int or not least <= x <= most:
            raise Fault("BAD_BUDGET", "实验预算超出支持范围", field=key, minimum=least, maximum=most)
    if any(type(options[k]) is not bool for k in ("allow_reset", "probe", "video")):
        raise Fault("BAD_STUDY", "复位授权、探测试验和视频必须明确")
    if ((count > 1 and not options["allow_reset"]) or (mode == "experiment" and count < 2)
            or (mode == "collaborative" and count != 1)):
        raise Fault("RESET_CONSENT", "多轮需 --allow-reset。实验至少两轮，协作只执行一轮且逐段确认")
    if (not numeric(options["goal"], rule["minimum"], rule["maximum"]) or
            options["route"] not in ("legacy", "optimized") or options["solver"] not in ("auto", "highs", "osqp")
            or (task != "pour" and options["route"] != "optimized")
            or (options["probe"] and task == "relay") or (options["model"] is not None and
            (not isinstance(options["model"], dict) or options["probe"]))):
        raise Fault("BAD_STUDY", "目标、路线、模型或求解器与任务不兼容")
    if options["model"] is not None:
        if len(encode(options["model"])) > 16384:
            raise Fault("BAD_STUDY", "实验内的首轮自定义模型最多 16 KiB")
        from planning.model import compile_model
        from .proposals import validate_binding
        compile_model(options["model"], options["solver"])
        validate_binding(task, options["model"])
    if task == "pour" and options["solver"] == "highs" and (not options["model"] or count > 1):
        raise Fault("BAD_SOLVER", "内置倒茶修订包含平方损失，需使用 auto 或 osqp")
    body = {"schema": "simctl.study/1", "settings": options, "rule": rule,
            "tie_break": ["simulation_seconds", "primary_score", "attempt"], "seed": "deterministic_scene_no_rng",
            "repeat": "fresh_epoch" if mode == "experiment" else "none"}
    return {**body, "sha256": hashlib.sha256(encode(body)).hexdigest()}


def settings(task, mode="collaborative", *, trials=None, seconds=None, attempt_seconds=None, patience=2, goal=None,
             allow_reset=False, probe=False, route="optimized", solver="auto", model=None, video=False):
    if task not in TASKS:
        raise Fault("BAD_STUDY", "未注册的任务")
    n = trials if trials is not None else 3 if mode == "experiment" else 2 if mode == "auto" and allow_reset else 1
    t = attempt_seconds if attempt_seconds is not None else 650 if task == "pour" else 300
    result = dict(task=task, mode=mode, trials=n, seconds=seconds if seconds is not None else n*t+120,
                  attempt_seconds=t, patience=patience, goal=TASKS[task]["goal"] if goal is None else goal,
                  allow_reset=allow_reset, probe=probe, route=route, solver=solver, model=model, video=video)
    return contract(result)["settings"]


def rank(policy, trials):
    """先取最优值的容差带，再按耗时和轮次排序，避免两两近似相等造成排序不传递。"""
    rule = policy["rule"]
    available = [r for r in trials if r["role"] == "candidate" and r["feasible"] is True
                 and numeric(r.get("score"), 0., 1.) and numeric(r.get("simulation_seconds"), 0., 1800.)]
    # 用户若给出更严格的目标，不能让一个刚好未达标的快速方案借助容差占据首位。
    sign = 1 if rule["direction"] == "min" else -1
    order = []
    while available:
        group = [r for r in available if achieved(policy, r)] or available
        best = min(sign*r["score"] for r in group)
        group = [r for r in group if sign*r["score"] <= best + rule["tolerance"]]
        order.extend(r["attempt"] for r in sorted(group, key=lambda r: (r["simulation_seconds"], sign*r["score"], r["attempt"])))
        available = [r for r in available if r not in group]
    return order


def achieved(policy, row):
    if not row or row["feasible"] is not True or not numeric(row.get("score"), 0., 1.):
        return False
    goal = policy["settings"]["goal"]
    return row["score"] >= goal if policy["rule"]["direction"] == "max" else row["score"] <= goal


def decision(policy, rows):
    """返回下一步。批量模式保留最后一轮复验，已触发的物理故障不得为追求排名而自动重置。"""
    cfg = policy["settings"]
    order = rank(policy, rows)
    best = order[0] if order else None
    if not rows:
        return "candidate", None
    last = rows[-1]
    if last["role"] == "repeat":
        require_repeat = best and last["source"] == best and achieved(policy, last) and achieved(policy, rows[best-1])
        return ("verified" if require_repeat else "repeat_below_goal"), best
    if not last["feasible"] and last["outcome"] not in ("SLIP_STOP", "CUP_FRACTION_LOW"):
        return "halted", best
    if cfg["mode"] != "experiment" and achieved(policy, last):
        return "achieved", best
    if len(rows) >= cfg["trials"]:
        return "trial_limit", best
    if cfg["mode"] == "experiment" and best and (len(rows) == cfg["trials"]-1 or len(rows)-best >= cfg["patience"]):
        return "repeat", best
    if len(rows)-(best or 0) >= cfg["patience"]:
        return "no_improvement", best
    return "candidate", best


def summarize(policy, rows, reason):
    ranking = rank(policy, rows)
    best = ranking[0] if ranking else None
    group = [r for r in rows if r["attempt"] == best or r["role"] == "repeat" and r["source"] == best]
    scores = [r["score"] for r in group if r["feasible"]]
    worst = min if policy["rule"]["direction"] == "max" else max
    verdict = ("passed" if reason in ("verified", "achieved") else
               "cancelled" if reason in ("cancelled", "rejected") else "failed")
    return {"policy_sha256": policy["sha256"], "task": policy["settings"]["task"], "mode": policy["settings"]["mode"],
            "reason": reason, "verdict": verdict,
            "ranking": ranking, "best_attempt": best, "trials": rows,
            "best_series": {"count": len(group), "succeeded": sum(achieved(policy, r) for r in group),
                            "median": statistics.median(scores) if scores else None,
                            "worst": worst(scores) if scores else None, "failed_trials_excluded_from_scores": len(group)-len(scores)}}
