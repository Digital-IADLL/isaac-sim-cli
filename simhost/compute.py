"""有界地启动数值计算和验收进程。只传结构化数据，不运行用户提供的程序。"""

import os
from pathlib import Path
import subprocess
import sys
import threading

from simctl.protocol import Fault, decode, encode
from .ipc import HOME


ROOT = Path(__file__).resolve().parents[1]
SLOT = threading.BoundedSemaphore(1)


def _run(script, payload, *args, timeout=15):
    # 避免把服务启动环境中的 SSH、代理等配置传给计算进程。
    env = {k: v for k, v in os.environ.items()
           if k.upper() in {"SYSTEMROOT", "WINDIR", "TEMP", "TMP", "SYSTEMDRIVE", "COMSPEC"}}
    env.update(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", MKL_NUM_THREADS="1")
    python = Path(sys.executable).with_name("python.exe") if os.name == "nt" else Path(sys.executable)
    try:
        cp = subprocess.run([str(python), "-I", "-B", "-X", "utf8", str(ROOT / script), *args],
                            input=encode(payload), stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            timeout=timeout, env=env, cwd=ROOT,
                            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    except subprocess.TimeoutExpired as exc:
        raise Fault("COMPUTE_TIMEOUT", "独立计算耗尽墙钟预算，已终止该进程") from exc
    if cp.returncode:
        raise Fault("WORKER_EXIT", "独立计算进程退出，请检查运行时或依赖", stage=script,
                    detail=cp.stderr.decode("utf-8", "replace")[-450:])
    return decode(cp.stdout)


def solve(model, depdir=None, *, engine="osqp"):
    if engine not in ("osqp", "highs"):
        raise Fault("BAD_SOLVER", "只能选择已部署的开源求解器")
    deps = depdir or HOME / "solver"
    if not (deps / "installed.sha256").is_file():
        raise Fault("SOLVER_MISSING", "此主机尚未部署求解器")
    if not SLOT.acquire(blocking=False):
        raise Fault("SOLVER_BUSY", "已有一个求解作业，稍后再试")
    try:
        result = _run("solvers/qp.py", model, str(deps), engine, timeout=40)
        if "error" in result:
            raise Fault("BAD_MODEL", result["error"])
        solution = result["solution"]
        verify = _run("validation/verify.py", {"kind": "qp", "model": model, "solution": solution})
        return {"solution": solution, "verification": verify}
    finally:
        SLOT.release()


def solve_spec(spec, solver="auto", depdir=None, *, preview=False):
    """模型和数值结论由独立进程产生。仅在两个检查都通过时给出可供规划使用的变量值。"""
    from planning.model import compile_model

    package = compile_model(spec, solver)
    payload = {"spec": spec, "package": package}
    audit = _run("validation/models.py", payload)
    if audit["verdict"] != "passed":
        raise Fault("UNVERIFIED_MODEL", "原始表达式与求解矩阵不匹配", evidence=audit)
    if preview:
        return {**package, "spec": spec, "model_check": audit}
    out = solve(package["model"], depdir, engine=package["selection"]["engine"])
    review = _run("validation/models.py", {**payload, "solution": out["solution"]})
    return {**package, "spec": spec, "model_check": audit, "solution": out["solution"],
            "verification": review, "physical": {"verdict": "insufficient", "reason": "还未执行物理任务"}}


def verify_drop(samples, end_step):
    return _run("validation/verify.py", {"kind": "drop", "samples": samples, "end_step": end_step})


def plan_arm(view, args, prior=None):
    """隔离求解后重新采样检查，向扩展发送可确认的方案，不直接触发执行。"""
    from planning import panda, seven
    from geometry.clearance import PARK

    if prior and "recovery" in prior:
        recovery = prior["recovery"]
        # 只有本服务登记的受阻执行才允许接续。严禁复位后把旧关节目标当成当前任务。
        if (any(view[key] != recovery[key] for key in ("epoch", "revision", "physics_step", "robot", "obstacle"))
                or recovery["timeline"] != "paused"):
            raise Fault("START_CHANGED", "受阻以后起点已变，不能自动接续")
        request = {"angles": recovery["goal_rad"], "seconds": args["seconds"], "route": "auto", "mode": "goal"}
        trajectory = seven.plan(view, request, solve)
        trajectory["resumed_from"] = args["id"]
    elif prior and prior.get("trajectory", {}).get("kind") == "panda7":
        trajectory = seven.refine(view, prior, args["id"])
    elif "angles" in args:
        trajectory = seven.plan(view, args, solve)
    else:
        xy = view.get("obstacle", {}).get("center_m", PARK)[:2]
        if any(abs(x-y) > .0001 for x, y in zip(xy, PARK)):
            raise Fault("POST_ACTIVE", "单轴基线只在立柱停放时可用，请用七轴命令或先停放立柱")
        if prior is None:
            trajectory = panda.plan(view, args["delta"], args["seconds"], solve)
        else:
            from planning.refine import refine
            trajectory = refine(view, prior, args["id"])
    trajectory.update(epoch=view["epoch"], revision=view["revision"], start_time_s=view["sim_time_s"])
    verdict = _run("validation/arm.py", {"plan": trajectory})
    if verdict["verdict"] != "passed":
        raise Fault("UNVERIFIED_PLAN", "独立轨迹检查未通过", evidence=verdict)
    trajectory["profile"] = verdict
    return trajectory


def verify_arm(plan, samples, slides=()):
    return _run("validation/arm.py", {"plan": plan, "samples": samples, "slides": slides})


def verify_stop(error):
    return _run("validation/arm.py", {"interruption": error})


def verify_slip(error):
    """失败仍按失败返回，只有可证明的抬升滑移才可用于下一轮模型修订。"""
    return _run("validation/tasks.py", {"slip": error}, timeout=25)


def verify_loaded(error):
    """原任务保持失败，另以独立进程判断能否从仍夹持的停点重算。"""
    return _run("validation/tasks.py", {"interruption": error}, timeout=25)


def plan_task(view, op, args, prior=None):
    """位姿与抓放只预验目标、阶段和参考曲线。反馈产生的实际关节轨迹必须执行后另验。"""
    from planning.tasks import make_task
    if op in {"robot.tea", "robot.pour"}:
        from planning.tea import plan_tea
        task = plan_tea(view, args, solve)
        profile = _run("validation/tea.py", {"plan": task}, timeout=25)
        if profile["verdict"] != "passed":
            raise Fault("UNVERIFIED_PLAN", "茶具几何、阶段或参考约束未通过独立验收", evidence=profile)
        task["profile"] = profile
        return task
    if op == "robot.regrasp":
        from planning.regrasp import revise
        if not prior or verify_slip(prior) != prior.get("stop_verification"):
            raise Fault("BAD_RECOVERY", "原失败证据复算不一致")
        updated, change = revise(view, prior, args["id"])
        task = make_task(view, "robot.pick", updated, solve)
        task["retune"] = change
    elif op == "robot.reroute":
        from planning.resume import remaining
        updated, context = remaining(view, prior, args)
        task = make_task(view, "robot.pick", updated, solve, continuation=context)
    else:
        task = make_task(view, op, args, solve)
    source = prior if op == "robot.reroute" else None
    profile = _run("validation/tasks.py", {"plan": task, "prior": source}, timeout=25)
    if profile["verdict"] != "passed":
        raise Fault("UNVERIFIED_PLAN", "目标、阶段或平移参考未通过独立检查", evidence=profile)
    task["profile"] = profile
    return task


def verify_task(result, prior=None):
    """整包交给独立解释器，以便将末步物理证据和停稳后的快照对齐。"""
    if result["trajectory"]["kind"] == "tea":
        return _run("validation/tea.py", {"result": result}, timeout=50)
    return _run("validation/tasks.py", {"plan": result["trajectory"], "result": result,
                                        "prior": prior}, timeout=25)
