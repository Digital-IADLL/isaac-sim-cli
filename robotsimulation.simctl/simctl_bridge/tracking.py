"""协作执行器。先绑定预览起点，再逐步发送关节目标和读取 PhysX 实测量。"""

import time

from simctl.protocol import Fault


def _identity(guard):
    return tuple(guard[k] for k in ("instance_id", "lease", "revision", "epoch"))


def _check_start(controller, plan):
    current = controller._snapshot()
    arm = current.get("robot")
    if plan.get("kind") in {"panda7", "pose", "pick", "grip", "tea"}:
        if (current.get("obstacle") != plan["obstacle"] or not current["contacts"]["calibrated"]
                or current["contacts"]["forbidden_count"] or current["contacts"] != plan["start_contacts"]):
            raise Fault("PLAN_INVALID", "立柱或接触状态已改变，请重新测量")
    if plan.get("kind") in {"pick", "grip"} and current.get("payload") != plan.get("start_payload"):
        raise Fault("PLAN_INVALID", "物块在预览后发生变化，请重新观测")
    if plan.get("kind") == "tea" and (current.get("scene") != ("pour" if plan["tea_setup"]["water"] else "tea")
            or current.get("liquid") != plan.get("start_liquid") or current.get("payload") != plan["start_payload"]
            or current.get("cup") != plan["cup"] or current.get("tea_setup") != plan["tea_setup"]
            or (current.get("tracking") or {}).get("fault")):
        raise Fault("PLAN_INVALID", "茶具、接触标定或中断状态已改变，不能执行旧预览")
    if "continuation" in plan:
        proof = plan["continuation"]
        tracking = current.get("tracking") or {}
        if (tracking.get("fault") != "LOAD_INTERRUPTED" or tracking.get("execution_id") != proof["based_on"]
                or proof["instance_id"] != controller.link.iid or current.get("pick_setup") != plan["pick_setup"]
                or abs(controller.adapter.drive_width()-(.05-plan["request"]["compression"])) > 1e-6
                or any(abs(x) > 1e-6 for x in controller.adapter.velocity_targets())):
            raise Fault("PLAN_INVALID", "停机来源、夹持驱动或速度前馈已变化，禁止从旧停点接续")
    if (not current["scene_valid"] or current["timeline"] != "paused" or not arm
            or current["physics_step"] != plan["start_step"] or current["epoch"] != plan["epoch"]
            or current["revision"] != plan["revision"] or arm != plan["start"]):
        raise Fault("PLAN_INVALID", "物体、关节或时间已改变，请重新读取数据和规划")


def preview(controller, order):
    plan = order["trajectory"]
    _check_start(controller, plan)
    controller.adapter.overlay.preview(plan)
    return {"id": plan["plan_id"], "identity": _identity(order["guard"]), "trajectory": plan,
            "expires": time.monotonic() + 180}


async def execute(controller, order, prior):
    """每次只推进到下一个物理步，记录传感数据；跳步、越限或姿态偏差立即停下。"""
    if (not prior or prior["id"] != order["args"]["plan_id"]
            or prior["identity"] != _identity(order["guard"]) or time.monotonic() >= prior["expires"]):
        raise Fault("PLAN_INVALID", "预览已失效，未发送目标")
    plan = prior["trajectory"]
    _check_start(controller, plan)
    if plan.get("kind") == "tea":
        from .tea_motion import TeaMotion
        return await TeaMotion(controller, order, plan).run()
    if plan.get("kind") in {"pose", "pick", "grip"}:
        from .servo import Servo
        return await Servo(controller, order, plan).run()
    if plan.get("kind") == "panda7":
        from .motion7 import Motion
        return await Motion(controller, order, plan).run()
    a = controller.adapter
    n = plan["motion_steps"]
    total = n + plan["hold_steps"]
    previous = plan["start_step"]
    target = list(plan["start"]["command_rad"])
    samples = []
    deadline = time.monotonic() + 60
    try:
        a.play()
        for k in range(1, total + 1):
            controller._check_running(order)
            target[0] = plan["positions_rad"][min(k, n)]
            a.send_arm(target)
            while True:
                await a.frames()
                controller._check_running(order)
                if a.status() != "playing":
                    raise Fault("USER_PAUSED", "时间线已由操作员暂停")
                if time.monotonic() >= deadline:
                    raise Fault("PHYSICS_TIMEOUT", "关节跟踪达到墙钟时限")
                if a.step_number() > previous:
                    break
            state = a.sample(controller.epoch)
            step = state["physics_step"]
            if step != previous + 1:
                raise Fault("MISSED_STEP", "控制周期内发生跳步，已经暂停", prior=previous, actual=step)
            previous = step
            arm = state["robot"]
            samples.append({"epoch": controller.epoch, "step": step, "t_s": state["sim_time_s"],
                            **{key: arm[key] for key in ("q_rad", "dq_rad_s", "command_rad", "hand_position_m")}})
            a.overlay.trace(arm["hand_position_m"])
            ref = plan["reference_rad"][min(k, n)]
            peak = max((controller.tracking or {}).get("peak_rad", 0), abs(arm["q_rad"][0] - ref))
            controller.tracking = {"peak_rad": peak, "reference_rad": ref,
                                   "compensated": bool(plan.get("compensation"))}
            controller.progress = {"steps": k, "limit": total}
            for i, (angle, velocity, desired) in enumerate(zip(arm["q_rad"], arm["dq_rad_s"], target)):
                lo, hi = arm["limits_rad"][i]
                if (not lo <= angle <= hi or abs(velocity) > arm["speed_limits_rad_s"][i]
                        or abs(arm["command_rad"][i] - desired) > 1e-5 or abs(angle - desired) > 0.20):
                    raise Fault("TRACKING_LIMIT", "实测关节位置、速度、指令或跟踪偏差超限",
                                step=step, joint=arm["joints"][i], reference=desired)
    except Fault as exc:
        exc.details.update(samples=samples, plan_id=plan["plan_id"])
        raise
    finally:
        if a.owned():
            a.pause()
    await a.frames(3)
    controller._check_running(order)
    state = controller._snapshot()
    if state["timeline"] != "paused" or state["physics_step"] != previous:
        raise Fault("PAUSE_DRIFT", "完成后物理步漂移", step=previous)
    return {**state, "trajectory": plan, "samples": samples, "start_step": plan["start_step"]}
