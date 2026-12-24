"""将独立验收通过的带载停车记录和当前实测状态绑定，派生待确认的剩余任务。"""

from simctl.protocol import Fault


def remaining(view, error, args):
    """保持原始落点、抬升量、夹紧量和闭合时偏移。只改变水平时间预算及路线。"""
    proof = error.get("stop_verification", {})
    if (error.get("code") != "LOAD_INTERRUPTED" or proof.get("scope") != "loaded_hold_only"
            or proof.get("verdict") != "passed" or proof["handoff"]["based_on"] != args["id"]):
        raise Fault("BAD_RECOVERY", "需要同一客户端原带载中断的通过记录")
    fields = ("epoch", "revision", "physics_step", "sim_time_s", "robot", "obstacle", "contacts",
              "pick_setup", "payload", "timeline")
    tracking = view.get("tracking") or {}
    if (not view.get("scene_valid") or view.get("manual") or view.get("timeline") != "paused"
            or tracking.get("fault") != "LOAD_INTERRUPTED" or tracking.get("execution_id") != args["id"]
            or any(view.get(key) != error["stopped"][key] for key in fields)):
        raise Fault("START_CHANGED", "夹持、时间、授权现场或障碍已变化，不能从旧停点接续")
    original = error["trajectory"]["request"]
    request = {k: original[k] for k in ("to", "lift", "compression")}
    request.update(seconds=args["seconds"], route="auto")
    return request, proof["handoff"]
