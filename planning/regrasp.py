"""仅对同一起点、抬升阶段的双侧滑移作一次夹紧量修订。所有解均须另行确认和物理复验。"""

import math

from simctl.protocol import Fault


def revise(view, error, request_id):
    """输入经过独立复核的失败回执和已复位现场，估计新的目标开度，保持原目的地与时长。

    取夹紧末十步中单侧较小的平均冲量率作为受力代理。用当前标定、局部线性假设和
    2 倍载荷余量估算所需夹紧量，向上取整到毫米。代理值不能证明静摩擦或防滑。
    """
    past = error["trajectory"]
    report = error["stop_verification"]
    if (error["code"] != "SLIP_STOP" or report.get("verdict") != "passed"
            or report.get("scope") != "slip_diagnosis_only" or "retune" in past or past["kind"] != "pick"):
        raise Fault("BAD_RECOVERY", "只允许从已独立复核的首次抬升滑移修订一次")
    if (view["epoch"] != past["epoch"]+1 or view["revision"] != past["revision"]
            or view["physics_step"] != 120 or past["start_step"] != 120
            or view["robot"] != past["start"] or view["payload"] != past["start_payload"]
            or view["contacts"] != past["start_contacts"] or view["obstacle"] != past["obstacle"]
            or view["pick_setup"] != past["pick_setup"]):
        raise Fault("START_CHANGED", "请在同一实例明确复位一次并核对原起点，禁止从夹持中途重试")
    mu = view["pick_setup"]["mu_dynamic"]
    mass = view["payload"]["mass_kg"]
    previous = past["request"]["compression"]
    forces = report.get("mean_effort_n")
    # min(正常数, NaN) 可能返回第一个数，必须先分别检查两个接触通道。
    if (not isinstance(forces, list) or len(forces) != 2
            or any(type(x) not in (int, float) or not math.isfinite(x) or x <= 0. for x in forces)):
        raise Fault("MODEL_LIMIT", "需要两侧有限且为正的接触冲量率")
    effort = min(forces)
    required = 2.*mass*(9.81+.75)/(2.*mu)
    if not 0. < effort < required:
        raise Fault("MODEL_LIMIT", "闭合冲量无法支持夹持力不足的假设，需检查其他原因")
    if effort*.008 < previous*required:
        raise Fault("MODEL_LIMIT", "估计超出一次调参的 8 毫米预算")
    proposed = math.ceil(1000*previous*required/effort)/1000
    if not previous < proposed <= .008:
        raise Fault("MODEL_LIMIT", "估计超出一次调参的 8 毫米预算", proposed_m=proposed)
    record = {"based_on": request_id, "prior_epoch": past["epoch"], "prior_request": past["request"],
              "mean_effort_n": report["mean_effort_n"], "min_effort_target_n": required,
              "prior_slip_m": report["slip_m"], "scope": "one_regrasp_preview"}
    return {**past["request"], "compression": proposed}, record
