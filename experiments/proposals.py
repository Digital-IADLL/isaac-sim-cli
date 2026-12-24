"""受限任务建模。所有候选都需要独立轨迹预验和真实物理验收，代理目标不进入任务得分。"""

from copy import deepcopy
import math

from simctl.protocol import Fault, numeric, request


def _pour(view, cfg, rows):
    """把瞄准偏移和倾角写成两个归一化平方损失。反馈只改变模型，不修改杯口或物理门槛。"""
    water = view["liquid"]
    if not water["ready"] or water["cup"] or water["outside_at_rest"] or water["count"] != 3443:
        raise Fault("LIQUID_NOT_READY", "需要完整装水的初态")
    x = -.025
    angle = 60 if cfg["probe"] else 78
    route = cfg["route"]
    if cfg["mode"] == "experiment" and not rows:
        route = "legacy" if route == "optimized" else "optimized"
    change, source = "paired_route" if rows else "initial", None
    detail = "保留原壶嘴偏移，先检验液柱前冲和持壶稳定性"
    if rows and (cfg["mode"] != "experiment" or len(rows) >= 2 or not rows[-1]["feasible"]):
        last = rows[-1]
        source = last["attempt"]
        p, measured = last["parameters"], last["metrics"]
        x = p["offset_mm"]/1000
        # R 是两个稳定窗口中较低的入杯比例。局部假设每增加 1 度可多出约 2.5 个百分点。
        # 仅在残留占主导时增加倾角。外溢占主导时改为小步向杯心平移，不把猜测当成测量。
        r = min(measured["retained_fraction"], measured["tilted_fraction"])
        angle = p["tilt_deg"]
        if measured["remaining_fraction"] >= measured["spilled_fraction"] and angle < 78:
            delta = max(2., min(18., (cfg["goal"]+.10-r)/.025))
            angle = min(78, angle+round(delta))
            change = "retain_feedback"
            detail = f"实测较低窗口 {r:.4f}，壶内残留 {measured['remaining_fraction']:.4f}，修订倾角目标到 {angle} 度"
        else:
            x = round(.8*x, 3)
            reason = "倾角已达本布局的 78 度指令上限" if angle == 78 else "实测外溢多于残留"
            change, detail = "aim_feedback", f"{reason}，下一轮只把瞄准点向杯心移动两成"
    spec = {"schema": "simctl.model/1", "name": "壶嘴位置与倾角", "revision": len(rows)+1,
            "assumptions": ["固定水量、相同杯口及抓取姿态", "偏移是世界 X 轴相对实测杯心的米数",
                            "残留占主导时，局部增加一度预计多倒出 0.025，需用实测反驳或更新"],
            "variables": {"offset": dict(unit="m", frame="world", lower=-.042, upper=.022,
                                        source=f"世界系杯心 x={view['cup']['position_m'][0]} m"),
                          "tilt": dict(unit="rad", frame="world", lower=math.radians(60), upper=math.radians(78),
                                       source="受控茶具绕世界 Y 轴倾倒角")},
            "constraints": [],
            "losses": [dict(name="aim", kind="target", unit="m", frame="world", target=x,
                            terms={"offset": 1.}, weight=1., scale=view["cup"]["radius_m"]),
                       dict(name="pitch", kind="target", unit="rad", frame="world", target=math.radians(angle),
                            terms={"tilt": 1.}, weight=1., scale=math.radians(10))]}
    return dict(change=change, detail=detail, source=source, route=route, spec=spec)


def _transfer(view, cfg, rows):
    """最小闭合量 LP。滑移后用双侧冲量率反推约束，另由远端重抓规划器校验毫米取整。"""
    current = .001 if cfg["probe"] and not rows else .004
    change, source = "initial", None
    detail = "检验夹紧后能否稳定承重"
    if rows and rows[-1]["outcome"] == "SLIP_STOP":
        previous = rows[-1]
        effort = min(previous["metrics"]["mean_effort_n"])
        if not numeric(effort, 1e-8, 1000.):
            raise Fault("MODEL_LIMIT", "滑移缺少可信的双侧冲量率")
        mu = view["pick_setup"]["mu_dynamic"]
        required = view["payload"]["mass_kg"]*(9.81+.75)/mu
        current = previous["parameters"]["compression"]*required/effort
        source, change = previous["attempt"], "slip_feedback"
        detail = f"弱侧 {effort:.5f} N，双倍载荷余量要求 {required:.5f} N，最小闭合量 {1000*current:.3f} mm"
    elif rows:
        # 5 毫米预载试验出现双指联动超限。对照只用已通过抓放验收的 3、4 毫米。
        current = .003 if rows[-1]["parameters"]["compression"] >= .004 else .004
        change, detail = "preload_comparison", "只改变预载下界，复测相同落点误差"
    spec = {"schema": "simctl.model/1", "name": "方块夹持下界", "revision": len(rows)+1,
            "assumptions": ["两指分担负载，闭合末十步冲量率作为夹紧力代理",
                            "在窄范围内，代理力随压缩量近似线性增长，向上取整至毫米"],
            "variables": {"compression": dict(unit="m", frame="panda_hand", lower=.001, upper=.008,
                                             source=f"负载 {view['payload']['mass_kg']} kg，工作台摩擦标定")},
            "constraints": [dict(name="support", terms={"compression": 1.}, unit="m", frame="panda_hand",
                                 lower=current, upper=None)],
            "losses": [dict(name="preload", kind="min", terms={"compression": 1.}, unit="m", frame="panda_hand",
                            scale=.001, weight=1.)]}
    return dict(change=change, detail=detail, source=source, spec=spec)


def propose(policy, view, rows, role, source=None):
    """读取当前轮不可变起点和上轮诊断。复验冻结原候选的模型和参数，重新求解和预验。"""
    cfg = policy["settings"]
    if role == "repeat":
        origin = rows[source-1]
        return dict(change="repeat", source=source, detail=f"重建初态后复验第 {source} 轮",
                    route=origin["parameters"].get("route"), spec=deepcopy(origin["proposal"]["spec"]))
    builder = {"pour": _pour, "transfer": _transfer, "relay": _transfer}[cfg["task"]]
    choice = builder(view, cfg, rows)
    if not rows and cfg["model"] is not None:
        choice.update(spec=cfg["model"], change="custom", detail="使用智能体提供的首轮表达式，保持服务端验收规则")
    return choice


def validate_binding(task, spec):
    """求解之前限定变量含义。通用小模型可以单独求解，进入具体动作时必须匹配任务接口。"""
    variables = spec["variables"]
    units = ({"offset": ("m", "world"), "tilt": ("rad", "world")} if task == "pour"
             else {"compression": ("m", "panda_hand")})
    if set(variables) != set(units) and not (task == "pour" and set(variables) == {"offset"}):
        raise Fault("BAD_BINDING", "任务需要 compression 或 offset 和可选的 tilt")
    for key, source in variables.items():
        if (source["unit"], source["frame"]) != units[key]:
            raise Fault("BAD_BINDING", "任务变量的单位或参考系不符", field=key)


def _check_rounded(spec, actual):
    """执行器按毫米和整数度接收指令。即使连续解可行，量化后也必须逐一复查所有原始硬约束。"""
    def check(name, row, value):
        lo, hi = row["lower"], row["upper"]
        if ((lo is not None and value < lo-1e-10) or (hi is not None and value > hi+1e-10)):
            raise Fault("ROUNDING_VIOLATION", "执行精度下无法满足原模型边界", field=name,
                        rounded=value, lower=lo, upper=hi)
    for key, item in spec["variables"].items():
        check(key, item, actual[key])
    for expr in spec["constraints"]:
        check(expr["name"], expr, math.fsum(k*actual[x] for x, k in expr["terms"].items()))


def parameters(policy, choice, solved):
    """将经独立验证的解映射为任务参数，限定单位、参考系、变量集合和取整后的物理范围。"""
    proof = solved.get("verification", {})
    if (proof.get("verdict") != "passed" or proof.get("kind") != "solution"
            or solved.get("model_check", {}).get("verdict") != "passed" or solved.get("spec") != choice["spec"]):
        raise Fault("UNVERIFIED_MODEL", "表达式、数值或候选来源未通过复核", verification=proof)
    values = proof["values"]
    task = policy["settings"]["task"]

    validate_binding(task, choice["spec"])
    if set(values) != set(choice["spec"]["variables"]):
        raise Fault("BAD_BINDING", "数值结果字段与原模型不符")

    def value(key, lo, hi):
        if not numeric(values.get(key), lo-1e-8, hi+1e-8):
            raise Fault("BAD_BINDING", "变量单位、坐标系或执行范围不符", field=key)
        return values[key]

    if task == "pour":
        mm = round(value("offset", -.042, .022)*1000)
        tilt = value("tilt", math.radians(60), math.radians(78)) if "tilt" in values else math.radians(78)
        args = dict(offset_mm=mm, tilt_deg=round(math.degrees(tilt)), route=choice["route"], seconds=9)
        _check_rounded(choice["spec"], {"offset": mm/1000, "tilt": math.radians(args["tilt_deg"])})
    else:
        width = math.ceil(value("compression", .001, .008)*1000-1e-7)/1000
        _check_rounded(choice["spec"], {"compression": width})
        args = dict(compression=width, seconds=2.5, lift=.14, to=[.44, .20 if task == "relay" else .14])
    request("robot.pour" if task == "pour" else "robot.pick", args, "model")
    return args


def binding(policy, choice, solved):
    """数值无解、独立复核失败或量化不可行时返回可复查诊断。本轮没有物理动作。"""
    proof = solved.get("verification", {})
    if proof.get("verdict") == "passed" and proof.get("kind") == "infeasible":
        return {"failure": "MODEL_INFEASIBLE", "diagnosis": {"verification": proof}}
    try:
        return {"parameters": parameters(policy, choice, solved)}
    except Fault as exc:
        if exc.code not in {"BAD_BINDING", "ROUNDING_VIOLATION", "UNVERIFIED_MODEL"}:
            raise
        return {"failure": exc.code, "diagnosis": {"message": str(exc), **exc.details}}


def forecast(choice, params, history):
    """在实际执行前登记本轮需要检验的定量假设，限制在这次夹持或当前倾角附近。"""
    change = choice["change"]
    if change not in {"slip_feedback", "retain_feedback", "paired_route"} or not history:
        return None
    prior = history[-1]
    measurements = prior["metrics"]
    if change == "slip_feedback":
        # 力代理随压缩量线性放大，用取整后真正会交给手指的数值作预测。
        value = min(measurements["mean_effort_n"])*params["compression"]/prior["parameters"]["compression"]
        return dict(metric="weak_effort_n", unit="N", source=prior["attempt"], expected=value,
                    tolerance=.2*value, window="close_last_10")
    if change == "paired_route" and any(params[k] != prior["parameters"][k] for k in ("tilt_deg", "offset_mm")):
        return None
    delta = params["tilt_deg"]-prior["parameters"]["tilt_deg"]
    observed = min(measurements["tilted_fraction"], measurements["retained_fraction"])
    return dict(metric="minimum_window_fraction", unit="1", source=prior["attempt"],
                expected=min(1., observed+.025*delta), tolerance=.1, window="pour_and_settle_min")


def actions(task, row, history):
    """多段任务只使用公开机器人接口。接续必须引用本轮受阻的真实请求，禁止从新场景拼接。"""
    if task == "pour":
        return "robot.pour", row["parameters"]
    if row["proposal"]["change"] == "slip_feedback":
        return "robot.regrasp", {"id": history[row["source"]-1]["receipts"][-1]}
    if task == "relay":
        if len(row["receipts"]) == 1:
            return "robot.pick", {**row["parameters"], "to": [.42, -.26], "seconds": 5, "dynamic": True}
        if len(row["receipts"]) == 2:
            return "robot.reroute", {"id": row["receipts"][-1], "seconds": 6}
    return "robot.pick", row["parameters"]


def challenge(number):
    # 原动态基线柱心为 (0.51, -0.066)。中转任务另用更靠近路线的布局，复验再扰动 2 毫米。
    return {"x": .502 if number == "repeat" else .5, "y": -.062, "steps": 52}
