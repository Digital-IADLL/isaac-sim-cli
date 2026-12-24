"""协议 v1。客户端和服务端独立校验，远端从不接受脚本、可执行程序名或输出路径。"""

import hashlib
import json
import math
import re
import uuid

from .compat import RC22


PROTOCOL = 1
MAX_REQUEST = 128 * 1024
# 完整抓放会在同一回执中保存上千个物理步的关节、连杆与负载读数。请求上限不变。
MAX_RESULT = 8 * 1024 * 1024
MAX_IMAGE = 16 * 1024 * 1024
ID = re.compile(r"[a-zA-Z0-9][a-zA-Z0-9_-]{0,63}\Z")
BUILD = RC22.build  # 保留原协议中的基准构建常量，具体适配依据兼容表。
# 用户能看见的歧义动作必须绑定实际实例与场景代次。
MOTION = {"sim.step", "sim.play", "sim.run", "sim.pause", "sim.reset"}
TASKS = {"robot.pour", "robot.tea", "robot.pose", "robot.pick", "robot.grip", "robot.regrasp", "robot.reroute"}
PLANNERS = TASKS | {"robot.plan", "robot.plan7", "robot.refine", "robot.replan"}
ARM_WRITES = PLANNERS | {"robot.confirm", "obstacle.place", "obstacle.slide", "obstacle.park"}
STUDIES = {"experiment.open", "experiment.next", "experiment.bind", "experiment.end", "experiment.cancel"}
WRITES = STUDIES | MOTION | ARM_WRITES | {"session.close", "control.release", "demo.move", "demo.preview", "demo.confirm"}
BRIDGE = MOTION | ARM_WRITES | {"session.close", "screenshot", "screenshot.window", "demo.move", "demo.preview", "demo.confirm"}
STARTS = {"session.start": "drop", "session.franka": "franka", "session.pick": "pick", "session.tea": "tea", "session.pour": "pour"}
MODELS = {"solve.qp", "model.check", "model.solve"}
TRACKED = STUDIES | BRIDGE | set(STARTS) | {"control.claim", "control.release"} | MODELS
OPERATIONS = {
    "experiment.open": ("settings",), "experiment.next": (), "experiment.bind": ("model_id",),
    "experiment.end": (), "experiment.cancel": ("reason",),
    "robot.pour": ("route", "seconds", "offset_mm", "tilt_deg"),
    "session.pour": (), "session.tea": (), "robot.tea": ("route", "seconds"),
    "session.pick": (), "robot.pose": ("position", "orientation", "seconds", "correction"),
    "robot.pick": ("to", "lift", "seconds", "compression"), "robot.grip": ("width",),
    "events": ("after", "limit"), "service.start": (), "doctor": (), "status": (), "scene.list": (), "object.get": ("path",),
    "robot.reroute": ("id", "seconds"), "robot.regrasp": ("id",), "robot.refine": ("id",), "robot.plan": ("delta", "seconds"), "robot.confirm": ("plan_id",),
    "robot.plan7": ("mode", "angles", "seconds", "route"), "robot.replan": ("id", "seconds"),
    "obstacle.place": ("x", "y"), "obstacle.park": (), "obstacle.slide": ("plan_id", "x", "y", "steps"),
    "session.franka": (), "robot.state": (), "session.start": (), "session.close": (), "control.claim": (), "control.release": (),
    "sim.step": ("steps",), "sim.play": ("steps",), "sim.run": ("steps",),
    "sim.pause": (), "sim.reset": (), "screenshot": (), "screenshot.window": (), "request.get": ("id",),
    "artifact.get": ("id",), "stream": ("seconds", "fps"),
    "model.list": (), "model.check": ("spec", "solver"), "model.solve": ("spec", "solver"),
    "solve.qp": ("model",), "service.stop": (), "demo.preview": (),
    "demo.move": ("x",), "demo.confirm": ("plan_id",),
}


class Fault(Exception):
    """可供调用方判断是否应该重试的、可序列化的业务错误。"""

    def __init__(self, code, message, **details):
        super().__init__(message)
        self.code = code
        self.details = details

    def result(self, request_id=None):
        return {
            "protocol": PROTOCOL, "request_id": request_id, "ok": False,
            "error": {"code": self.code, "message": str(self), **self.details},
        }


def new_id():
    return uuid.uuid4().hex


def success(request_id, **data):
    return {"protocol": PROTOCOL, "request_id": request_id, "ok": True, "result": data}


def encode(data):
    try:
        return json.dumps(data, ensure_ascii=False, sort_keys=True, allow_nan=False,
                          separators=(",", ":")).encode("utf-8")
    except (TypeError, ValueError, RecursionError) as exc:
        raise Fault("INVALID_JSON", "载荷包含非有限数、非法类型或过多嵌套") from exc


def _unique(items):
    result = {}
    for k, v in items:
        if k in result:
            raise ValueError("重复字段")
        result[k] = v
    return result


def decode(raw, limit=MAX_RESULT):
    if len(raw) > limit:
        raise Fault("TOO_LARGE", "载荷超出允许的大小")
    try:
        data = json.loads(raw.decode("utf-8"), object_pairs_hook=_unique)
        # 例如 1e999 和 NaN 可能被解码器接受，重编码时拒绝。
        encode(data)
        if not isinstance(data, dict):
            raise ValueError("需要 JSON 对象")
        return data
    except (ValueError, RecursionError) as exc:
        raise Fault("INVALID_JSON", "预期唯一字段、有限数值的 UTF-8 JSON 对象") from exc


def valid_id(value):
    # 请求编号也用作临时产物名，排除 Windows 保留设备名。
    return (isinstance(value, str) and ID.fullmatch(value) is not None
            and not re.fullmatch(r"(?:con|prn|aux|nul|com[1-9]|lpt[1-9])", value, re.IGNORECASE))


def numeric(value, lo, hi):
    return type(value) in (int, float) and lo <= value <= hi and math.isfinite(value)


def validate(req):
    """在触及运行状态前拒绝未知协议、无界步数和任意文件路径。"""
    if not isinstance(req, dict) or type(req.get("protocol")) is not int or req["protocol"] != PROTOCOL:
        raise Fault("BAD_PROTOCOL", "协议版本不兼容", supported=PROTOCOL)
    if len(encode(req)) > MAX_REQUEST:
        raise Fault("TOO_LARGE", "请求过大")
    if set(req) != {"protocol", "request_id", "client_id", "op", "args", "guard"}:
        raise Fault("BAD_REQUEST", "请求字段不完整或含未知字段")
    if not all(valid_id(req[k]) for k in ("request_id", "client_id")):
        raise Fault("BAD_ID", "编号须为 1 至 64 位字母、数字、下划线或连字符，首位为字母或数字")
    op, args, guard = req["op"], req["args"], req["guard"]
    if not isinstance(op, str) or op not in OPERATIONS:
        raise Fault("UNKNOWN_OP", "不支持此操作")
    fields = set(OPERATIONS[op])
    # 旧请求不增加默认字段，避免重复请求摘要随客户端版本变化。动态试验必须在预览时声明。
    if op in STARTS and isinstance(args, dict) and "display" in args:
        fields.add("display")
        if args["display"] not in ("desktop", "headless", "state"):
            raise Fault("BAD_ARGUMENT", "不支持的显示方式")
    if op == "experiment.cancel" and isinstance(args, dict) and args.get("reason") == "rejected":
        fields.add("plan_id")
    if op == "robot.pick" and isinstance(args, dict):
        fields.update({"route", "dynamic"}.intersection(args))
    if not isinstance(args, dict) or set(args) != fields:
        raise Fault("BAD_ARGUMENT", "操作参数与协议不符", op=op)
    if not isinstance(guard, dict) or set(guard) - {"instance_id", "study_id", "epoch", "revision", "lease", "physics_step"}:
        raise Fault("BAD_GUARD", "场景或授权条件格式有误")
    if guard and op not in STUDIES | BRIDGE | {"model.solve", "scene.list", "object.get", "robot.state", "stream", "control.claim", "control.release"}:
        raise Fault("BAD_GUARD", "该操作不接受当前场景条件")
    for name, value in guard.items():
        if name in ("instance_id", "study_id"):
            if not valid_id(value):
                raise Fault("BAD_GUARD", "实例编号格式错误")
        elif type(value) is not int or value < 0:
            raise Fault("BAD_GUARD", "期望版本必须为非负整数")
    if op in STUDIES or (op == "model.solve" and guard):
        stopping = op == "experiment.cancel" and args.get("reason") != "rejected"
        needed = {"instance_id", "lease"} if stopping else {"instance_id", "epoch", "revision", "lease", "physics_step"}
        if not needed <= set(guard) or (op == "experiment.open") == ("study_id" in guard):
            raise Fault("BAD_GUARD", "需要绑定同一实验、实例、控制代次和实测起点")
        if op == "experiment.cancel" and args["reason"] not in ("cancelled", "rejected", "client_error"):
            raise Fault("BAD_ARGUMENT", "只能明确取消、驳回或记录本机故障")
        if op == "experiment.open" and not isinstance(args["settings"], dict):
            raise Fault("BAD_ARGUMENT", "缺少实验参数")
    for k in ("id", "plan_id", "model_id"):
        if k in args and not valid_id(args[k]):
            raise Fault("BAD_ID", "引用的编号格式无效")
    if "steps" in args and (type(args["steps"]) is not int or not 1 <= args["steps"] <= 600):
        raise Fault("BAD_ARGUMENT", "单次仿真请求须为 1 至 600 个物理步")
    if op == "sim.run" and args["steps"] > 300:
        raise Fault("BAD_ARGUMENT", "落体试验最多 300 个物理步")
    if "path" in args and (not isinstance(args["path"], str) or
                           not re.fullmatch(r"/World(?:/[a-zA-Z0-9_]+){0,16}", args["path"])):
        raise Fault("BAD_ARGUMENT", "请指定 /World 下的完整对象路径")
    if op == "events" and (type(args["after"]) is not int or not 0 <= args["after"] < 2**63
                            or type(args["limit"]) is not int or not 1 <= args["limit"] <= 200):
        raise Fault("BAD_ARGUMENT", "事件起点应为非负编号，每次读取 1–200 条")
    if op == "stream" and (not numeric(args["seconds"], 0.5, 300)
                            or type(args["fps"]) is not int or not 1 <= args["fps"] <= 15):
        raise Fault("BAD_ARGUMENT", "视频时长 0.5–300 秒，取帧速率 1–15 帧/秒")
    if op in {"model.check", "model.solve"} and (not isinstance(args["spec"], dict)
            or args["solver"] not in ("auto", "osqp", "highs")):
        raise Fault("BAD_MODEL", "需要结构化模型和兼容的求解器名称")
    if op == "solve.qp" and not isinstance(args["model"], dict):
        raise Fault("BAD_ARGUMENT", "需要结构化的二次规划模型")
    if op == "robot.plan" and (not numeric(args["delta"], -0.6, 0.6) or abs(args["delta"]) < 0.01
                               or type(args["seconds"]) is not int or not 1 <= args["seconds"] <= 4):
        raise Fault("BAD_ARGUMENT", "J1 增量绝对值须在 0.01–0.6 弧度，时长为 1–4 整秒")
    if op in {"robot.plan7", "robot.replan"}:
        if type(args["seconds"]) is not int or not 1 <= args["seconds"] <= 8:
            raise Fault("BAD_ARGUMENT", "七轴总运动时长须为 1–8 整秒")
    if op == "robot.pose":
        p, q = args["position"], args["orientation"]
        # 协议以手掌中心为工具坐标原点。姿态不靠猜测归一化，容许小数点截断。
        if (not isinstance(p, list) or len(p) != 3 or not all(numeric(x, -1., 1.) for x in p)
                or not isinstance(q, list) or len(q) != 4 or not all(numeric(x, -1., 1.) for x in q)
                or abs(math.hypot(*q)-1) > .001 or not numeric(args["seconds"], 1, 5)
                or args["correction"] not in ("on", "off")):
            raise Fault("BAD_ARGUMENT", "请提供世界系三维位置、wxyz 单位四元数和 1–5 秒的参考时长")
    if op == "robot.pour":
        # 限制壶嘴目标偏移与倾角，不允许通过改变杯口尺寸、质量或评分门槛取得通过。
        if (type(args["offset_mm"]) is not int or not -42 <= args["offset_mm"] <= 22
                or type(args["tilt_deg"]) is not int or not 60 <= args["tilt_deg"] <= 78):
            raise Fault("BAD_ARGUMENT", "壶嘴相对杯心的 X 偏移为 -42 至 22 整毫米，倾角为 60–78 整度")
    if op in {"robot.tea", "robot.pour"}:
        # 直线仅用于验证穿柱拒绝，不得传入任意途经点。
        if (args["route"] not in ("legacy", "optimized", "direct")
                or type(args["seconds"]) is not int or not 4 <= args["seconds"] <= 10):
            raise Fault("BAD_ARGUMENT", "茶壶路线只接受 legacy、optimized、direct，单程水平参考时间为 4–10 整秒")
    if op == "robot.pick":
        xy = args["to"]
        route = args.get("route", "direct")
        if "dynamic" in args and (args["dynamic"] is not True or route != "direct"):
            raise Fault("BAD_ARGUMENT", "移动立柱试验只接受 dynamic=true 与直达起步")
        if route not in ("direct", "auto"):
            raise Fault("BAD_ARGUMENT", "抓放仅支持 direct 或 auto")
        if (not isinstance(xy, list) or len(xy) != 2
                or not numeric(xy[0], .32, .57) or not numeric(xy[1], -.26, .26)
                or not numeric(args["lift"], .10, .22) or not numeric(args["seconds"], 1, 8 if route == "auto" else 5)
                or not numeric(args["compression"], .001, .012)):
            raise Fault("BAD_ARGUMENT", "放置中心限 x 0.32–0.57、y ±0.26，抬升 0.10–0.22 米，平移 1–5 秒（auto 可至 8 秒），夹紧量 0.001–0.012 米")
    if op == "robot.reroute" and not numeric(args["seconds"], 1., 8.):
        raise Fault("BAD_ARGUMENT", "带载接续的水平参考限 1–8 秒，终点与夹紧量取自原任务")
    if op == "robot.grip" and not numeric(args["width"], 0., .078):
        raise Fault("BAD_ARGUMENT", "夹爪总开度须在 0–0.078 米内")
    if op == "robot.plan7":
        angles = args["angles"]
        if (args["mode"] not in ("delta", "goal") or args["route"] not in ("auto", "direct")
                or not isinstance(angles, list) or len(angles) != 7
                or not all(numeric(v, -4., 4.) for v in angles)
                or (args["mode"] == "delta" and not .01 <= max(map(abs, angles)) <= 1.6)):
            raise Fault("BAD_ARGUMENT", "按 J1–J7 提供七个有限弧度值，最大增量 0.01–1.6")
    if op in {"obstacle.place", "obstacle.slide"}:
        if not numeric(args["x"], .18, .66) or not numeric(args["y"], -.57, .57):
            raise Fault("BAD_ARGUMENT", "立柱中心仅限工作台 x 0.18–0.66、y −0.57–0.57 米")
        if op == "obstacle.slide" and args["steps"] > 120:
            raise Fault("BAD_ARGUMENT", "移动立柱最多使用 120 步")
    if op == "demo.move" and not numeric(args["x"], -0.8, 0.8):
        raise Fault("BAD_ARGUMENT", "测试平台横向坐标范围为 -0.8 到 0.8 米")
    return req


def request(op, args, client_id, request_id=None, guard=None):
    return validate({"protocol": PROTOCOL, "op": op, "args": args, "client_id": client_id,
                     "request_id": request_id if request_id is not None else new_id(),
                     "guard": {} if guard is None else guard})


def intent(req):
    """按原始意图去重。服务端下发时补充的代次不改变摘要，复位后重试不再执行。"""
    return hashlib.sha256(encode(req)).hexdigest()
