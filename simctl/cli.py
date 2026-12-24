"""命令解析与展示。--json 模式只向 stdout 写一条可解析回执，进度与错误分开。"""

import argparse
import json
import math
import os
from pathlib import Path
import sys

from . import __version__
from .cases import three_point, typed_example
from .client import Client
from .media import capture
from .protocol import Fault, MAX_REQUEST, decode, encode, new_id, request


class Parser(argparse.ArgumentParser):
    def error(self, message):
        raise Fault("USAGE", message)


def _parser():
    p = Parser(prog="simctl", description="在本机观察和控制一台远端 Isaac Sim，保留用户原窗口。",
               allow_abbrev=False, epilog="例  simctl --json status    |    simctl sim run --out landed.png")
    p.add_argument("--version", action="version", version=__version__)
    p.add_argument("--json", action="store_true", help="单行 UTF-8 JSON，适合智能体")
    p.add_argument("--target", default=os.environ.get("SIMCTL_TARGET", "isaac-lan"), help="SSH 主机别名")
    p.add_argument("--client-id", help="控制方标识，默认按本机用户保存")
    p.add_argument("--request-id", help="同一次动作重试必须复用同一编号")
    p.add_argument("--wait", type=float, default=0, metavar="秒", help="额外等待实例或在途请求，最多 600 秒")
    p.add_argument("--if-instance", help="仅对这个实例生效")
    p.add_argument("--if-step", type=int, help="只接受该起始物理步，连续播放中的紧急暂停不建议指定")
    for name in ("epoch", "revision", "lease"):
        p.add_argument("--if-" + name, type=int, help="检查 " + name + "，过期则拒绝")
    top = p.add_subparsers(dest="group", required=True, metavar="命令")

    def cmd(group, name, op, description):
        item = group.add_parser(name, help=description, description=description, allow_abbrev=False)
        item.set_defaults(op=op)
        return item

    def group(name, detail):
        return top.add_parser(name, help=detail, description=detail,
                              allow_abbrev=False).add_subparsers(required=True, metavar="操作")

    cmd(top, "doctor", "doctor", "检查服务、版本、求解器和扩展状态")
    cmd(top, "status", "status", "查询当前实例与最新物理状态")
    events = cmd(top, "events", "events", "查询持久化的操作事件和阶段变化")
    events.add_argument("--after", type=int, default=0, help="只返回此序号之后的事件")
    events.add_argument("--limit", type=int, default=50, help="最多 200 条")
    service = group("service", "启动或停止远端常驻服务")
    cmd(service, "start", "service.start", "在当前远端登录桌面启动服务")
    cmd(service, "host", "host.foreground", "在当前 SSH 连接上运行无桌面宿主，直至其他客户端明确停止服务")
    cmd(service, "stop", "service.stop", "无活动受管实例时停止服务")
    session = group("session", "管理独立演示实例")
    launch = cmd(session, "start", "session.start", "启动或复用测试实例，可加 --wait 300 等待就绪")
    launch.add_argument("--scene", choices=["drop", "franka", "pick", "tea", "pour"], default="drop", help="选择落体、空载 Panda、抓放、空壶或带水倒茶场景")
    display = launch.add_mutually_exclusive_group()
    display.add_argument("--headless", dest="display", action="store_const", const="headless",
                         help="无窗口启动，离屏视口不可用时只提供状态")
    display.add_argument("--state-only", dest="display", action="store_const", const="state",
                         help="无窗口启动并停用图像，不承诺移除底层 GPU 渲染")
    robot = group("robot", "读取、规划和确认 Panda 的关节运动")
    cmd(robot, "state", "robot.state", "读取七个机械臂关节角、速度、限制与驱动目标")
    pose = cmd(robot, "pose", "robot.pose", "预览 panda_hand 世界位姿，用 RMPflow 执行")
    pose.add_argument("--position", type=float, nargs=3, required=True, metavar=("X", "Y", "Z"), help="手掌原点，米")
    pose.add_argument("--orientation", type=float, nargs=4, default=[0., 1., 0., 0.],
                      metavar=("W", "X", "Y", "Z"), help="单位四元数，默认沿工具 Z 轴向下")
    pose.add_argument("--seconds", type=float, default=2, help="参考运动时长 1–5 秒，另计实际收敛时间")
    pose.add_argument("--correction", choices=("on", "off"), default="on", help="实测位置反馈，off 用于对照")
    pour = cmd(robot, "pour", "robot.pour", "预览含水倒茶，验收以物理粒子窗口为准")
    pour.add_argument("--route", choices=["legacy", "optimized", "direct"], default="optimized")
    pour.add_argument("--seconds", type=int, default=9, help="水平单程参考时长，4–10 整秒")
    pour.add_argument("--offset-mm", type=int, default=-25, help="壶嘴相对杯心的世界 X 偏移，-42 至 22 整毫米")
    pour.add_argument("--tilt-deg", type=int, default=78, help="保持段名义倾角，60–78 整度")
    tea = cmd(robot, "tea", "robot.tea", "预览空壶抓取、绕柱、倾倒和归位，固定茶具与目标")
    tea.add_argument("--route", choices=["legacy", "optimized", "direct"], default="optimized",
                     help="旧途经点、OSQP 优化（默认），或只检验直线受阻。返程都走旧途经点")
    tea.add_argument("--seconds", type=int, default=9, help="水平单程参考时长，4–10 整秒，默认 9，过短时返回不可行证据")
    pick = cmd(robot, "pick", "robot.pick", "预览抓取、平移、放置与撤离，仅 pick 工作台")
    pick.add_argument("--to", type=float, nargs=2, required=True, metavar=("X", "Y"), help="放置中心的世界坐标，米")
    pick.add_argument("--lift", type=float, default=.14, help="抬升高度 0.10–0.22 米")
    pick.add_argument("--compression", type=float, default=.004,
                      help="指间目标比物块宽度小多少，0.001–0.012 米，默认 0.004")
    pick.add_argument("--seconds", type=float, default=2.5, help="平移参考总时长 1–5 秒，自动绕行可至 8 秒")
    pick.add_argument("--route", choices=("direct", "auto"), help="默认仅直达，auto 允许跨固定立柱绕行")
    pick.add_argument("--dynamic", action="store_true", help="从停放柱直达起步，允许带载平移中按计划号移动试验柱")
    resume = cmd(robot, "reroute", "robot.reroute", "从已复核的带载停点预览剩余路线，保持夹爪和原落点")
    resume.add_argument("id", help="LOAD_INTERRUPTED 对应的原执行请求编号")
    resume.add_argument("--seconds", type=float, default=6., help="剩余水平段的总参考时长 1–8 秒")
    grip = cmd(robot, "grip", "robot.grip", "在物块上方安全高度预览空夹爪开合，仅 pick 工作台")
    grip.add_argument("--width", required=True, type=float, help="两指目标总开度，米，0–0.078")
    planning = cmd(robot, "plan", "robot.plan", "规划单轴或七轴目标，仅预览")
    axes = planning.add_mutually_exclusive_group(required=True)
    axes.add_argument("--delta", type=float, help="仅 J1 增量，绝对值 0.01–0.6 弧度")
    axes.add_argument("--deltas", type=float, nargs=7, metavar="DQ", help="J1–J7 增量，弧度")
    axes.add_argument("--goal", type=float, nargs=7, metavar="Q", help="J1–J7 绝对目标，弧度")
    planning.add_argument("--seconds", type=int, help="运动时长，单轴 1–4 默认 2，七轴 1–8 默认 6，另加 1.5 秒保持")
    planning.add_argument("--route", choices=["auto", "direct"], help="七轴默认自动尝试绕行，direct 只检查直达")
    retry = cmd(robot, "regrasp", "robot.regrasp", "从已复核的抬升滑移修订夹紧量，仅复位后的新预览")
    retry.add_argument("id", help="原 SLIP_STOP 的 robot confirm 请求编号")
    refine = cmd(robot, "refine", "robot.refine", "从同一起点估计单轴或七轴响应滞后，仅预览")
    refine.add_argument("id", help="未补偿的 robot confirm 回执请求编号")
    replan = cmd(robot, "replan", "robot.replan", "对因立柱移动而中断的目标从实测停点重新规划，仅预览")
    replan.add_argument("id", help="PATH_INTERRUPTED 对应的执行请求编号")
    replan.add_argument("--seconds", type=int, default=6, help="新轨迹总时长 1–8 秒")
    post = group("obstacle", "设置工作台上的试验立柱。坐标单位米")
    place = cmd(post, "place", "obstacle.place", "在暂停状态摆放立柱，并使旧预览失效")
    slide = cmd(post, "slide", "obstacle.slide", "在七轴或已启用动态试验的带载平移中移动立柱")
    slide.add_argument("plan_id")
    slide.add_argument("--steps", type=int, default=45, help="指定 1–120 步，每步最多 0.012 米")
    for move_post in (place, slide):
        move_post.add_argument("x", type=float)
        move_post.add_argument("y", type=float)
    cmd(post, "park", "obstacle.park", "把试验立柱移回停放点")
    robot_confirm = cmd(robot, "confirm", "robot.confirm", "确认并执行当前候选，采集逐步反馈")
    robot_confirm.add_argument("plan_id")
    cmd(session, "close", "session.close", "关闭专用测试实例并丢弃其临时场景，保留原有窗口")
    control = group("control", "管理写入控制权")
    cmd(control, "claim", "control.claim", "申请或续期控制权")
    cmd(control, "release", "control.release", "完成或暂停动作后交还控制权")
    cmd(group("scene", "查询受管场景"), "list", "scene.list", "列出可观察物体及其实际位置")
    obj = cmd(group("object", "按路径查询物体"), "get", "object.get", "查询一个物体")
    obj.add_argument("path", help="例如 /World/SimCtl/OrangeCube")
    sim = group("sim", "控制仿真时间")
    step = cmd(sim, "step", "sim.step", "精确推进指定物理步并暂停")
    step.add_argument("steps", type=int, nargs="?", default=1)
    play = cmd(sim, "play", "sim.play", "连续播放后在步数上限暂停")
    play.add_argument("--steps", type=int, default=120)
    run = cmd(sim, "run", "sim.run", "运行到方块连续 10 个物理步落稳，暂停、截图并独立验收")
    run.add_argument("--max-steps", type=int, dest="steps", default=300)
    cmd(sim, "pause", "sim.pause", "优先暂停当前动作")
    cmd(sim, "reset", "sim.reset", "复位当前测试场景，进入新轮次")
    screenshot = cmd(top, "screenshot", "screenshot", "获取静止窗口中的视口 PNG 和物理状态")
    screenshot.add_argument("--window", action="store_true", help="只取受管 Kit 应用窗口，包含 SimCtl 状态面板")
    task = cmd(group("request", "恢复查询执行结果"), "get", "request.get", "按原动作编号查询，禁止重复执行")
    task.add_argument("id")
    demo = group("demo", "协作预览与场景变化实验")
    cmd(demo, "preview", "demo.preview", "预览本轮方块下落计划")
    move = cmd(demo, "move", "demo.move", "将平台横向移动到指定米数")
    move.add_argument("x", type=float, help="世界坐标 x，范围 -0.8 到 0.8")
    confirm = cmd(demo, "confirm", "demo.confirm", "确认预览编号并执行")
    confirm.add_argument("plan_id")
    for sub in (run, screenshot, task, confirm, robot_confirm):
        sub.add_argument("--out", type=Path, help="保存截图的本地 PNG 路径")
        sub.add_argument("--no-download", action="store_true", help="只返回图像摘要与产物编号")
    stream = cmd(top, "stream", "stream", "实时订阅视口 JPEG，持续更新最新帧和采样时刻")
    stream.add_argument("--seconds", type=float, default=10, help="接收时长，默认 10 秒")
    stream.add_argument("--fps", type=int, default=5, help="期望取帧频率，1–15")
    stream.add_argument("--dir", help="新的订阅目录，默认 .out/请求编号")
    stream.add_argument("--record", action="store_true", help="用本机 FFmpeg 录制 MP4")
    stream.add_argument("--preview", action="store_true", help="在本机浏览器打开只读预览")
    model = group("model", "检查带单位的模型、选择开源求解器并核验数值")
    cmd(model, "list", "model.list", "查看远端支持的求解器、单位和规模")
    for verb, desc in (("check", "编译模型并独立复算，跳过数值求解"), ("solve", "求解并独立核对表达式和数值")):
        entry = cmd(model, verb, "model."+verb, desc)
        entry.add_argument("--solver", choices=("auto", "highs", "osqp"), default="auto")
        choice = entry.add_mutually_exclusive_group(required=True)
        choice.add_argument("--file", type=Path, help="UTF-8 的 simctl.model/1 文件")
        choice.add_argument("--example", choices=("duration", "aim"))
    solve = cmd(top, "solve", "solve.qp", "在独立远端进程中调用 OSQP 并复核解")
    choice = solve.add_mutually_exclusive_group(required=True)
    choice.add_argument("--example", choices=["free", "limited", "infeasible"], help="三点轨迹模型")
    choice.add_argument("--model", type=Path, help="本机 JSON 模型文件")
    from experiments.cli import register
    register(group, cmd)
    return p


def _options(argv):
    """允许把通用选项放在子命令后面，用户和智能体可使用同一种命令顺序。"""
    head, rest = [], []
    iterator = iter(argv)
    for item in iterator:
        key, sep, _ = item.partition("=")
        if key == "--json":
            head.append(item)
        elif key in {"--target", "--client-id", "--request-id", "--wait",
                     "--if-instance", "--if-step", "--if-epoch", "--if-revision", "--if-lease"}:
            head.append(item)
            if not sep:
                head.append(next(iterator, ""))
        else:
            rest.append(item)
    return _parser().parse_args(head + rest)


def execute(opt):
    args = {key: getattr(opt, key) for key in ("id", "path", "steps", "plan_id", "x", "y", "delta", "seconds", "fps", "after", "limit",
                                                    "position", "orientation", "correction", "to", "lift", "width", "compression", "offset_mm", "tilt_deg")
            if hasattr(opt, key)}
    if opt.op in {"robot.pick", "robot.tea", "robot.pour"} and opt.route:
        args["route"] = opt.route
    if opt.op == "robot.pick" and opt.dynamic:
        args["dynamic"] = True
    if opt.op == "robot.plan":
        if opt.delta is not None:
            if opt.route:
                raise Fault("USAGE", "--route 只适用于七轴规划")
            args["seconds"] = 2 if opt.seconds is None else opt.seconds
        else:
            opt.op = "robot.plan7"
            args = {"mode": "delta" if opt.deltas is not None else "goal",
                    "angles": opt.deltas if opt.deltas is not None else opt.goal,
                    "seconds": 6 if opt.seconds is None else opt.seconds, "route": opt.route or "auto"}
    guard = {name: val for name, val in (("instance_id", opt.if_instance), ("epoch", opt.if_epoch),
                                         ("revision", opt.if_revision), ("lease", opt.if_lease),
                                         ("physics_step", opt.if_step))
             if val is not None}
    if not math.isfinite(opt.wait) or not 0 <= opt.wait <= 600:
        raise Fault("USAGE", "--wait 应在 0–600 秒内")
    if opt.op.startswith("local."):
        from experiments.cli import execute as experiment_command
        return experiment_command(opt, guard)
    if getattr(opt, "out", None) is not None:
        if opt.out.suffix.lower() != ".png" or opt.no_download:
            raise Fault("USAGE", "--out 需要 PNG 路径，不能同时关闭下载")
    if opt.op == "host.foreground":
        from .transport import foreground
        if guard or opt.wait or opt.client_id:
            raise Fault("USAGE", "前台宿主只接受 SSH 目标")
        return foreground(opt.target, opt.request_id)
    if opt.op == "session.start" and opt.display:
        args["display"] = opt.display
    if opt.op == "session.start" and opt.scene != "drop":
        opt.op = "session." + opt.scene
    if opt.op == "screenshot" and opt.window:
        opt.op = "screenshot.window"
    if opt.op in {"model.check", "model.solve"}:
        if opt.file:
            with opt.file.open("rb") as f:
                spec = decode(f.read(MAX_REQUEST+1), MAX_REQUEST)
        else:
            spec = typed_example(opt.example)
        args.update(spec=spec, solver=opt.solver)
    if opt.op == "solve.qp":
        if opt.model:
            with opt.model.open("rb") as f:
                args["model"] = decode(f.read(MAX_REQUEST + 1), MAX_REQUEST)
        else:
            args["model"] = three_point(opt.example)
    client = Client(opt.target, opt.client_id)
    if opt.op == "stream":
        req = request("stream", args, client.client_id, opt.request_id, guard)
        return capture(client, req, opt.dir, opt.record, opt.preview)
    return client.call(opt.op, args, request_id=opt.request_id, guard=guard, wait=opt.wait,
                       out=getattr(opt, "out", None), download=not getattr(opt, "no_download", False))


def _human(ans):
    history = ans.get("retrieved") or ans.get("replayed")
    if history:
        print("历史请求回执，未重复执行。当前现场请查询 status", file=sys.stdout if ans["ok"] else sys.stderr)
    if not ans["ok"]:
        e = ans["error"]
        print(f"{e['code']}  {e['message']}", file=sys.stderr)
        # 七轴逐步反馈可能超过千行。终端只显示判断下一步所需的信息，--json 仍返回完整证据。
        hidden = {"code", "message", "trajectory", "samples", "brake_samples", "evidence", "recovery",
                  "stop_verification", "model", "solution", "stopped", "liquid_frames"}
        details = {k: v for k, v in e.items() if k not in hidden}
        if details:
            print(json.dumps(details, ensure_ascii=False), file=sys.stderr)
        stop = e.get("stop_verification", {})
        if stop.get("verdict") == "passed" and stop.get("scope") == "controlled_stop_only":
            print(f"停车验收通过    第 {stop['stop_step']} 步    原任务未完成", file=sys.stderr)
            if not history:
                print(f"核实仍在原停点后可预览    .\\simctl.cmd robot replan {ans['request_id']}", file=sys.stderr)
        elif stop.get("verdict") == "passed" and stop.get("scope") == "loaded_hold_only":
            print(f"第 {stop['trigger_step']} 步发现阻挡，第 {stop['stop_step']} 步暂停。"
                  f"仍双侧夹持，最大滑移 {1000*stop['peak_slip_m']:.2f} 毫米，尚未放置", file=sys.stderr)
            if not history:
                print(f"确认仍在停点后可预览    .\\simctl.cmd robot reroute {ans['request_id']}", file=sys.stderr)
        elif stop.get("verdict") == "passed" and stop.get("scope") == "slip_diagnosis_only":
            print(f"抬升滑移 {stop['slip_m']*1000:.2f} 毫米    仅诊断通过，抓放未完成", file=sys.stderr)
            if not history:
                print(f"核对现场并明确复位后可预览    .\\simctl.cmd robot regrasp {ans['request_id']}", file=sys.stderr)
        elif stop:
            print("停车验收未通过    " + stop.get("reason", "请检查现场"), file=sys.stderr)
        if any(key in e for key in hidden - {"code", "message"}):
            print("详细记录可用 request get 配合 --json 查看", file=sys.stderr)
        print(f"请求编号  {ans.get('request_id') or '-'}", file=sys.stderr)
        return
    r = ans["result"]
    if "tasks" in r:
        for name, entry in r["tasks"].items():
            print(f"{name:<12} {entry['title']}    {entry['scene']}    {entry['metric']}")
    if r.get("study"):
        job = r["study"]
        print(f"实验  {job['id']}    {job['task']}    {job['phase']}    {job['attempt']}/{job['trials']}")
        if job.get("change"):
            print(f"建模  {job['change']}    {job.get('engine') or '-'}    剩余 {job['seconds_left']:.1f} 秒")
        if job.get("outcomes"):
            print("已完成轮次  " + " / ".join(job["outcomes"]))
        if job["plan_id"]:
            # 远端执行期间也会携带关联计划号，只有审阅阶段的协作动作还需要人工确认。
            label = ("待核对计划" if job["phase"] == "review" and job["mode"] == "collaborative"
                     else "执行计划" if job["phase"] == "executing" else "关联计划")
            print(label + "  " + job["plan_id"])
        if r.get("state") == "review" and "target" in r:
            print("本段目标  " + json.dumps(r["target"], ensure_ascii=False))
            print("尚未执行。核对后使用 experiment confirm 或 reject，并提供 --dir 和 --plan-id。")
        if job.get("command"):
            print("下一段  " + json.dumps(job["command"], ensure_ascii=False))
    if not r.get("study") and r.get("last_study"):
        old = r["last_study"]
        print(f"上次实验  {old['task']}    {old['verdict']}    {old['reason']}    编号 {old['run_id']}")
    if "directory" in r:
        print("运行目录  " + r["directory"])
    if r.get("state") == "not_running":
        print("当前未运行", (r.get("last") or {}).get("reason", "请核对远端状态和本机记录"))
    if "report" in r:
        report = r["report"]
        print(f"实验结果  {report['verdict']}    {report['reason']}    最佳轮次 {report['best_attempt'] or '-'}")
        for item in report["trials"]:
            # 不把失败轮次中的空值误写成零误差。JSON 保留原始米数和比例，终端给出直接可读的量纲。
            value = item.get("score")
            if value is None:
                metric = "未计分"
            elif report["task"] == "pour":
                metric = f"归位入杯率 {value:.2%}"
            elif report["task"] in {"transfer", "relay"}:
                label = "最大落点误差" if report["task"] == "relay" else "落点误差"
                metric = f"{label} {value*1000:.2f} 毫米"
            else:
                metric = str(value)
            print(f"  {item['attempt']}    {item['role']}    {item['outcome']}    {metric}")
            counts = item.get("metrics", {}).get("terminal_counts")
            if counts:
                print(f"       末帧粒子  杯内 {counts['cup']}    壶内 {counts['pot']}    "
                      f"洒出 {counts['spilled']}    在途 {counts['transit']}    未分类 {counts['unknown']}")
        if "paused_at_step" in report:
            print(f"暂停已确认    第 {report['paused_at_step']} 步")
    for field in ("replay", "recovered", "restored_images", "unknown", "image_path"):
        if field in r:
            print(field, r[field])
    if "engines" in r:
        for name, caps in r["engines"].items():
            print(name, caps.get("version", "-"), "/".join(caps["classes"]), caps.get("license", "-"),
                  "已部署" if caps["installed"] else "未部署")
        print("可用单位  " + "  ".join(r["units"]))
        print("参考系  " + "  ".join(r["frames"]))
    if "selection" in r:
        choice = r["selection"]
        print(f"模型  {r['spec']['name']}    第 {r['spec']['revision']} 版    {r['model_check']['verdict']}")
        print(choice["problem"], choice["engine"], choice["reason"])
        print("模型校验只覆盖表达式，物理假设尚待仿真检验")
    if "service" in r:
        print(f"服务  {r['service']}    实例  {r.get('state', '-')}    {r.get('instance_id', '')}")
    if "display" in r:
        print("显示  " + r["display"] + "    宿主  " + r.get("host_mode", "desktop"))
    if "host" in r:
        host = r["host"]
        print(f"版本  {host.get('build')}    支持  {host['supported']}    已安装 OSQP 和 HiGHS  {host['solver_installed']}")
        caps = r.get("capabilities", {})
        skills = [label for key, label in (("pose", "位姿"), ("grip", "夹爪"), ("pick", "抓放"), ("regrasp", "重抓"),
                                             ("loaded_dynamic", "带载停车与改道"), ("tea", "空壶倒茶"), ("pour", "含水倒茶"))
                  if caps.get(key)]
        if skills:
            print("场景支持  " + "、".join(skills))
    v = r.get("view", r)
    if v.get("liquid"):
        water = v["liquid"]
        if water.get("ready"):
            print(f"物理粒子  第 {water['step']} 步，杯内 {water['cup']} / {water['count']}（瞬时观测）")
        else:
            print("液体观测未就绪")
    if "timeline" in v:
        print(f"时间线  {v['timeline']}    第 {v['epoch']} 轮    第 {v['physics_step']} 步    {v['sim_time_s']:.4f} 秒")
    if "z_m" in v:
        print(f"方块高度  {v['z_m']:.5f} 米    竖直速度  {v['vz_m_s']:.5f} 米/秒")
    if "robot" in v:
        robot = v["robot"]
        print("Panda 关节角（弧度）  " + "  ".join(f"{pos:.4f}" for pos in robot["q_rad"]))
        print("手部位置（米）  " + str(robot["hand_position_m"]))
        print("手部姿态（wxyz）  " + str(robot["hand_quaternion_wxyz"]))
        print(f"双指总开度  {1000*sum(robot['finger_positions_m']):.1f} 毫米")
    if "payload" in v:
        print(("壶底中心（米）  " if "tea_setup" in v else "物块中心（米）  ") + str(v["payload"]["position_m"]))
    metrics = v.get("tracking") or {}
    if metrics.get("phase"):
        print("最近阶段  " + metrics["phase"])
        if metrics.get("slip_m") is not None:
            print(f"负载相对滑移  {1000*metrics['slip_m']:.2f} 毫米")
        if metrics.get("post_steps") is not None:
            print(f"本次移柱已实测 {metrics['post_steps']} 步    连杆至柱间距下界 {1000*metrics['arm_post_gap_m']:.2f} 毫米")
        if metrics.get("fault"):
            print("上次动作中断  " + metrics["fault"])
    if "phase" in v or "reason" in v:
        print(v.get("phase") or v.get("reason"))
    if "control" in r:
        print("控制权  " + ("当前客户端" if r["control"]["mine"] else "其他客户端" if r["control"]["held"] else "空闲"))
    if "trajectory" in r:
        plan = r["trajectory"]
        if plan.get("kind") in {"pose", "pick", "grip", "tea"}:
            print("任务  " + plan["kind"] + "    " + " → ".join(p["name"] for p in plan["phases"]))
            print("目标  " + json.dumps(plan["request"], ensure_ascii=False))
            if plan["kind"] == "tea":
                info = plan["profile"]
                label = "含水倒茶" if plan["tea_setup"]["water"] else "空壶，不含液体"
                print(f"{label}    单程参考 {info['distance_m']:.3f} 米    "
                      f"负载到柱的参考间距下界 {1000*info['min_pot_gap_m']:.1f} 毫米")
            if "continuation" in plan:
                via = plan["profile"].get("via_m", [])
                print("保留原夹持    来源 " + plan["continuation"]["based_on"]
                      + ("    途经点（米） " + str(via) if via else "    已重算直达路线"))
            if "retune" in plan:
                change = plan["retune"]
                print(f"根据请求 {change['based_on']} 的滑移证据修订夹紧量    "
                      f"{change['prior_request']['compression']*1000:g} → {plan['request']['compression']*1000:g} 毫米")
            if r.get("plan_id") and not history:
                wait = 550 if plan.get("substeps") else 250 if plan["kind"] == "tea" else 100
                print(f"预览未执行。核对后可用 robot confirm <预览编号> --wait {wait} 确认")
        elif plan.get("kind") == "panda7":
            path = "直达" if len(plan["segments"]) == 1 else "绕行"
            print(f"七轴同步  {path}    运动 {plan['motion_steps']} 步    保持 {plan['hold_steps']} 步")
            print("目标弧度  " + "  ".join(f"{q:+.4f}" for q in plan["goal_rad"]))
            print(f"规划最小间距下界  {1000*plan['profile']['min_clearance_lower_m']:.1f} 毫米")
            if plan.get("compensation"):
                print("补偿轴  " + "  ".join(a["joint"] for a in plan["compensation"]["axes"] if a["used"]))
        else:
            print(f"J1 计划  {plan['delta_rad']:+.4f} 弧度    目标  {plan['goal_rad']:+.4f} 弧度"
                  f"    运动  {plan['motion_steps']} 步    保持  {plan['hold_steps']} 步")
            if plan.get("compensation"):
                print(f"估计响应滞后  {plan['compensation']['lag_s']:.5f} 秒    原始参考轨迹不变")
    refs = v.get("tea_landmarks") or v.get("object", {}).get("landmarks")
    if refs:
        print(f"壶嘴相对杯口中心    水平距离 {1000*refs['radial_m']:.1f} 毫米"
              f"    高差 {1000*refs['above_rim_m']:+.1f} 毫米    壶身倾角 {refs['tilt_deg']:.2f}°")
    if "obstacle" in v:
        print("立柱中心（米）  " + str(v["obstacle"]["center_m"]))
    if r.get("slide"):
        print("立柱移动已受理  " + str(r["slide"]))
    if "image" in r:
        print("截图  " + r["image"].get("local_path", r["image"]["artifact_id"]))
    if "download_error" in ans:
        print("动作已执行，下载失败  " + ans["download_error"]["message"], file=sys.stderr)
    for field, label in (("object", "物体"), ("solution", "数值求解"), ("verification", "独立验收"),
                         ("plan_id", "预览编号"), ("latest", "最新帧"), ("recording", "录制文件")):
        if field == "verification" and r.get(field, {}).get("scope") in {"pose", "grip", "pick", "tea", "pour"}:
            # 人工终端展示摘要，逐步、逐段原始测量仍完整保留在 JSON 内。
            check = r[field]
            print(f"独立验收  {check['verdict']}    {check['steps']} 步    禁止接触 {check['forbidden']} 次")
            if check["scope"] in {"tea", "pour"}:
                if check.get("liquid"):
                    w = check["liquid"]
                    print(f"倾倒保留 {w['tilted_fraction']:.2%}    归位保留 {w['retained_fraction']:.2%}    已洒出 {w['spilled_fraction']:.2%}")
                print(f"去程壶底水平路程（10 Hz） {1000*check['distance_10hz_m']:.1f} 毫米"
                      f"    去程壶柱最小间距下界 {1000*check['outbound_gap_m']:.1f} 毫米")
                print(f"壶身最大倾角 {check['peak_tilt_deg']:.1f}°    壶嘴最大偏差 {check['spout_peak_m']*1000:.2f} 毫米"
                      f"    归位偏差 {check['return_error_m']*1000:.2f} 毫米")
            elif check["scope"] == "pick":
                print(f"落点误差  {1000*check['placement_error_m']:.2f} 毫米    "
                      f"最大滑移  {1000*check['peak_slip_m']:.2f} 毫米")
            elif check["scope"] == "pose":
                end = check["phases"][-1]
                print(f"手掌位置误差  {1000*end['hand_error_m']:.2f} 毫米    "
                      f"转角误差  {math.degrees(end['angle_error_rad']):.2f} 度")
            continue
        if r.get(field):
            print(label + "  " + (r[field] if isinstance(r[field], str) else json.dumps(r[field], ensure_ascii=False)))
    if "objects" in r and "z_m" not in r and "robot" not in r:
        for obj in r["objects"]:
            print(f"{obj['path']}    {obj['position_m']} 米")
    if r.get("state") == "pending":
        print("已受理，使用 request get 查询同一编号")
    if "state" in r and "service" not in r and r["state"] in {"closing", "stopping"}:
        print("正在退出")
    if "events" in r:
        for item in r["events"]:
            print(f"{item['sequence']:>5}   {item['source']:<9}    {item['event']:<16}   "
                  f"{item.get('op', '')}  {item.get('code', '')}  {item.get('request_id', '')}")
        print(f"下次读取可用 events --after {r['cursor']}")
    # 模型清单也有 frames 字段，表示允许的参考系。只有媒体订阅结果含接收帧率。
    if "received_fps" in r and type(r.get("frames")) is int:
        print(f"接收 {r['frames']} 帧    实际 {r['received_fps']} 帧/秒")
    print("请求编号  " + ans["request_id"])


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    rid = new_id()
    try:
        opt = _options(argv)
        rid = opt.request_id if opt.request_id is not None else rid
        opt.request_id = rid
        ans = execute(opt)
    except Fault as exc:
        ans = exc.result(rid)
    except OSError as exc:
        ans = Fault("LOCAL_IO", "无法读取或保存本机文件", detail=str(exc)).result(rid)
    except KeyboardInterrupt:
        ans = Fault("INTERRUPTED", "本机接收中断，先查询原请求，不会自动重放").result(rid)
    if "--json" in argv or any(s.startswith("--json=") for s in argv):
        sys.stdout.buffer.write(encode(ans) + b"\n")
    else:
        _human(ans)
    if not ans["ok"]:
        return 2 if ans["error"]["code"] in {"USAGE", "BAD_ARGUMENT", "BAD_ID"} else 1
    if "download_error" in ans:
        return 3
    # verify/replay 回答归档是否可靠。一次未达标的试验也可以拥有完整、一致的证据。
    if ((ans["result"].get("state") != "reviewed" and ans["result"].get("report", {}).get("verdict") == "failed")
            or ans["result"].get("unknown")):
        return 4
    if ans["result"].get("verification", {}).get("verdict") in {"failed", "insufficient"}:
        return 4
    return 0
