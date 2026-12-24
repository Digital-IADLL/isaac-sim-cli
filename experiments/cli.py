"""实验命令。协作只对指定计划号生效，查看、证据找回、离线复核和回放不签发运动命令。"""

from pathlib import Path

from simctl.client import Client
from simctl.protocol import Fault, MAX_REQUEST, success

from . import archive
from .catalog import MODES, TASKS, settings
from .driver import Runner, result


def register(group, command):
    top = group("experiment", "运行有预算的任务，协作确认、自动迭代或批量复验")
    command(top, "list", "local.list", "列出受支持的任务、场景和主指标")
    run = command(top, "run", "local.run", "从指定实例的标定初态开始，默认只预览本段")
    run.add_argument("task", choices=tuple(TASKS))
    run.add_argument("--mode", choices=MODES, default="collaborative")
    run.add_argument("--dir", type=Path, required=True, help="本轮新目录，禁止覆盖")
    run.add_argument("--trials", type=int, help="总轮数，包含最佳方案复验")
    run.add_argument("--wall-seconds", type=int, help="全程墙钟上限")
    run.add_argument("--attempt-seconds", type=int, help="每轮墙钟上限")
    run.add_argument("--patience", type=int, default=2, help="连续无改善的上限")
    run.add_argument("--allow-reset", action="store_true", help="允许在本次专用实验中的两轮之间复位")
    run.add_argument("--probe", action="store_true", help="用低倾角或低预载做受监控的首轮反例试验")
    run.add_argument("--goal", type=float, help="倒茶为最低入杯比例，搬运为目标落点误差上限（米）")
    run.add_argument("--route", choices=("legacy", "optimized"), default="optimized")
    run.add_argument("--solver", choices=("auto", "osqp", "highs"), default="auto")
    run.add_argument("--model", type=Path, help="首轮结构化模型，不能改变验收标准")
    run.add_argument("--video", action="store_true", help="逐段录像，首帧不可用时停止")
    for verb, prompt in (("confirm", "确认本段计划"), ("reject", "驳回本段并撤销实验"),
                         ("status", "核对运行状态"), ("cancel", "撤销实验并检查暂停"),
                         ("recover", "只找回原请求证据"), ("resume", "明确继续未完成的原实验"),
                         ("verify", "独立复算归档"), ("replay", "用原始记录生成离线回放")):
        parser = command(top, verb, "local."+verb, prompt)
        parser.add_argument("--dir", type=Path, required=True)
        if verb in ("confirm", "reject"):
            parser.add_argument("--plan-id", required=True)
        if verb == "replay":
            parser.add_argument("--html", type=Path, required=True, help="新的 HTML 文件，不能写入冻结目录")


def execute(opt, expected):
    verb = opt.op.split(".")[1]
    if verb == "list":
        return success(opt.request_id, tasks=TASKS, modes=list(MODES))
    root = opt.dir.resolve()
    if verb in ("verify", "replay"):
        from .review import review, replay
        verified = review(root)
        if verb == "replay":
            path = opt.html.resolve()
            if path.suffix.lower() != ".html" or path.is_relative_to(root):
                raise Fault("BAD_PATH", "只允许输出到归档之外的新 HTML 文件")
            replay(root, path)
            verified["replay"] = str(path)
        return success(opt.request_id, **verified)
    if verb == "status" and (root/"SHA256SUMS").is_file():
        archive.check_inventory(root)
        return success(opt.request_id, state="sealed", report=archive.load(root/"report.json"), directory=str(root))
    if verb == "status" and (root/"cancelled.json").is_file():
        # 这里只展示本地的撤销回执，不能当成当前线程仍停在该物理步的证明。
        return success(opt.request_id, state="cancelled", report=archive.load(root/"cancelled.json"), directory=str(root))
    client = Client(opt.target, opt.client_id)
    if verb == "run":
        cfg = settings(opt.task, opt.mode, trials=opt.trials, seconds=opt.wall_seconds,
                       attempt_seconds=opt.attempt_seconds, patience=opt.patience, goal=opt.goal,
                       allow_reset=opt.allow_reset, probe=opt.probe, route=opt.route, solver=opt.solver,
                       model=archive.load(opt.model, MAX_REQUEST) if opt.model else None, video=opt.video)
        response = Runner.begin(client, root, cfg, opt.if_instance, opt.request_id, expected)
    else:
        runner = Runner.attach(client, root)
        if expected and any(guard_value != runner.meta.get(k) for k, guard_value in expected.items()):
            raise Fault("STALE_STATE", "目标与原实验不符，复查时只需原目录和计划编号")
        if verb == "status":
            h = result(client.call("status"))
            live = h.get("study") or {}
            old = h.get("last_study") or {}
            known = live.get("id") == runner.meta["id"]
            response = dict(state=live["phase"] if known else "not_running", study=live if known else None,
                            last=old if old.get("run_id") == runner.meta["id"] else None, directory=str(root))
        elif verb == "cancel":
            # 取消允许与运行进程并行，避免操作者等待正在播放的长动作结束。
            if (root/"SHA256SUMS").exists():
                raise Fault("SEALED", "已封存的实验不能取消")
            response = runner.cancel("cancelled")
        else:
            with archive.writer(root):
                if verb == "reject":
                    response = runner.cancel("rejected", opt.plan_id)
                elif verb == "recover":
                    response = archive.recover(root, client)
                elif verb == "resume":
                    done = archive.recover(root, client)
                    if done["unknown"]:
                        raise Fault("RESULT_UNKNOWN", "有未确认的历史请求，禁止继续", **done)
                    from .review import check_recordings
                    check_recordings(root)
                    response = (runner.seal(archive.load(root/"end.json")["result"]["report"])
                                if (root/"end.json").is_file() else runner.advance())
                else:
                    response = runner.advance(opt.plan_id)
    return success(opt.request_id, **response)
