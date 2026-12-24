"""离线复验与发布。重新读取原始请求、物理回执和视频索引，不能凭摘要或图片推断成功。"""

import math
from pathlib import Path

from simctl.protocol import Fault, decode, request
from validation import models
from validation.study import assess, compare_start, recompute, require
from . import archive
from .catalog import contract, decision, summarize
from .proposals import actions, binding, challenge, forecast, propose


def _pair(folder, name, op, meta, *, args=None, bound=True):
    intent = archive.load(folder/(name+".intent.json"))
    answer = archive.load(folder/(name+".json"))
    require(intent["op"] == op and intent["request_id"] == answer["request_id"], "操作或请求编号不符 "+name)
    # 同一编号不可为两种不同的意图服务，离线也执行协议的完整字段校验。
    request(op, intent["args"], "review", intent["request_id"], intent["guard"])
    if args is not None:
        require(intent["args"] == args, "原始请求与批准的参数不符 "+name)
    if bound:
        g = intent["guard"]
        require(g["instance_id"] == meta["instance_id"] and g["lease"] == meta["lease"]
                and g["study_id"] == meta["id"], "实例、实验或控制代次不符")
    return intent, answer


def _media(folder, meta, epoch):
    from simctl.media import count_recorded_frames
    media = archive.load(folder/"media.json")
    video = folder/"recording.mp4"
    require(video.stat().st_size > 128 and media["instance_id"] == meta["instance_id"], "录像缺失或来源不一致")
    last = count = 0
    elapsed = -1
    with (folder/"frames.ndjson").open("rb") as f:
        for line in f:
            frame = decode(line)
            count += 1
            require(frame["instance_id"] == meta["instance_id"] and frame["epoch"] == epoch and frame["index"] == count
                    and frame["sequence"] > last and frame["source"] == "viewport", "录像索引错位或跨轮")
            require(frame["step_before"] <= frame["step_after"] and math.isfinite(frame["elapsed_s"])
                    and frame["elapsed_s"] > elapsed and frame["association"] == "unverified", "录像时间或物理步区间不符")
            elapsed = frame["elapsed_s"]
            last = frame["sequence"]
    require(count == media["frames"] and count > 0, "录像没有对应帧")
    require(count_recorded_frames(video) == count, "录像解码帧数与采集索引不符")
    return count


def check_recordings(root):
    """恢复前先核实已确认动作的本机录像。断线丢失的采集区间不可从实时视口重建。"""
    meta = archive.load(root/"run.json")
    if not meta["policy"]["settings"]["video"]:
        return
    for intent in sorted(root.glob("trial-*/action-*.intent.json")):
        leg = intent.name.split(".")[0].split("-")[-1]
        if leg not in {"1", "2", "3"}:
            raise Fault("BAD_ARCHIVE", "动作段编号异常")
        try:
            _media(intent.parent/f"video-{leg}", meta, archive.load(intent)["guard"]["epoch"])
        except (KeyError, TypeError, ValueError, OSError, Fault) as exc:
            raise Fault("INCOMPLETE_VIDEO", "原录像缺失或无法复核，停止续跑，保留已有证据",
                        segment=leg, trial=intent.parent.name) from exc


def _trial(root, meta, anchor, rows, claimed):
    policy, n = meta["policy"], len(rows)+1
    cfg = policy["settings"]
    task = cfg["task"]
    role, source = decision(policy, rows)
    require(role in ("candidate", "repeat"), "达到停止条件后仍有额外尝试")
    folder = archive.trial(root, n)
    if n > 1:
        _, reset = _pair(folder, "reset", "sim.reset", meta, args={})
        require(cfg["allow_reset"] and reset["result"]["epoch"] == anchor["epoch"]+n-1, "未授权或不完整的初态重建")
    initial, opened = _pair(folder, "start", "experiment.next", meta, args={})
    start = opened["result"]
    view = start["start"]
    choice = propose(policy, view, rows, role, source)
    require(start["proposal"] == choice and view["epoch"] == anchor["epoch"]+n-1
            and start["comparison"] == compare_start(anchor, view), "轮次、初始条件或模型修订来源不符")
    g = initial["guard"]
    require(all(g[k] == view[k] for k in ("epoch", "revision", "physics_step")), "模型起点不一致")
    model_request, solution = _pair(folder, "model", "model.solve", meta,
                                    args={"spec": choice["spec"], "solver": cfg["solver"]})
    out = solution["result"]
    require(model_request["guard"] == g and out["spec"] == choice["spec"] and out["selection"]["requested"] == cfg["solver"]
            and models.audit(choice["spec"], out) == out["model_check"] and
            models.check(choice["spec"], out, out["solution"]) == out["verification"], "有量纲模型或数值复验不符")
    verdict = binding(policy, choice, out)
    matched, bound = _pair(folder, "bind", "experiment.bind", meta, args={"model_id": solution["request_id"]})
    require(matched["guard"] == g and all(bound["result"][k] == v for k, v in verdict.items()),
            "执行参数与独立核验后的模型不符")
    row = {"attempt": n, "epoch": view["epoch"], "role": role, "source": choice["source"], "proposal": choice,
           "comparison": start["comparison"], "engine": out["solution"]["solver"],
           "model_id": solution["request_id"], "simulation_seconds": 0., "metrics": {}, "receipts": [],
           "plans": [], "score": None, "feasible": False, "outcome": "unverified"}
    if "failure" in verdict:
        row.update(outcome=verdict["failure"], metrics=verdict["diagnosis"], wall_seconds=claimed["wall_seconds"])
        require(0 < row["wall_seconds"] <= cfg["attempt_seconds"] and row == claimed and
                not any(folder.glob("action-*.json")) and not any(folder.glob("preview-*.json")),
                "失败的模型仍发生预览或执行")
        return row, 0
    params = row["parameters"] = verdict["parameters"]
    row["prediction"] = forecast(choice, params, rows)
    require(bound["result"]["prediction"] == row["prediction"], "执行前的预测登记不符")
    if role == "repeat":
        require(params == rows[source-1]["parameters"], "复验没有使用入选参数")
    prior = None
    step = view["physics_step"]
    frames = 0
    for leg in range(1, 4):
        op, args = actions(task, row, rows)
        requested, preview = _pair(folder, f"preview-{leg}", op, meta, args=args)
        p = preview["result"]
        plan, ident = p["trajectory"], p["plan_id"]
        require(plan["plan_id"] == ident == p["preview_id"] and p["instance_id"] == meta["instance_id"]
                and plan["epoch"] == row["epoch"] and plan["start_step"] == step and p["timeline"] == "paused",
                "预览和执行起点不一致")
        require(all(requested["guard"][k] == p[k] for k in ("epoch", "revision", "physics_step")),
                "预览意图与实测起点不一致")
        if leg == 1:
            require(plan["start"] == view["robot"] and plan["start_payload"] == view["payload"]
                    and plan["request"] == params, "实际起点、原始负载或首段参数不匹配")
        if view["viewport"]:
            camera, image = _pair(folder, f"frame-{leg}", "screenshot", meta, args={})
            archive.image_slot(root, folder/f"frame-{leg}.json", meta, camera, image)
            require(image["result"]["physics_step"] == step and
                    archive.digest(folder/f"before-{leg}.png") == image["result"]["image"]["sha256"], "预览截图无效")
        approval = archive.load(folder/f"approval-{leg}.json")
        intent, a = _pair(folder, f"action-{leg}", "robot.confirm", meta, args={"plan_id": ident})
        require(approval["plan_id"] == ident and approval["guard"] == intent["guard"] and approval["mode"] == cfg["mode"]
                and all(intent["guard"][k] == p[k] for k in ("epoch", "revision", "physics_step"))
                and requested["sent_ns"] <= approval["approved_ns"] <= intent["sent_ns"],
                "确认来源或计划编号不符")
        error = a.get("error", {})
        payload = a.get("result", error.get("evidence", error))
        require(payload["trajectory"] == plan and payload["instance_id"] == meta["instance_id"], "计划或实例在预览后被替换")
        archive.image_slot(root, folder/f"action-{leg}.json", meta, intent, a)
        if payload.get("image"):
            require(archive.digest(folder/f"after-{leg}.png") == payload["image"]["sha256"], "末帧与请求不符")
        if task == "relay" and leg == 2:
            _, moved = _pair(folder, "slide", "obstacle.slide", meta, args={"plan_id": ident, **challenge(role)})
            row["slide"] = moved["request_id"]
            require(all(payload["slides"][0][k] == v for k, v in moved["result"]["slide"].items()), "挑战布局与执行记录不符")
        if cfg["video"]:
            frames += _media(folder/f"video-{leg}", meta, row["epoch"])
        recompute(task, a, prior)
        row["receipts"].append(a["request_id"])
        row["plans"].append(ident)
        if assess(task, row, a):
            break
        prior = error if error else None
        point = payload.get("stopped", payload)
        step = point["physics_step"]
    else:
        raise Fault("STUDY_MISMATCH", "缺少完成回执")
    row["wall_seconds"] = claimed["wall_seconds"]
    require(0 < row["wall_seconds"] <= cfg["attempt_seconds"] and row == claimed, "复算与远端试验评价不一致")
    return row, frames


def audit(root, report):
    """区分证据一致与任务成功。未达标也可以有完整、可复查的记录。"""
    try:
        meta = archive.load(root/"run.json")
        policy = contract(meta["policy"]["settings"])
        require(meta["policy"] == policy and meta["id"] == report["run_id"], "冻结规则或运行身份不符")
        doctor = archive.load(root/"doctor.json")
        _, claimed_host = _pair(root, "claim", "control.claim", meta, args={}, bound=False)
        host = claimed_host["result"]
        require(all(doctor[k] == host[k] == meta[k] for k in ("instance_id", "release", "session_id",
                                                            "display", "host_mode", "version", "workflow_sha256"))
                and doctor["host"]["build"] == meta["build"] and host["control"]["mine"]
                and host["control"]["lease"] == meta["lease"], "主机、构建或租约不符")
        opening, opened = _pair(root, "open", "experiment.open", meta, args={"settings": policy["settings"]}, bound=False)
        anchor = opened["result"]["anchor"]
        require(opening["guard"]["lease"] == meta["lease"] and anchor["build"] == meta["build"]
                and opening["guard"]["instance_id"] == meta["instance_id"]
                and all(opening["guard"][k] == anchor[k] == host["view"][k]
                        for k in ("epoch", "revision", "physics_step")), "初始现场与授权不符")
        compare_start(doctor["view"], anchor)
        require(opened["request_id"] == meta["id"] and opened["result"]["policy"] == policy, "服务端合同不一致")
        _, ended = _pair(root, "end", "experiment.end", meta, args={})
        require(ended["result"]["report"] == report, "汇总与服务端终态冲突")
        rows, count = [], 0
        ids = [archive.load(p)["request_id"] for p in root.rglob("*.intent.json")]
        require(len(ids) == len(set(ids)), "存在重复使用的请求编号")
        for claimed in report["trials"]:
            row, frames = _trial(root, meta, opened["result"]["anchor"], rows, claimed)
            rows.append(row)
            count += frames
        reason = report["reason"]
        if reason not in ("WALL_BUDGET", "ATTEMPT_BUDGET", "PAUSED", "STUDY_TIMEOUT"):
            require(reason == decision(policy, rows)[0], "停止条件与预算或结果不符")
        expected = summarize(policy, rows, reason)
        require(all(report[k] == v for k, v in expected.items()), "候选排名或结论不符")
        submitted = list(root.glob("trial-*/action-*.intent.json"))
        unscored = len(submitted)-sum(len(r["receipts"]) for r in rows)
        require(unscored >= 0 and (unscored == 0 or reason in ("WALL_BUDGET", "ATTEMPT_BUDGET", "PAUSED", "STUDY_TIMEOUT")),
                "存在未说明的执行意图")
        if report["verdict"] == "passed":
            require(len(rows) > 0 and report["elapsed_seconds"] <= policy["settings"]["seconds"]
                    and len(list(root.glob("trial-*/action-*.json"))) == 2*sum(len(r["receipts"]) for r in rows),
                    "超出预算或遗漏额外动作")
        return {"verdict": "passed", "scope": "completed_trials", "completed": len(rows),
                "actions": sum(len(r["receipts"]) for r in rows), "unscored_action_intents": unscored,
                "unverified_stops": sum("unverified_stop" in r["metrics"] for r in rows),
                "indexed_frames": count, "decoded_frames": count,
                "task_verdict": report["verdict"]}
    except (TypeError, ValueError, IndexError, KeyError, OSError, ArithmeticError, AttributeError, Fault) as exc:
        return {"verdict": "failed", "reason": str(exc)[:240]}


def review(root):
    archive.check_inventory(root)
    report = archive.load(root/"report.json")
    check = audit(root, report)
    if check.get("verdict") != "passed" or check != archive.load(root/"audit.json"):
        raise Fault("INCOMPLETE_EVIDENCE", check.get("reason", "离线复查摘要与归档不一致"))
    return dict(state="reviewed", verification=check, report=report, directory=str(root))


def replay(root, dest):
    from .replay import page
    archive.write(dest, page(root, dest))


def publish(root, report):
    """封存前独立复算。只要复验失败便单列证据错误，绝不拿上次成功结果补齐。"""
    checked = audit(root, report)
    path = root/"report.json"
    if not path.exists():
        archive.write(path, report)
    require(archive.load(path) == report, "目录中存在其他终态")
    if checked["verdict"] != "passed":
        raise Fault("INCOMPLETE_EVIDENCE", checked["reason"], directory=str(root))
    if not (root/"audit.json").is_file():
        archive.write(root/"audit.json", checked)
    html = root/"replay.html"
    if not html.exists():
        replay(root, html)
    archive.write(root/"SHA256SUMS", archive.inventory(root))
    return {"state": "sealed", "directory": str(root), "report": report,
            "verification": checked, "replay": str(html)}
