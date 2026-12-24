"""从逐步证据提取小型离线索引。回放保留实测时序，图像与轨迹按各自时钟浏览。"""

import json
import math
import os
from pathlib import Path
from urllib.parse import quote

from simctl.media import video_timestamps
from simctl.protocol import decode
from .archive import load, trial


def _timing(folder):
    """把录像真实 PTS 与每帧采集的物理步区间配对，拒绝用固定帧率猜测同步点。"""
    video = folder/"recording.mp4"
    if not video.exists():
        return []
    times = video_timestamps(video)
    with (folder/"frames.ndjson").open("rb") as f:
        return [[round(t, 6), entry["step_before"], entry["step_after"]]
                for t, entry in zip(times, map(decode, f), strict=True)]


def page(root, dest):
    meta = load(root/"run.json")
    report = load(root/"report.json")

    def link(path):
        if not path.is_file():
            return None
        try:
            return quote(Path(os.path.relpath(path, dest.parent)).as_posix())
        except ValueError:
            return path.resolve().as_uri()

    items = []
    for row in report["trials"]:
        folder = trial(root, row["attempt"])
        for leg in range(1, len(row["receipts"])+1):
            path = folder/f"action-{leg}.json"
            receipt = load(path)
            err = receipt.get("error", {})
            result = receipt.get("result", err.get("evidence", err))
            task = result["trajectory"]
            frames = []
            for s in result["samples"]:
                actual = s.get("links_xyzw")
                hand = actual[8][:3] if actual else [x*1e-7 for x in s["links_xyzw_e7"][8][:3]]
                w, i, j, k = s["payload"]["wxyz"]
                tilt = math.degrees(math.acos(max(-1., min(1., 1-2*(i*i+j*j)))))
                frames.append([s["step"], s["phase"], s.get("reference_m", s.get("reference_position_m")),
                               hand, s["payload"]["position_m"], s["q_rad"], s["command_rad"],
                               s.get("post_m", task["obstacle"]["center_m"]), round(tilt, 4),
                               round(1000*sum(s["finger_positions_m"]), 4)])
            water = result.get("verification", {}).get("liquid", {}).get("samples", [])
            outcome = err.get("code", "passed")
            if outcome == "VERIFICATION_FAILED":
                outcome = result.get("verification", {}).get("reason", outcome)
            items.append(dict(attempt=row["attempt"], leg=leg, outcome=outcome,
                              clock=_timing(folder/f"video-{leg}"), post=task["obstacle"]["size_m"],
                              cup=task.get("cup"), target=task["request"].get("to"),
                              start=task["start_step"], hz=60*task.get("substeps", 1), frames=frames, water=water,
                              video=link(folder/f"video-{leg}"/"recording.mp4"), image=link(folder/f"after-{leg}.png")
                              or link(folder/f"before-{leg}.png"), receipt=link(path), model=link(folder/"model.json")))
    # 把说明作为 JSON 数据插入，转义 HTML 的起始符号。标题和模型文字只通过 textContent 显示。
    # 离线页面不嵌入客户端身份或 SSH 目标。
    shared = {k: meta[k] for k in ("id", "build", "display", "release", "policy")}
    data = json.dumps(dict(meta=shared, report=report, items=items), ensure_ascii=False, allow_nan=False,
                      separators=(",", ":")).replace("<", "\\u003c")
    return Path(__file__).with_name("replay.html").read_text("utf-8").replace("__SIMCTL_DATA__", data).encode("utf-8")
