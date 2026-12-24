"""实时接收最新 JPEG 和帧索引，可选本机 FFmpeg 录制为 MP4。"""

from contextlib import ExitStack
import hashlib
import os
import re
from pathlib import Path
import shutil
import subprocess
import time

from .protocol import Fault, decode, encode, new_id, numeric, success


def _publish(dest, data):
    """先写后换，智能体不会打开只写完一半的图像。读取者占用文件时允许跳过一帧。"""
    tmp = dest.with_name("." + dest.name + ".part")
    tmp.write_bytes(data)
    try:
        tmp.replace(dest)
        return True
    except PermissionError:
        tmp.unlink(missing_ok=True)
        return False


def read_latest(directory, *, instance_id=None, after=-1, timeout=.5):
    """读取同一订阅的最新元数据与 JPEG。两个文件单独发布，用摘要确认配对，绝不混用新旧帧。

    Windows 替换文件时可能短暂拒绝打开。只在给定时限内重读本地文件，不重发远端命令。
    after 是最后已消费的远端序号。返回值与 Client.frames 迭代项一致。
    """
    if not numeric(timeout, 0, 10) or type(after) is not int or after < -1:
        raise Fault("BAD_ARGUMENT", "timeout 限 0–10 秒，after 为已消费帧序号或 -1")
    folder = Path(directory)
    end = time.monotonic() + timeout
    while True:
        try:
            entry = decode((folder / "latest.json").read_bytes())
            if instance_id is not None and entry.get("instance_id") != instance_id:
                raise Fault("WRONG_INSTANCE", "订阅目录不属于预期实例")
            if type(entry.get("sequence")) is not int or not entry.get("sha256"):
                raise Fault("BAD_FRAME", "帧序号或摘要缺失")
            if entry["sequence"] > after:
                frame = (folder / "latest.jpg").read_bytes()
                if len(frame) == entry.get("size") and hashlib.sha256(frame).hexdigest() == entry["sha256"]:
                    return entry, frame
        except (FileNotFoundError, PermissionError):
            pass
        left = end - time.monotonic()
        if left <= 0:
            raise Fault("NO_NEW_FRAME", "限时内没有可读取且通过摘要核对的新帧", after=after)
        time.sleep(min(.01, left))


def _ffmpeg():
    portable = Path(__file__).resolve().parents[1] / ".runtime" / "video" / "ffmpeg.exe"
    path = str(portable) if portable.is_file() else shutil.which("ffmpeg")
    if not path:
        raise Fault("FFMPEG_MISSING", "录制需要 FFmpeg，可先运行 scripts/prepare.py video 或仅取实时帧")
    return path


def video_timestamps(recording):
    """按原本的时间戳完整解码。变帧率视频不能用帧序号除以目标帧率，也不能作为精确物理时钟。"""
    try:
        run = subprocess.run([_ffmpeg(), "-nostdin", "-v", "info", "-xerror", "-protocol_whitelist", "file",
                              "-f", "mov", "-i", str(recording), "-map", "0:v:0", "-an",
                              "-vf", "showinfo=checksum=0", "-fps_mode", "passthrough", "-enc_time_base", "demux",
                              "-progress", "pipe:1", "-nostats", "-f", "null", "-"],
                             check=True, timeout=120, capture_output=True,
                             creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        counts = [int(v[6:]) for v in run.stdout.splitlines() if v.startswith(b"frame=")]
        times = [float(t) for t in re.findall(rb"\bpts_time:([0-9.eE+-]+)", run.stderr)]
        if (counts and times and counts[-1] == len(times) and b"progress=end" in run.stdout
                and all(a < b for a, b in zip(times, times[1:]))):
            return times
    except (ValueError, OSError, subprocess.SubprocessError) as exc:
        raise Fault("INVALID_VIDEO", "不能完整解码本次录像") from exc
    raise Fault("INVALID_VIDEO", "未取得完整的逐帧解码结果")


def count_recorded_frames(recording):
    return len(video_timestamps(recording))


def _frames(client, req, stop):
    """普通订阅只执行一次。长动作按同一实例和轮次续订，停机标志只影响本次订阅。"""
    rid = req["request_id"]
    while True:
        frames = client.frames(**req["args"], request_id=rid, guard=req["guard"])
        try:
            yield from frames
        finally:
            frames.close()
        if stop is None or stop.is_set():
            break
        rid = new_id()


def capture(client, req, directory, record=False, preview=False, *, stop=None, ready=None):
    """每次订阅独享一个新目录。断线后保留已接收的样本，停止订阅不停止仿真。"""
    args, rid = req["args"], req["request_id"]
    folder = Path(directory or (Path(".out") / rid)).resolve()
    encoder = _ffmpeg() if record else None
    if folder.exists():
        raise Fault("EXISTS", "请为本次视频订阅指定新目录", path=str(folder))
    folder.mkdir(parents=True)
    latest, metadata = folder / "latest.jpg", folder / "latest.json"
    recording = folder / "recording.mp4"
    index = folder / "frames.ndjson"
    preview_file = folder / "watch.html"
    if preview:
        # 本机页面只读取同目录发布的图像，不打开端口或加载外部资源。
        page = Path(__file__).with_name("watch.html")
        shutil.copyfile(page, preview_file)
    started = time.monotonic()
    count = replaced = skipped = 0
    first = arrived = None
    last_number = -1
    source = None
    with ExitStack() as stack:
        log = stack.enter_context(index.open("xb"))
        writer = None
        if record:
            # JPEG 采样间隔有抖动，以本机实际到达时刻写入可变时间戳。禁用重排，
            # 保证很短的录像在常用解码器里也能逐帧回读。
            errors = stack.enter_context((folder / "encoder.log").open("xb"))
            writer = stack.enter_context(subprocess.Popen(
                [encoder, "-nostdin", "-n", "-loglevel", "error", "-f", "mjpeg",
                 "-use_wallclock_as_timestamps", "1", "-probesize", "32", "-framerate", "60",
                 "-i", "pipe:0", "-an", "-fps_mode", "vfr", "-enc_time_base", "1:1000",
                 "-vf", "scale=trunc(iw/2)*2:trunc(ih/2)*2", "-pix_fmt", "yuv420p",
                 "-c:v", "libx264", "-bf", "0", "-preset", "veryfast", "-crf", "18",
                 "-movflags", "+faststart", str(recording)],
                stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=errors,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0)))
        frames = _frames(client, req, stop)
        stack.callback(frames.close)
        try:
            for meta, data in frames:
                now = time.monotonic()
                if source is None:
                    source = meta["instance_id"]
                if meta["instance_id"] != source or meta["sequence"] <= last_number:
                    raise Fault("BAD_FRAME", "订阅中出现了旧帧或不同实例")
                last_number = meta["sequence"]
                first = first or now
                arrived = now
                count += 1
                skipped += meta.get("skipped_local", 0)
                entry = dict(meta, received_ns=time.time_ns(), elapsed_s=round(now - started, 5),
                             sha256=hashlib.sha256(data).hexdigest(), index=count)
                line = encode(entry) + b"\n"
                log.write(line)
                log.flush()
                # 最新帧与其元数据分别原子替换。需要严格同步的场合使用 screenshot。
                if _publish(latest, data):
                    replaced += 1
                    _publish(metadata, line)
                    if preview:
                        # 文件预览不依赖本地 HTTP 服务。只生成固定格式的数字和实例短标识。
                        stamp = {"index": count, "at": entry["received_ns"] // 1_000_000,
                                 "epoch": int(meta["epoch"]), "seq": int(meta["sequence"]),
                                 "source": source[:10] if source.isalnum() else "unknown"}
                        _publish(folder / "frame.js", b"window.simctlFrame=" + encode(stamp) + b";")
                if preview and count == 1 and hasattr(os, "startfile"):
                    os.startfile(str(preview_file))
                if writer:
                    writer.stdin.write(data)
                if ready is not None:
                    ready.set()
                if stop is not None and stop.is_set():
                    break
        finally:
            if writer:
                writer.stdin.close()
                try:
                    writer.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    writer.kill()
                    writer.wait()
        if writer and writer.returncode:
            raise Fault("ENCODER_FAILED", "录制失败，请查看订阅目录中的 encoder.log")
    if not count or not replaced:
        raise Fault("NO_NEW_FRAME", "未发布任何可读画面")
    duration = arrived - first
    return success(rid, instance_id=source, frames=count, updates=replaced, skipped_local=skipped,
                   first_frame_wait_s=round(first - started, 3),
                   received_fps=round((count - 1) / duration, 2) if duration else None,
                   latest=str(latest), metadata=str(metadata), index=str(index),
                   recording=str(recording) if record else None, preview=str(preview_file) if preview else None)
