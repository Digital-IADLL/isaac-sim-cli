"""只追加的运行目录。动作发送前保存意图和编号，断线后只能找回同号结果，禁止猜测并重发。"""

from contextlib import contextmanager
import hashlib
import os
from pathlib import Path
import shutil
import time

from simctl.protocol import Fault, MAX_RESULT, decode, encode, new_id, valid_id


def write(path, value):
    """把完整文件一次发布为新名字。已有同名文件即使不完整也不覆盖。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name("."+new_id()+".part")
    try:
        with tmp.open("xb") as out:
            out.write(value if isinstance(value, bytes) else encode(value))
            out.flush()
            os.fsync(out.fileno())
        try:
            os.link(tmp, path)
        except FileExistsError as exc:
            raise Fault("EXISTS", "已有证据，请检查原尝试", file=path.name) from exc
    finally:
        tmp.unlink(missing_ok=True)


def load(path, limit=MAX_RESULT):
    with path.open("rb") as f:
        return decode(f.read(limit+1), limit)


def trial(root, i):
    if type(i) is not int or not 1 <= i <= 16:
        raise Fault("BAD_ARCHIVE", "轮次编号无效")
    return root/f"trial-{i:02d}"


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def _files(root):
    for p in sorted(root.rglob("*")):
        if p.is_symlink() or (hasattr(p, "is_junction") and p.is_junction()):
            raise Fault("BAD_ARCHIVE", "实验目录不接受符号链接或目录联接")
        if p.is_file() and p != root/"SHA256SUMS" and p != root/".writer":
            yield p


def inventory(root):
    return "".join(f"{digest(p)}  {p.relative_to(root).as_posix()}\n" for p in _files(root)).encode("utf-8")


def check_inventory(root):
    if (root/"SHA256SUMS").read_bytes() != inventory(root):
        raise Fault("CHANGED", "归档缺失、增加文件或摘要改变")


def require_space(root, video=False):
    free = shutil.disk_usage(root).free
    least = (1024 if video else 64)*1024**2
    if free < least:
        raise Fault("LOW_DISK", "剩余空间不足，保留已有记录并停止新增试验", free_bytes=free, required=least)


@contextmanager
def writer(root):
    """一个本机目录一次只允许一个编排者。进程意外结束后由操作系统自动释放锁。"""
    lock = root/".writer"
    with lock.open("a+b") as f:
        f.seek(0)
        try:
            if os.name == "nt":
                import msvcrt
                msvcrt.locking(f.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(f.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            raise Fault("RUN_BUSY", "该目录已有执行者，可另行查看或取消") from exc
        if (root/"SHA256SUMS").exists():
            raise Fault("SEALED", "已完成的运行禁止再写入")
        yield


def identity(client):
    return {"target": client.transport.target, "client_sha256": hashlib.sha256(client.client_id.encode()).hexdigest()}


def connect(root, client):
    record = load(root/"run.json")
    if (not valid_id(record.get("id")) or not valid_id(record.get("instance_id"))
            or record.get("owner") != identity(client)):
        raise Fault("WRONG_OWNER", "请使用同一 SSH 目标及控制方，不从归档读取连接命令")
    return record


UNCERTAIN = {"TRANSPORT_TIMEOUT", "SSH_FAILED", "ENTRY_FAILED", "RESULT_UNKNOWN", "CONNECTION_LOST",
             "BAD_RESPONSE", "WAIT_TIMEOUT", "SERVICE_OFFLINE", "NO_REQUEST", "INTERRUPTED"}


def lookup(client, rid, wait=0):
    """request.get 的查询回执与业务回执有不同编号。终态必须绑定原编号。"""
    reply = client.call("request.get", {"id": rid}, download=False, wait=wait)
    reply.pop("retrieved", None)
    if (reply.get("request_id") != rid or reply.get("result", {}).get("state") == "pending"
            or reply.get("error", {}).get("code") in UNCERTAIN):
        raise Fault("RESULT_UNKNOWN", "远端结果待核实，不会重复提交", operation_id=rid)
    return reply


def transact(client, path, op, args, guard, *, rid=None, wait=110):
    """包含歧义副作用的操作双写 intent 和 receipt。再次进入只取回旧请求。"""
    path = Path(path)
    receipt, pending = path.with_suffix(".json"), path.with_suffix(".intent.json")
    intent = dict(op=op, args=args, guard=guard)
    if pending.exists():
        old = load(pending)
        if any(old[k] != v for k, v in intent.items()) or rid and old["request_id"] != rid:
            raise Fault("INTENT_CONFLICT", "同一操作槽中已存在不同的请求")
        rid = old["request_id"]
        if receipt.exists():
            answer = load(receipt)
            if answer.get("request_id") != rid:
                raise Fault("BAD_ARCHIVE", "请求编号与归档不符")
            return answer
        answer = lookup(client, rid, wait)
    else:
        rid = rid or new_id()
        write(pending, dict(intent, request_id=rid, sent_ns=time.time_ns()))
        answer = client.call(op, args, guard=guard, request_id=rid, wait=wait, download=False)
        if (answer.get("request_id") != rid or answer.get("result", {}).get("state") == "pending"
                or answer.get("error", {}).get("code") in UNCERTAIN):
            answer = lookup(client, rid, 8)
    write(receipt, answer)
    return answer


def image_slot(root, receipt, meta, intent, answer):
    """只有登记的视口截图与动作终态可以补图。所有本机文件名来自固定槽位，不能由回执指定路径。"""
    op = intent["op"]
    if op not in ("screenshot", "robot.confirm"):
        return None
    before = op == "screenshot"
    names = {("frame" if before else "action")+f"-{n}.json": n for n in (1, 2, 3)}
    if receipt.name not in names or receipt.parent not in {trial(root, i) for i in range(1, 17)}:
        raise Fault("BAD_ARCHIVE", "观测请求不在受支持的轮次和动作段内")
    payload = answer.get("result", answer.get("error", {}).get("evidence", {}))
    image = payload.get("image")
    # 纯状态动作没有截图。停车过程中也可能只有时序数据，禁止用当前视口补拍。
    if not image:
        if before and answer.get("ok"):
            raise Fault("BAD_ARCHIVE", "截图回执缺少图像信息")
        return None
    guard = intent["guard"]
    if (not isinstance(image, dict) or image.get("artifact_id") != intent["request_id"]
            or answer["request_id"] != intent["request_id"] or image.get("source") != "viewport"
            or guard.get("study_id") != meta["id"] or guard.get("lease") != meta["lease"]
            or not guard.get("instance_id") == meta["instance_id"] == payload.get("instance_id")
            or not guard.get("epoch") == payload.get("epoch") == image.get("epoch")
            or payload.get("physics_step") != image.get("physics_step")
            or image.get("association") != "stable_pause_window"
            or (before and guard.get("physics_step") != image.get("physics_step"))):
        raise Fault("BAD_ARCHIVE", "图像与请求、实例、控制权或采样步不符")
    prefix = "before" if before else "after"
    return receipt.with_name(f"{prefix}-{names[receipt.name]}.png"), image


def recover(root, client):
    """找回原请求和其原始 PNG。回执与下载之间也可能断线，故有回执的槽位仍检查图像。"""
    meta = connect(root, client)
    found, missing, restored = [], [], []
    # 先检查整个目录，防止把原图写入链接或联接指向的另一个实验。
    slots = [p for p in _files(root) if p.name.endswith(".intent.json")]
    for path in slots:
        dest = path.with_name(path.name.removesuffix(".intent.json")+".json")
        original = load(path)
        rid = original["request_id"]
        known = dest.exists()
        if known:
            if original["op"] not in ("screenshot", "robot.confirm"):
                continue
            answer = load(dest)
        else:
            try:
                answer = lookup(client, rid)
            except Fault:
                missing.append(rid)
                continue
            write(dest, answer)
            found.append(rid)
        slot = image_slot(root, dest, meta, original, answer)
        if slot is None:
            continue
        picture, image = slot
        if picture.exists():
            if not picture.is_file() or digest(picture) != image["sha256"]:
                raise Fault("CHANGED", "已有同名图像与原始请求不一致，保留现场", file=picture.name)
            continue
        # 已有回执也要对照远端原记录。原图只能通过 artifact.get 取，严禁重发 screenshot 或 confirm。
        if known and lookup(client, rid) != answer:
            raise Fault("BAD_ARCHIVE", "本机回执与远端原请求不一致")
        client.fetch(image, picture)
        restored.append(picture.relative_to(root).as_posix())
    return {"recovered": found, "unknown": missing, "restored_images": restored}
