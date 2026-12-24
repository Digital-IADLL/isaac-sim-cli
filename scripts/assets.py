"""只在远端准备已核对的 Panda 默认 USD 分层。第三方资产不进入项目或发行包。"""

from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import subprocess
import uuid


LOCK = Path(__file__).with_name("franka.lock.json")


def verify(root, install=False):
    """逐文件核对摘要。默认只检查，用户显式部署时才补齐缺失的依赖。"""
    manifest = json.loads(LOCK.read_text(encoding="utf-8"))
    folder = root / "assets" / "franka63"
    origin = manifest["origin"]
    if not origin.startswith("https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.3/"):
        raise ValueError("资产地址不在已核对的 NVIDIA 目录")
    if not folder.resolve().is_relative_to(root.resolve()):
        raise ValueError("资产目录指向外部")

    def match(path, spec):
        if not path.is_file() or path.stat().st_size != spec["size"]:
            return False
        with path.open("rb") as f:
            return hashlib.file_digest(f, "sha256").hexdigest() == spec["sha256"]

    def check(item):
        name, spec = item
        dest = folder / name
        if not dest.resolve().is_relative_to(folder.resolve()):
            raise ValueError("资产路径越界")
        if match(dest, spec):
            return
        if dest.exists() or not install:
            raise ValueError("资产缺失或已改变 " + name)
        dest.parent.mkdir(parents=True, exist_ok=True)
        # Windows 便携 Python 的私有临时目录会给文件设置独立 ACL。硬链接会保留该 ACL，
        # 导致 SSH 安装成功而同一用户的普通桌面进程无法读取。直接在受保护的目标父目录创建，
        # 继承其既有访问控制，校验通过后再以不覆盖既有文件的方式发布。
        pending = dest.parent / (".download-" + uuid.uuid4().hex)
        with pending.open("xb"):
            pass
        try:
            subprocess.run(["curl.exe", "-fsS", "--connect-timeout", "10", "--max-time", "110",
                            "--proto", "=https", "--retry", "2", "-o", str(pending), origin + "/" + name],
                           timeout=350, check=True, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            if not match(pending, spec):
                raise ValueError("资产摘要不匹配 " + name)
            os.link(pending, dest)
        finally:
            pending.unlink(missing_ok=True)

    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(check, manifest["files"].items()))
    return hashlib.sha256(LOCK.read_bytes()).hexdigest()
