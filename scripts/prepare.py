"""下载固定版本的 Windows 运行时。只解压到项目缓存，不改变系统 Python 或 PATH。"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile
from urllib.parse import urlsplit
import zipfile


ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT / ".runtime"
PACKAGES = json.loads(Path(__file__).with_name("windows.lock.json").read_text("utf-8"))


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def fetch(spec):
    """损坏的缓存不能被安装。下载失败时只丢弃本次临时文件。"""
    parsed = urlsplit(spec["url"])
    if parsed.scheme != "https" or parsed.hostname not in {"www.python.org", "files.pythonhosted.org"}:
        raise ValueError("依赖来源不在允许范围内")
    output = CACHE / "downloads" / Path(parsed.path).name
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.is_file() and digest(output) == spec["sha256"]:
        return output

    print(f"正在校验下载 {output.name}", flush=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        part = Path(tmp) / output.name
        subprocess.run(
            ["curl.exe", "-fsSL", "--retry", "2", "--proto", "=https",
             "--proto-redir", "=https", "--connect-timeout", "10", "--max-time", "180",
             "-o", str(part), spec["url"]], check=True,
        )
        if digest(part) != spec["sha256"]:
            raise RuntimeError(f"{output.name} 的 SHA-256 不匹配，未安装")
        os.replace(part, output)
    return output


def expand(archive, destination):
    """这些固定 wheel 都使用包根目录布局，不运行下载包内的安装脚本。"""
    root = destination.resolve()
    with zipfile.ZipFile(archive) as z:
        for member in z.infolist():
            name = member.filename
            if "\\" in name or ":" in name or ".." in Path(name).parts or not (root / name).resolve().is_relative_to(root):
                raise ValueError(f"压缩包越界路径 {name}")
            if ".data/platlib/" in name or ".data/purelib/" in name:
                raise ValueError("需要 wheel 重定位，不能直接展开")
        z.extractall(root)


def prepare(role):
    """运行时和求解器各自使用独立目录。使用临时目录，成功后一次切换。"""
    subset = {k: spec for k, spec in PACKAGES.items() if spec["role"] == role}
    dest = CACHE / {"runtime": "python", "video": "video", "solver": "solver"}[role]
    stamp = hashlib.sha256(json.dumps(subset, sort_keys=True).encode()).hexdigest()
    marker = dest / "installed.sha256"
    if marker.is_file() and marker.read_text("ascii") == stamp:
        print(f"已准备 {role}", flush=True)
        return dest
    if dest.exists():
        raise RuntimeError(f"{dest} 中有其他运行时，先将旧目录归档")
    CACHE.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=CACHE) as tmp:
        tree = Path(tmp) / "stage"
        tree.mkdir()
        for name, spec in subset.items():
            expand(fetch(spec), tree)
        if role == "video":
            binary, = (tree / "imageio_ffmpeg" / "binaries").glob("*.exe")
            binary.rename(tree / "ffmpeg.exe")
        (tree / marker.name).write_text(stamp, "ascii")
        tree.rename(dest)
    print(f"已准备 {role} → {dest}", flush=True)
    return dest


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="准备独立的 Windows x64 运行时与可选依赖")
    parser.add_argument("roles", nargs="+", choices=("runtime", "solver", "video"))
    for role in parser.parse_args().roles:
        prepare(role)
