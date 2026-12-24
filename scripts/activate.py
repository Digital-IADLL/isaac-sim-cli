"""仅由部署脚本在目标机运行。解压固定依赖，最后发布版本指针。"""

import base64
import hashlib
import json
import os
from pathlib import Path
import sys
import zipfile


def replace_bytes(path, value):
    temp = path.with_suffix(".new")
    temp.write_bytes(value)
    os.replace(temp, path)


def main():
    scripts = Path(__file__).resolve().parent
    release = scripts.parent
    home = release.parents[1]
    if home != Path(r"C:\SimCtl") or release.parent.name != "releases" or not (home / ".simctl-v1").is_file():
        raise SystemExit("拒绝在未知目录部署")
    packages = json.loads((scripts / "windows.lock.json").read_text("utf-8"))
    dest = home / "solver"
    if "--solver" in sys.argv:
        subset = {k: spec for k, spec in packages.items() if spec["role"] == "solver"}
        stamp = hashlib.sha256(json.dumps(subset, sort_keys=True).encode()).hexdigest()
        if not dest.exists():
            pending = home / ("solver-" + os.urandom(6).hex())
            pending.mkdir()
            for spec in subset.values():
                path = home / "packages" / spec["url"].split("/")[-1]
                with path.open("rb") as f:
                    if hashlib.file_digest(f, "sha256").hexdigest() != spec["sha256"]:
                        raise SystemExit(f"wheel 校验失败 {path.name}")
                with zipfile.ZipFile(path) as z:
                    if any(not (pending / n).resolve().is_relative_to(pending) for n in z.namelist()):
                        raise SystemExit("拒绝越界解压")
                    z.extractall(pending)
            (pending / "installed.sha256").write_text(stamp, encoding="ascii")
            pending.rename(dest)
        if (dest / "installed.sha256").read_text("ascii") != stamp:
            raise SystemExit("求解器锁文件已变，请使用新安装根目录或先归档旧依赖")
    # 与服务共用同一把跨进程锁，防止把仍在运行的宿主换成另一版转发入口。
    import msvcrt
    from contextlib import closing

    sys.path.insert(0, str(release))
    from simhost.instance import Instance
    token = next((a.split("=", 1)[1] for a in sys.argv if a.startswith("--root-token=")), None)
    if token:
        from scripts.preflight import root_token
        from simhost.instance import require_build
        root = Path(base64.b64decode(token, validate=True).decode("utf-8"))
        if root_token(str(root)) != token or not (root/"kit"/"kit.exe").is_file():
            raise SystemExit("安装目录校验失败")
        profile = require_build((root/"VERSION").read_text("utf-8-sig").strip())
        if not any((root/"apps"/name).is_file() for name in (profile.full, profile.state)):
            raise SystemExit("安装目录缺少必要的体验文件")
    if "--franka" in sys.argv:
        from scripts.assets import verify
        print("Panda asset manifest", verify(home, install=True))
    with closing((home / "state" / "service.lock").open("a+b")) as lock:
        lock.seek(0)
        try:
            msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
        except OSError:
            raise SystemExit("请先关闭演示实例并停止 SimCtl 服务，当前版本未切换") from None
        if Instance.recover() is not None:
            raise SystemExit("原受管实例仍在运行，当前版本未切换")
        if token:
            replace_bytes(home / "isaac-root.txt", str(root).encode("utf-8"))
        replace_bytes(home / "entry.py", (scripts / "entry.py").read_bytes())
        replace_bytes(home / "current.txt", release.name.encode("ascii"))
    print("Activated", release.name)


if __name__ == "__main__":
    main()
