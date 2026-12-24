"""受控主机的固定入口。二进制只在本机登录用户可写的安装根目录加载。"""

from pathlib import Path
import os
import re
import sys


def main():
    home = Path(__file__).resolve().parent
    release_id = (home / "current.txt").read_text("ascii").strip()
    if not re.fullmatch(r"[0-9a-f]{16}", release_id):
        raise RuntimeError("发布版本指针无效")
    release = home / "releases" / release_id
    sys.path.insert(0, str(release))
    os.environ["SIMCTL_HOST_DIR"] = str(home)
    os.environ["SIMCTL_RELEASE"] = release_id
    if sys.argv[1:] in (["serve"], ["serve-headless"]):
        os.environ["SIMCTL_HOST_MODE"] = "headless" if sys.argv[1] == "serve-headless" else "desktop"
        from simhost.service import serve
        if not serve():
            raise SystemExit(3)
    elif sys.argv[1:] in (["relay"], ["start"]):
        from simhost.relay import main as relay
        relay(sys.argv[1])
    else:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
