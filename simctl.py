"""Windows 便携 Python 使用隔离模式。只添加已知的项目根目录，不加载当前工作目录。"""

from pathlib import Path
import sys

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from simctl.cli import main
    raise SystemExit(main())
