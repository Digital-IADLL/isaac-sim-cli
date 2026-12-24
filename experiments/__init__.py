"""以声明的任务、预算和独立验收驱动多次物理试验。"""

import hashlib
from pathlib import Path


def workflow_id():
    """按模块与回放模板内容标识实验版本。只读取本包，忽略日志、字节码和换行风格。"""
    base = Path(__file__).resolve().parent
    result = hashlib.sha256()
    for p in sorted((*base.glob("*.py"), base/"replay.html")):
        result.update(p.name.encode("utf-8")+b"\0")
        result.update(p.read_text(encoding="utf-8").encode("utf-8")+b"\0")
    return result.hexdigest()


WORKFLOW_ID = workflow_id()
