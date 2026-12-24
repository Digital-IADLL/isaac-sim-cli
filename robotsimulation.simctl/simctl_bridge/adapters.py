"""桥接工厂只导入已审核的构建实现。场景路由不取用户输入的 Python 路径。"""

from simctl.compat import RC22
from simctl.protocol import Fault


def create(adapter, scene):
    if adapter != RC22.adapter:
        raise Fault("UNVERIFIED_BUILD", "扩展缺少该构建的桥接实现")
    if scene == "drop":
        from .adapter63 import Adapter
        return Adapter()
    if scene == "franka":
        from .franka63 import FrankaAdapter
        return FrankaAdapter()
    if scene == "pick":
        from .pick63 import PickAdapter
        return PickAdapter()
    if scene == "tea":
        from .tea63 import TeaAdapter
        return TeaAdapter()
    if scene == "pour":
        from .liquid63 import PourAdapter
        return PourAdapter()
    raise Fault("WRONG_SCENE", "没有对应的受管场景")
