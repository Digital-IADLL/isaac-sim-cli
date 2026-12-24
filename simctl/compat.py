"""已完成验收的远端构建。CLI、部署检查和 Kit 启动使用同一份版本表。"""

from dataclasses import dataclass


@dataclass(frozen=True)
class Profile:
    build: str
    adapter: str
    full: str
    state: str
    engine: str

    def experience(self, display):
        return self.state if display == "state" else self.full


# 用精确构建号选择配套实现。新增一行之前，需要在桥接工厂实现相应 API，并重跑兼容性验收。
RC22 = Profile("6.3.0-rc.22+release.62219.24a273b0.gl", "physx-6.3-rc22",
               "isaacsim.exp.full.kit", "isaacsim.exp.base.python.kit", "physx")
PROFILES = (RC22,)


def profile_for(build):
    """未知构建只展示诊断。不得按版本前缀猜测控制 API 兼容。"""
    return next((p for p in PROFILES if p.build == build), None)
