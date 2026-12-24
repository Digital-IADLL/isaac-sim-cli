"""只管理由本服务创建、带随机启动标识和独立用户配置的 Kit 进程。"""

import os
from pathlib import Path
import subprocess
import time

from simctl.compat import PROFILES, RC22, profile_for
from simctl.protocol import BUILD, Fault, decode, encode, new_id
from .ipc import HOME, STATE


RELEASE = Path(__file__).resolve().parents[1]
SESSION = STATE / "managed.json"


def install_dir():
    config = HOME / "isaac-root.txt"
    return Path(config.read_text("utf-8-sig").strip()) if config.exists() else Path(r"C:\isaacsim")


def build_id():
    try:
        return (install_dir() / "VERSION").read_text("utf-8-sig").strip()
    except OSError:
        return None


def require_build(build):
    profile = profile_for(build)
    if profile is None:
        raise Fault("UNVERIFIED_BUILD", "该构建尚未通过适配验证，拒绝写操作", found=build, expected=BUILD,
                    supported=[p.build for p in PROFILES])
    return profile


def host_mode():
    return os.environ.get("SIMCTL_HOST_MODE", "desktop")


def diagnostics():
    """宿主状态与实际的扩展握手分开，发现 kit.exe 不能当作场景已就绪。"""
    root = install_dir()
    version = build_id()
    profile = profile_for(version)
    names = profile or RC22
    return {"build": version, "supported": profile is not None, "adapter": profile.adapter if profile else None,
            "kit_executable": (root / "kit" / "kit.exe").is_file(),
            "experience": (root / "apps" / names.full).is_file(),
            "state_experience": (root / "apps" / names.state).is_file(),
            "franka_present": (HOME / "assets" / "franka63" / "franka.usda").is_file(),
            "solver_installed": all((HOME / "solver" / file).is_file() for file in
                                    ("installed.sha256", "osqp/__init__.py", "scipy/optimize/__init__.py", "numpy/__init__.py")),
            "release": os.environ.get("SIMCTL_RELEASE")}


def alive(pid):
    if os.name != "nt":
        return False
    # 只向 Windows 查询存活状态。PID 被复用时仍不发送动作，必须有额外的实例握手。
    import ctypes
    from ctypes import wintypes

    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel.OpenProcess.restype = wintypes.HANDLE
    kernel.OpenProcess.argtypes = (wintypes.DWORD, wintypes.BOOL, wintypes.DWORD)
    handle = kernel.OpenProcess(0x00100000, False, pid)
    if not handle:
        return False
    try:
        return kernel.WaitForSingleObject(wintypes.HANDLE(handle), 0) == 258
    finally:
        kernel.CloseHandle(wintypes.HANDLE(handle))


class Instance:
    def __init__(self, info, process=None):
        self.info, self.process = info, process
        self.id = info["instance_id"]
        self.pid = info["pid"]
        self.view = {}
        self.beat = 0.0
        self.last_frame = None
        self.closing = False
        self.link = None

    @classmethod
    def recover(cls):
        """服务重启后等待原扩展重新握手。不会按窗口标题接管用户打开的窗口。"""
        if not SESSION.is_file():
            return None
        info = decode(SESSION.read_bytes())
        return cls(info) if alive(info["pid"]) else None

    @classmethod
    def start(cls, scene="drop", display="desktop"):
        if display not in ("desktop", "headless", "state") or (host_mode() == "headless" and display == "desktop"):
            raise Fault("NO_DESKTOP", "当前宿主无登录桌面，请显式指定 --headless 或 --state-only")
        profile_info = require_build(build_id())
        asset = ""
        if scene in {"franka", "pick", "tea", "pour"}:
            from scripts.assets import verify
            try:
                asset = verify(HOME)
            except (OSError, ValueError) as exc:
                raise Fault("ASSETS_UNVERIFIED", "Panda 资产未核对，请运行部署脚本并指定 --franka",
                            detail=str(exc)[:200]) from exc
        install = install_dir()
        kit = install / "kit" / "kit.exe"
        # Full 在非交互会话实测可输出离屏视口。纯数值模式用同一安装的 Python 体验，
        # 避免 Full 的启动扩展持续等待图像句柄。
        app = install / "apps" / profile_info.experience(display)
        if not kit.is_file() or not app.is_file():
            raise Fault("MISSING_KIT", "找不到当前显示方式需要的 Isaac Sim 体验或 Kit 启动程序")
        iid = new_id()
        info = {"instance_id": iid, "session_id": new_id(), "secret": new_id() + new_id(),
                "created": time.time(), "release": os.environ["SIMCTL_RELEASE"], "scene": scene, "display": display}
        profile = HOME / ("profile" if display == "desktop" else "profile-offscreen")
        profile.mkdir(exist_ok=True)
        work = STATE / iid
        work.mkdir()
        env = dict(os.environ)
        env.update(SIMCTL_SCENE=scene, SIMCTL_DISPLAY=display, SIMCTL_ADAPTER=profile_info.adapter,
                   SIMCTL_ASSET_SHA256=asset, SIMCTL_INSTANCE=iid, SIMCTL_WORKER_KEY=info["secret"],
                   SIMCTL_PACKAGE=str(RELEASE), OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA="1")
        # 只影响受管测试实例。使用原安装包，独立 profile 不改动用户原来的窗口或首选项。
        flags = [str(kit), str(app), "--portable-root", str(profile),
                 "--ext-path", str(RELEASE / "robotsimulation.simctl"), "--enable", "robotsimulation.simctl",
                 "--/app/window/title=IsaacSim-SimCtl", "--/app/window/width=1440",
                 "--/app/window/height=900", "--/app/runLoops/main/rateLimitEnabled=true",
                 "--/app/runLoops/main/rateLimitFrequency=60", "--/app/player/useFixedTimeStepping=true",
                 "--/exts/isaacsim.physics.newton/auto_switch_on_startup=false",
                 "--/exts/isaacsim.core.simulation_manager/default_engine=physx",
                 # 受管实例只用本机 IPC 和 SSH。Full 自带的 HTTP 扩展默认会在所有接口选端口，
                 # 按该扩展自带测试配置关闭两种传输，限制主机名仅作附加保护，不动全局配置。
                 "--/exts/omni.services.transport.server.http/http/enabled=false",
                 "--/exts/omni.services.transport.server.http/https/enabled=false",
                 "--/exts/omni.services.transport.server.http/host=127.0.0.1",
                 "--/structuredLog/enable=false", "--/telemetry/enableAnonymousData=false",
                 "--/telemetry/enableAnonymousAppName=false", "--/app/extensions/excluded/0=omni.kit.telemetry"]
        if display != "desktop":
            # 保持原生窗口关闭，离屏显示依赖 Kit 本地渲染，不启用公网或 WebRTC 端口。
            flags.append("--no-window")
            if display == "state":
                flags.append("--/app/window/hideUi=true")
        with (work / "kit.log").open("wb") as log:
            # 只启动用户需要观察的 Kit 窗口，避免命令提示符窗口。
            proc = subprocess.Popen(flags, cwd=install, env=env, stdin=subprocess.DEVNULL,
                                    stdout=log, stderr=log, creationflags=subprocess.CREATE_NO_WINDOW)
        info["pid"] = proc.pid
        tmp = SESSION.with_suffix(".tmp")
        tmp.write_bytes(encode(info))
        tmp.replace(SESSION)
        return cls(info, proc)

    def is_alive(self):
        return self.process.poll() is None if self.process is not None else alive(self.pid)

    def status(self, now):
        if not self.is_alive():
            return "exited"
        if self.closing:
            return "closing"
        if not self.beat:
            return "starting" if time.time() - self.info["created"] < 300 else "bridge_missing"
        if self.link is None or now - self.beat > 5:
            return "disconnected"
        return self.view.get("state", "loading")

    def accepts(self, hello):
        return (self.is_alive() and hello.get("instance_id") == self.id
                and hello.get("pid") == self.pid and hello.get("secret") == self.info["secret"])
