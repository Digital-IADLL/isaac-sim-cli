"""仅在这里处理目标构建的 USD、刚体和时间线 API。其他模块只消费普通数值。"""

import asyncio
import os
from pathlib import Path
import sys

import omni.physics.core
import omni.physics.tensors
from isaacsim.core.simulation_manager import SimulationManager as SM
import omni.kit.app
import omni.kit.renderer_capture
import omni.appwindow
from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
from omni.kit.viewport.utility.camera_state import ViewportCameraState
import omni.timeline
import omni.usd
from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics

from simctl.compat import RC22
from simctl.protocol import Fault


BASE = "/World/SimCtl"
CUBE = BASE + "/OrangeCube"
FLOOR = BASE + "/Platform"


def _vec(row):
    return [round(float(x), 8) for x in row]


class Adapter:
    scene = "drop"
    eye, target = (3.6, -5.0, 3.05), (0, 0, 0.97)

    def __init__(self):
        self.app = omni.kit.app.get_app()
        self.context = omni.usd.get_context()
        self.timeline = omni.timeline.get_timeline_interface()
        self.stage = None
        self.body = self.reader = None
        self.viewport = None
        self.display = os.environ.get("SIMCTL_DISPLAY", "desktop")
        self.build = (Path(sys.executable).resolve().parents[1] / "VERSION").read_text("utf-8-sig").strip()
        self.engine = str(SM.get_active_physics_engine())

    async def frames(self, n=1):
        for _ in range(n):
            await self.app.next_update_async()

    async def initialize(self, progress):
        if self.build != RC22.build:
            raise Fault("UNVERIFIED_BUILD", "运行时版本与受测版本不匹配")
        for i in range(3600 if self.display == "state" else 25000):
            await self.frames()
            if i % 30 == 0:
                progress("waiting_for_viewport")
            # Python 体验可能没有默认舞台。只在此专用进程尚无舞台时创建空白层。
            if self.display == "state" and i == 90 and not self.context.get_stage():
                await asyncio.wait_for(self.context.new_stage_async(), timeout=15)
            # 无桌面时优先取离屏视口。若构建没有创建渲染产品，保留场景和数值能力。
            if (self.app.is_app_ready() and self.context.get_stage()
                    and (get_active_viewport() or (self.display != "desktop" and i >= 90))):
                break
        else:
            raise Fault("VIEWPORT_TIMEOUT", "视口长时间未就绪")
        await self.frames(8)
        self.stage = self.context.get_stage()
        self.viewport = get_active_viewport() if self.display != "state" else None
        self.engine = str(SM.get_active_physics_engine())
        if self.engine != RC22.engine:
            raise Fault("BACKEND_UNVERIFIED", "当前版本仅验证 PhysX")
        if (not self.stage or not self.timeline.is_stopped() or not self.stage.GetRootLayer().anonymous
                or self.stage.GetPrimAtPath(BASE)
                or any(p.IsA(UsdPhysics.Scene) or p.HasAPI(UsdPhysics.RigidBodyAPI) for p in self.stage.Traverse())):
            raise Fault("NONEMPTY_STAGE", "仅允许在专用空白场景创建测试物体")
        progress("creating_" + self.scene + "_scene")
        self._create()
        await self.frames(6)
        if self.viewport and self.display == "headless":
            progress("probing_offscreen_viewport")
            self.viewport.updates_enabled = True
            for _ in range(240):
                if self.viewport.frame_info.get("viewport_handle") is not None:
                    break
                await self.frames()
            else:
                self.viewport = None
        if self.viewport:
            camera = ViewportCameraState(viewport=self.viewport)
            camera.set_position_world(Gf.Vec3d(*self.eye), True)
            camera.set_target_world(Gf.Vec3d(*self.target), True)
            await self.frames(12)
            if self.display == "headless":
                # 仅出现 API 对象无法证明有图像，先实际抓一帧再宣布离屏能力。
                try:
                    from .video import snapshot
                    await snapshot(self.viewport)
                except Exception:
                    self.viewport = None
        await self.prepare()
        manager = self.app.get_extension_manager()
        self.extensions = {name: manager.get_enabled_extension_id(name) for name in (
            "isaacsim.core.simulation_manager", "omni.physx", "omni.physics.tensors",
            "omni.kit.viewport.utility", "omni.kit.renderer.capture",
            "isaacsim.robot_motion.cumotion", "isaacsim.robot_motion.experimental.motion_generation")}
        self.static_baseline = self.scene_limits()

    async def prepare(self):
        """允许各测试场景在对外就绪前建立观测接口，方块场景保留物理步 0。"""

    def _world(self):
        stage = self.stage
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        stage.SetTimeCodesPerSecond(60)
        if not stage.GetPrimAtPath("/World"):
            stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
        UsdGeom.Xform.Define(stage, BASE)
        physics = UsdPhysics.Scene.Define(stage, BASE + "/Physics")
        physics.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, 0, -1))
        physics.CreateGravityMagnitudeAttr().Set(9.81)
        PhysxSchema.PhysxSceneAPI.Apply(physics.GetPrim()).CreateTimeStepsPerSecondAttr().Set(60)

    def _create(self):
        """制作可复现实验。地面顶面 z=0，边长 0.4 米的刚体落稳时中心应在 0.2 米。"""
        self._world()
        stage = self.stage
        slab = UsdGeom.Cube.Define(stage, FLOOR)
        slab.CreateSizeAttr(1.0)
        self.position = slab.AddTranslateOp()
        self.position.Set(Gf.Vec3d(0, 0, -0.06))
        slab.AddScaleOp().Set(Gf.Vec3f(4.0, 3.2, 0.12))
        slab.CreateDisplayColorAttr([Gf.Vec3f(0.08, 0.21, 0.32)])
        UsdPhysics.CollisionAPI.Apply(slab.GetPrim())

        cube = UsdGeom.Cube.Define(stage, CUBE)
        cube.CreateSizeAttr(0.4)
        cube.AddTranslateOp().Set(Gf.Vec3d(0, 0, 2))
        cube.CreateDisplayColorAttr([Gf.Vec3f(1, 0.21, 0.025)])
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
        UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr().Set(1.0)

        self._lights()

    def _lights(self):
        stage = self.stage
        light = UsdLux.DistantLight.Define(stage, BASE + "/KeyLight")
        light.CreateIntensityAttr(2250.0)
        light.AddRotateXYZOp().Set(Gf.Vec3f(32, -25, 20))
        dome = UsdLux.DomeLight.Define(stage, BASE + "/SkyLight")
        dome.CreateIntensityAttr(340.0)
        dome.CreateColorAttr(Gf.Vec3f(0.84, 0.91, 1.0))

    def _paths(self):
        return tuple(str(p.GetPath()) for p in self.stage.Traverse())

    def owned(self):
        return (self.context.get_stage() == self.stage and self.stage.GetRootLayer().anonymous
                and self.stage.GetPrimAtPath(CUBE).IsValid() and self.stage.GetPrimAtPath(FLOOR).IsValid())

    def can_close(self):
        return self.owned() and self.scene_limits() == self.static_baseline

    def scene_limits(self):
        """宽度、重力和碰撞属性属于演示前提。用户编辑后不能继续声称原验收有效。"""
        scene = UsdPhysics.Scene.Get(self.stage, BASE + "/Physics")
        floor = UsdGeom.Cube.Get(self.stage, FLOOR)
        cube = UsdGeom.Cube.Get(self.stage, CUBE)
        if not scene or not floor or not cube:
            return None
        return (self._paths(), UsdGeom.GetStageUpAxis(self.stage), UsdGeom.GetStageMetersPerUnit(self.stage),
                tuple(scene.GetGravityDirectionAttr().Get()), scene.GetGravityMagnitudeAttr().Get(),
                PhysxSchema.PhysxSceneAPI(scene.GetPrim()).GetTimeStepsPerSecondAttr().Get(),
                cube.GetSizeAttr().Get(), floor.GetSizeAttr().Get(),
                tuple(floor.GetPrim().GetAttribute("xformOp:scale").Get()),
                UsdPhysics.RigidBodyAPI(cube.GetPrim()).GetRigidBodyEnabledAttr().Get(),
                UsdPhysics.MassAPI(cube.GetPrim()).GetMassAttr().Get(),
                UsdPhysics.CollisionAPI(cube.GetPrim()).GetCollisionEnabledAttr().Get(),
                UsdPhysics.CollisionAPI(floor.GetPrim()).GetCollisionEnabledAttr().Get())

    def platform(self):
        prim = self.stage.GetPrimAtPath(FLOOR)
        transform = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)
        return _vec(transform.ExtractTranslation())

    def move(self, x):
        if not self.timeline.is_stopped():
            raise Fault("RESET_REQUIRED", "移动测试平台前请先复位")
        self.position.Set(Gf.Vec3d(x, 0, -0.06))

    def status(self):
        if self.timeline.is_stopped():
            return "stopped"
        return "playing" if self.timeline.is_playing() else "paused"

    def step_number(self):
        return int(SM.get_num_physics_steps())

    def sample(self, epoch):
        """播放与暂停时优先读取物理引擎，停止后读取 USD 初始姿态。"""
        if not self.owned():
            raise Fault("SCENE_CHANGED", "已切换或删除受管场景，暂停控制")
        state = self.status()
        if state == "stopped":
            self.body = self.reader = None
            cube = UsdGeom.Xformable(self.stage.GetPrimAtPath(CUBE))
            pos = _vec(cube.ComputeLocalToWorldTransform(0).ExtractTranslation())
            velocity = [0.0, 0.0, 0.0]
        else:
            if self.body is None:
                # 交互式场景的张量视图在首个物理步完成后建立，停止后必须重建。
                self.reader = omni.physics.tensors.create_simulation_view(
                    "numpy", stage_id=self.context.get_stage_id(), backend="physx")
                self.reader.set_subspace_roots("/")
                self.body = self.reader.create_rigid_body_view(CUBE)
                if self.body.count != 1:
                    self.body = None
                    raise Fault("BODY_UNAVAILABLE", "找不到唯一的测试刚体")
            pos = _vec(self.body.get_transforms()[0, :3])
            velocity = _vec(self.body.get_velocities()[0, :3])
        return {"epoch": epoch, "physics_step": self.step_number(),
                "sim_time_s": round(float(SM.get_simulation_time()), 9), "timeline": state,
                "z_m": pos[2], "vz_m_s": velocity[2],
                "objects": [{"path": CUBE, "type": "rigid", "position_m": pos,
                             "velocity_m_s": velocity, "edge_m": 0.4},
                            {"path": FLOOR, "type": "static", "position_m": self.platform(),
                             "dimensions_m": [4.0, 3.2, 0.12]}]}

    def play(self):
        # rc.22 默认的播放回调会用两个非零时间步预热。受管 PhysX 演示在同一次
        # 事件提交里只初始化场景，随后按请求推进，不能直接从观测计数中扣除两步。
        cold = self.timeline.is_stopped()
        enabled = SM.get_default_callback_status()["warm_start"]
        if enabled:
            SM.enable_default_callbacks(enable_warm_start=False)
        try:
            self.timeline.play()
            self.timeline.commit()
            if cold:
                stage_update = omni.physics.core.get_physics_stage_update_interface()
                stage_update.force_load_physics_from_usd()
                stage_update.start_simulation()
        finally:
            if enabled:
                SM.enable_default_callbacks(enable_warm_start=True)

    def pause(self):
        if self.timeline.is_playing():
            self.timeline.pause()
            self.timeline.commit()

    def reset(self):
        self.body = self.reader = None
        self.timeline.stop()
        self.timeline.commit()

    def exact(self, steps):
        """同一主线程更新内完成手动步进和暂停，避免渲染循环额外多推进一帧。"""
        if self.timeline.is_playing():
            raise Fault("BUSY", "请先暂停连续播放")
        try:
            self.play()
            SM.step(steps=steps, update_fabric=SM.is_fabric_enabled())
        finally:
            self.pause()

    async def capture(self, path, window=False):
        if not self.owned() or not self.viewport:
            raise Fault("NO_VIEWPORT", "测试视口不可用")
        if window and self.display != "desktop":
            raise Fault("NO_WINDOW", "无窗口模式不能请求 Kit 窗口")
        if window:
            # 只接触当前 Kit 的主交换链，不枚举其他应用，也不读取整个远端桌面。
            main = omni.appwindow.get_default_app_window()
            if not main:
                raise Fault("NO_WINDOW", "没有可用的 Kit 主窗口")
            renderer = omni.kit.renderer_capture.acquire_renderer_capture_interface()
            renderer.capture_next_frame_swapchain(path.as_posix(), main)
            await self.frames(2)
            renderer.wait_async_capture(main)
        else:
            capture = capture_viewport_to_file(self.viewport, file_path=path.as_posix())
            await asyncio.wait_for(capture.wait_for_result(completion_frames=0), timeout=8)
        for _ in range(40):
            if path.is_file() and path.stat().st_size > 100:
                return
            await self.frames()
        raise Fault("CAPTURE_FAILED", "未收到完整的视口图像")

    def close(self):
        # 只允许关闭显式启动的临时实例，用户已切换场景的窗口保持不动。
        if not self.can_close():
            raise Fault("UNSAVED_CHANGES", "已出现其他场景内容，请手动处理该窗口")
        import carb.settings
        carb.settings.get_settings().set_bool("/app/file/ignoreUnsavedOnExit", True)
        self.app.post_quit()
