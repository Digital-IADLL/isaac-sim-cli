"""Isaac Sim 6.3 的 GPU 粒子适配。用真实 PhysX 水粒子，读数与渲染表面分开。"""

import base64
from collections import deque
import hashlib
import math
import zlib

import carb
import numpy as np
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics, UsdShade, Vt
from omni.physx.scripts import particleUtils, physicsUtils

from geometry.liquid import COUNT, FORMAT, SPACING, WATER, seed
from simctl.protocol import Fault
from .adapter63 import BASE, SM, _vec
from .tea63 import TeaAdapter
from .teaware63 import surface


def _water(stage):
    """液体留在世界坐标下，不能随壶刚性变换。流体与壶壁、杯壁由 GPU 碰撞接触。"""
    UsdGeom.Xform.Define(stage, WATER)
    path, inst = WATER+"/System", WATER+"/Particles"
    rest = SPACING/2
    system = particleUtils.add_physx_particle_system(
        stage, path, simulation_owner=Sdf.Path(BASE+"/Physics"), contact_offset=rest+.001, rest_offset=rest,
        particle_contact_offset=rest/.6, solid_rest_offset=rest, fluid_rest_offset=rest, enable_ccd=True,
        solver_position_iterations=8, max_neighborhood=96, max_velocity=3.)
    mat = surface(stage, WATER+"/Looks/Aqua", (.012, .245, .63), .12)
    particleUtils.add_pbd_particle_material(
        stage, str(mat.GetPath()), friction=.1, damping=0., cohesion=.01, viscosity=.0000017,
        surface_tension=.0074, density=1000., vorticity_confinement=0.)
    physicsUtils.add_physics_material_to_prim(stage, system.GetPrim(), mat.GetPath())
    UsdShade.MaterialBindingAPI.Apply(system.GetPrim()).Bind(mat)
    positions = [Gf.Vec3f(*p) for p in seed()]
    if len(positions) != COUNT:
        raise Fault("PARTICLE_COUNT", "初始化水粒子数量不符合历史规格")
    particleUtils.add_physx_particleset_pointinstancer(
        stage, Sdf.Path(inst), Vt.Vec3fArray(positions), Vt.Vec3fArray([Gf.Vec3f(0.)]*COUNT), Sdf.Path(path),
        self_collision=True, fluid=True, particle_group=0, particle_mass=0., density=1000.)
    prototype = UsdGeom.Sphere.Get(stage, inst+"/particlePrototype0")
    prototype.CreateRadiusAttr(rest)
    UsdShade.MaterialBindingAPI.Apply(prototype.GetPrim()).Bind(mat)
    # 关闭点位置平滑，使 PointInstancer.positions 直接承载物理位置。仅下方表面网格做显示平滑。
    particleUtils.add_physx_particle_anisotropy(stage, path, scale=2., min=1., max=2.)
    particleUtils.add_physx_particle_isosurface(
        stage, path, enabled=True, max_vertices=150000, max_triangles=300000, max_subgrids=4096,
        grid_spacing=SPACING*.6, surface_distance=rest*1.5, num_mesh_smoothing_passes=2,
        num_mesh_normal_smoothing_passes=2)
    return UsdGeom.PointInstancer.Get(stage, inst), system


class PourAdapter(TeaAdapter):
    scene = "pour"

    def _workcell(self):
        super()._workcell()
        # 带水壶在 6 毫米抗扭半径下实测会绕手指转动。另设 8 毫米软垫等效接触半径，
        # 小于壶柄平面半宽 10 毫米，仅接触时产生摩擦力矩。保留原摩擦系数、法向力上限和滑移保护。
        for patch in self.load.patches:
            patch.GetTorsionalPatchRadiusAttr().Set(.008)
            patch.GetMinTorsionalPatchRadiusAttr().Set(.008)
        # 含水时除位置约束外还要解算液体交换的动量，增加手指及壶体的速度迭代。
        self.load.art.GetSolverVelocityIterationCountAttr().Set(4)
        self.load.body_api.GetSolverVelocityIterationCountAttr().Set(4)
        if SM.is_fabric_enabled():
            SM.enable_fabric(False)
        # 60 Hz 下一个物理步就可能跨过杯底。把每个 60 Hz 控制周期细分为四个物理步。
        self.scene_api.CreateTimeStepsPerSecondAttr().Set(240)
        self.scene_api.CreateEnableGPUDynamicsAttr().Set(True)
        self.scene_api.CreateBroadphaseTypeAttr().Set("GPU")
        settings = carb.settings.get_settings()
        # rc.22 必须同时打开总回写与粒子回写。保留张量读取刚体速度，不让回写改动驱动状态。
        settings.set_bool("/physics/updateToUsd", True)
        settings.set_bool("/physics/updateParticlesToUsd", True)
        settings.set_bool("/physics/updateVelocitiesToUsd", False)
        self.water, self.system = _water(self.stage)
        self.pbd = PhysxSchema.PhysxParticleSetAPI(self.water.GetPrim())
        self.fluid_material = PhysxSchema.PhysxPBDMaterialAPI(self.stage.GetPrimAtPath(WATER+"/Looks/Aqua"))
        self.particle = PhysxSchema.PhysxParticleAPI(self.water.GetPrim())
        self.fluid_mass = UsdPhysics.MassAPI(self.water.GetPrim())
        self.initial = np.asarray(list(seed()), dtype=np.float64)
        self.last_water = None

    async def prepare(self):
        self.last_water = None
        await super().prepare()

    def water_profile(self):
        """直接回读系统、流体材质和粒子集。单看粒子数无法判断密度或黏度是否被手动修改。"""
        m, s = self.fluid_material, self.system
        return {"density_kg_m3": self.fluid_mass.GetDensityAttr().Get(),
                "material_density_kg_m3": m.GetDensityAttr().Get(), "friction": round(m.GetFrictionAttr().Get(), 7),
                "surface_tension": round(m.GetSurfaceTensionAttr().Get(), 8),
                "viscosity": round(m.GetViscosityAttr().Get(), 9), "cohesion": round(m.GetCohesionAttr().Get(), 8),
                "damping": m.GetDampingAttr().Get(), "ccd": s.GetEnableCCDAttr().Get(),
                "fluid_rest_offset_m": round(s.GetFluidRestOffsetAttr().Get(), 8),
                "iterations": s.GetSolverPositionIterationCountAttr().Get(),
                "neighborhood": s.GetMaxNeighborhoodAttr().Get(), "speed_cap_m_s": s.GetMaxVelocityAttr().Get(),
                "fluid": self.pbd.GetFluidAttr().Get(), "self_collision": self.particle.GetSelfCollisionAttr().Get()}

    def scene_limits(self):
        s, flags = self.system, carb.settings.get_settings()
        return (super().scene_limits(), self.scene_api.GetEnableGPUDynamicsAttr().Get(),
                self.scene_api.GetBroadphaseTypeAttr().Get(), self.water_profile(),
                s.GetRestOffsetAttr().Get(), s.GetContactOffsetAttr().Get(), s.GetParticleContactOffsetAttr().Get(),
                s.GetGlobalSelfCollisionEnabledAttr().Get(), s.GetNonParticleCollisionEnabledAttr().Get(),
                s.GetParticleSystemEnabledAttr().Get(), self.fluid_mass.GetMassAttr().Get(),
                tuple(self.particle.GetParticleSystemRel().GetTargets()),
                tuple(UsdShade.MaterialBindingAPI(s.GetPrim()).GetDirectBindingRel("physics").GetTargets()),
                flags.get_as_bool("/physics/updateToUsd"), flags.get_as_bool("/physics/updateParticlesToUsd"))

    def _points(self):
        # 使用原始仿真点。平滑和各向异性只供视口渲染，不能用等值面顶点计水量。
        if self.system.GetPrim().HasAPI(PhysxSchema.PhysxParticleSmoothingAPI):
            raise Fault("PARTICLE_SOURCE", "开启粒子平滑后 positions 不再是原始粒心")
        if UsdGeom.Xformable(self.water.GetPrim()).ComputeLocalToWorldTransform(0) != Gf.Matrix4d(1.):
            raise Fault("PARTICLE_SOURCE", "水粒子不再采用已标定的世界坐标")
        points = self.water.GetPositionsAttr().Get()
        if points is None or not len(points):
            raise Fault("PARTICLE_SOURCE", "当前构建未返回物理粒子，拒绝以渲染网格代替")
        xyz = np.asarray(points, dtype=np.float64)
        if xyz.shape != (COUNT, 3) or not np.isfinite(xyz).all() or np.max(np.abs(xyz)) >= 1000.:
            raise Fault("PARTICLE_COUNT", "粒子丢失、非有限或超出测量范围", count=len(xyz))
        return xyz

    def water_frame(self, step, pack=False):
        """每个证据帧保留原始粒心到 1 微米，测量时先取当前杯体变换。状态轮询只传小摘要。"""
        xyz = self._points()
        raw = np.rint(xyz*1e6).astype("<i4").tobytes()
        matrix = UsdGeom.Xformable(self.load.cup).ComputeLocalToWorldTransform(0)
        c = matrix.ExtractTranslation()
        rot = matrix.ExtractRotationQuat()
        quat = _vec([rot.GetReal(), *rot.GetImaginary()])
        # USD 采用行向量右乘矩阵。计数采用量化后数据，便于异机从原始帧逐点复算。
        local = (np.frombuffer(raw, dtype="<i4").reshape(-1, 3)*1e-6-np.asarray(_vec(c))) @ np.asarray(matrix)[:3,:3].T
        x, y, z = local.T
        t = math.pi/40
        a = np.rint(np.arctan2(y, x)/(2*t))*2*t
        inside = (x*np.cos(a)+y*np.sin(a) < .060*math.cos(t)) & (z >= .012) & (z < .092)
        changed = bool(np.max(np.abs(xyz-self.initial)) > .001)
        info = {"path": WATER, "type": "pbd_fluid", "source": "positions_unsmoothed", "step": step,
                "count": len(xyz), "cup": int(inside.sum()), "cup_m": _vec(c), "cup_wxyz": quat,
                "position_m": _vec(xyz.mean(axis=0)), "bounds_z_m": _vec([xyz[:,2].min(), xyz[:,2].max()]),
                "sha256": hashlib.sha256(raw).hexdigest(), "ready": changed, "physics_hz": self.scene_api.GetTimeStepsPerSecondAttr().Get(),
                "outside_at_rest": int(((xyz[:,2] < .009) | (xyz[:,2] > .105)
                                        | (np.hypot(xyz[:,0]-.46, xyz[:,1]+.25) > .052)).sum()) if step == 120 else None}
        self.last_water = info
        if pack:
            return {**info, "format": FORMAT, "points": base64.b64encode(zlib.compress(raw, 1)).decode("ascii")}
        return info

    def sample(self, epoch):
        state = super().sample(epoch)
        if "robot" in state:
            state["tea_setup"].update(water=True, pbd=self.water_profile())
            step = state["physics_step"]
            info = self.last_water
            if info is None or state["timeline"] != "playing" or not 0 <= step-info["step"] < 6:
                try:
                    info = self.water_frame(step)
                except Fault as exc:
                    # 加载或外部修改造成物理证据缺失时保留诊断与关闭能力，规划必须拒绝。
                    info = {"ready": False, "error": exc.code, "step": step, "path": WATER,
                            "visible_points": len(self.water.GetPositionsAttr().Get() or ())}
            state["liquid"] = info
            state["objects"].append(info)
        return state


class LiquidRecorder:
    """13 份稀疏原始帧，覆盖出发、运动关键点、倾倒和放回两个稳定窗口。"""

    def __init__(self, arm, plan):
        self.arm, self.plan = arm, plan
        self.window = deque(maxlen=10)
        self.frames = [self._frame("start", plan["start_step"])]

    def _frame(self, phase, step):
        if self.arm.step_number() != step:
            raise Fault("LIQUID_STEP", "物理粒子与机器人采样不同步")
        f = self.arm.water_frame(step, pack=True)
        if not f["ready"] or f["cup_m"] != self.plan["cup"]["position_m"] or f["cup_wxyz"] != [1., 0., 0., 0.]:
            raise Fault("SCENE_CHANGED", "杯位变化或粒子观测失效")
        return {**f, "phase": phase, "epoch": self.plan["epoch"]}

    def observe(self, phase, step, complete):
        if phase in ("pour", "settle"):
            # 保存最后一个通过稳定判定的窗口，不在回执中重复中间帧。
            self.window.append(self._frame(phase, step))
            if complete:
                self.frames.extend(self.window[i] for i in (0, 4, 9))
                self.window.clear()
        elif complete and phase in ("lift", "outbound", "align", "tilt", "upright", "lower"):
            self.frames.append(self._frame(phase, step))
