"""独立的接触抓放工作台。物块为受重力的自由刚体，执行期间只读取物块，不设置其位姿或速度。"""

import numpy as np
from pxr import PhysxSchema, UsdGeom, UsdPhysics, UsdShade

from simctl.protocol import Fault
from .adapter63 import BASE, _vec
from .franka63 import FrankaAdapter, PANDA
from .workcell63 import BENCH, _body


BLOCK = BASE + "/Load"


class Load:
    """记录左指、右指和台面与物块的接触次数。用相邻步计数差判定当步真实接触。"""

    def __init__(self, stage):
        self.prim = _body(stage, BLOCK, (.44, -.12, .032), (.05,)*3, (.95, .26, .018), False)
        PhysxSchema.PhysxContactReportAPI.Apply(self.prim).CreateThresholdAttr().Set(0.)
        body = PhysxSchema.PhysxRigidBodyAPI.Apply(self.prim)
        # 小方块与指垫处在同一接触岛，统一提高速度约束的迭代次数，避免位置稳定而瞬时速度跳变。
        self.articulation = PhysxSchema.PhysxArticulationAPI(stage.GetPrimAtPath(PANDA))
        self.articulation.CreateSolverPositionIterationCountAttr().Set(64)
        self.articulation.CreateSolverVelocityIterationCountAttr().Set(16)
        body.CreateSolverPositionIterationCountAttr().Set(64)
        body.CreateSolverVelocityIterationCountAttr().Set(16)
        # 避免物块休眠时停止上报持续接触。保留重力、碰撞、真实质量和自由滚动。
        body.CreateSleepThresholdAttr().Set(0.)
        self.material = UsdShade.Material.Define(stage, BASE + "/Rubber")
        api = UsdPhysics.MaterialAPI.Apply(self.material.GetPrim())
        api.CreateStaticFrictionAttr().Set(1.)
        api.CreateDynamicFrictionAttr().Set(.85)
        api.CreateRestitutionAttr().Set(0.)
        # 抓放所用的几毫米间隙远小于默认接触预报带。把负载、台面、掌和双指的
        # contactOffset 收窄，保留真实碰撞和零静止偏移，不通过过滤手掌接触绕过验收。
        self.colliders = []
        colliders = [BLOCK, BENCH]
        for link in ("panda_hand", "panda_leftfinger", "panda_rightfinger"):
            geom = stage.GetPrimAtPath(PANDA+"/"+link+"/geometry")
            if geom.IsInstance():
                geom.SetInstanceable(False)
            colliders.append(str(geom.GetPath())+"/"+link)
        for path in colliders:
            prim = stage.GetPrimAtPath(path)
            if not prim or not prim.HasAPI(UsdPhysics.CollisionAPI):
                raise Fault("COLLISION_SETUP", "缺少标定碰撞体", path=path)
            api = PhysxSchema.PhysxCollisionAPI.Apply(prim)
            api.CreateContactOffsetAttr().Set(.0015)
            api.CreateRestOffsetAttr().Set(0.)
            self.colliders.append(api)
        # 第 2 轴接近零时，第 1、3 轴接近平行。只在抓取舞台加入已声明的关节惯量以抑制抖动。
        self.inertias = []
        # 低惯量腕部在夹持小质量方块时也需要抑制非物理的速度震荡。
        for j in (1, 3, 5, 6, 7):
            joint = stage.GetPrimAtPath(f"{PANDA}/panda_link{j-1}/panda_joint{j}")
            if not joint:
                joint = next(p for p in stage.Traverse() if p.GetName() == f"panda_joint{j}")
            attr = PhysxSchema.PhysxJointAPI.Apply(joint).CreateArmatureAttr()
            attr.Set(.02 if j <= 3 else .005)
            self.inertias.append(attr)
        self.targets = [PANDA + "/panda_leftfinger", PANDA + "/panda_rightfinger", BENCH]
        for path in self.targets[:2] + [BLOCK]:
            UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(path)).Bind(
                self.material, bindingStrength=UsdShade.Tokens.strongerThanDescendants, materialPurpose="physics")
        # 只给主动移动副设驱动。第二指沿用资产里的 mimic joint。
        joint = stage.GetPrimAtPath(PANDA + "/panda_hand/panda_finger_joint1")
        self.drive = UsdPhysics.DriveAPI(joint, "linear")
        self.drive.GetStiffnessAttr().Set(900.)
        self.drive.GetDampingAttr().Set(48.)
        self.drive.GetMaxForceAttr().Set(12.)
        self.reset()

    def reset(self):
        self.counts = [0, 0, 0]
        self.impulses = [0., 0., 0.]
        self.body = None

    def contact(self, actors, shapes, header, data):
        if BLOCK not in actors:
            return False
        for i, other in enumerate(self.targets):
            if other in actors or (other == BENCH and BENCH in shapes):
                # 只累计有冲量的接触。物体进入接触预报距离，尚未受力时不能判为抓紧。
                begin = int(header.contact_data_offset)
                impulse = 0.
                for j in range(begin, begin + int(header.num_contact_data)):
                    v = data[j].impulse
                    impulse += float(np.linalg.norm(v))
                if not np.isfinite(impulse):
                    raise ValueError("接触冲量无效")
                if impulse > 1e-7:
                    self.counts[i] += 1
                    self.impulses[i] += impulse
                return True
        return False

    def signature(self):
        p = self.prim
        if not p or not p.HasAPI(PhysxSchema.PhysxContactReportAPI):
            return None
        material = UsdPhysics.MaterialAPI(self.material.GetPrim())
        body = PhysxSchema.PhysxRigidBodyAPI(p)
        bindings = [UsdShade.MaterialBindingAPI(p.GetStage().GetPrimAtPath(path)).GetDirectBindingRel("physics")
                    for path in self.targets[:2] + [BLOCK]]
        return (tuple(a.Get() for a in self.inertias),
                tuple(tuple(str(t) for t in rel.GetTargets()) if rel else () for rel in bindings),
                body.GetSolverPositionIterationCountAttr().Get(), body.GetSolverVelocityIterationCountAttr().Get(),
                body.GetSleepThresholdAttr().Get(), material.GetRestitutionAttr().Get(),
                self.articulation.GetSolverPositionIterationCountAttr().Get(),
                self.articulation.GetSolverVelocityIterationCountAttr().Get(),
                tuple((c.GetContactOffsetAttr().Get(), c.GetRestOffsetAttr().Get(),
                       UsdPhysics.CollisionAPI(c.GetPrim()).GetCollisionEnabledAttr().Get()) for c in self.colliders),
                UsdPhysics.RigidBodyAPI(p).GetRigidBodyEnabledAttr().Get(),
                UsdPhysics.RigidBodyAPI(p).GetKinematicEnabledAttr().Get(),
                PhysxSchema.PhysxRigidBodyAPI(p).GetDisableGravityAttr().Get(),
                UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get(),
                UsdPhysics.MassAPI(p).GetMassAttr().Get(), UsdGeom.Cube(p).GetSizeAttr().Get(),
                tuple(p.GetAttribute("xformOp:scale").Get()), self.drive.GetStiffnessAttr().Get(),
                self.drive.GetDampingAttr().Get(), self.drive.GetMaxForceAttr().Get(),
                material.GetStaticFrictionAttr().Get(), material.GetDynamicFrictionAttr().Get(),
                PhysxSchema.PhysxContactReportAPI(p).GetThresholdAttr().Get())

    def read(self, adapter):
        if self.body is None:
            self.body = adapter.reader.create_rigid_body_view(BLOCK)
            if self.body.count != 1:
                raise Fault("MISSING_LOAD", "需要唯一的物理抓取方块")
        pose = self.body.get_transforms()[0]
        speed = self.body.get_velocities()[0]
        fingers = adapter.body.get_dof_velocities()[0, adapter.fingers]
        if not all(np.isfinite(v).all() for v in (pose, speed, fingers)):
            raise Fault("INVALID_READING", "负载或手指速度异常")
        return {"path": BLOCK, "position_m": _vec(pose[:3]), "wxyz": _vec(pose[[6, 3, 4, 5]]),
                "velocity_m_s": _vec(speed[:3]), "omega_rad_s": _vec(speed[3:]),
                "finger_speed_m_s": _vec(fingers), "dimensions_m": [.05]*3, "mass_kg": .05,
                "impulse_sum_ns": [round(i, 9) for i in self.impulses],
                "dynamic": True, "left_hits": self.counts[0], "right_hits": self.counts[1],
                "bench_hits": self.counts[2]}


class PickAdapter(FrankaAdapter):
    scene = "pick"
    eye, target = (1.48, -.89, .83), (.30, 0., .30)

    def _create(self):
        super()._create()
        # 为毫米级的双指夹持单独选择接触求解器，保持其他工作台的默认配置。
        self.scene_api = PhysxSchema.PhysxSceneAPI(self.stage.GetPrimAtPath(BASE + "/Physics"))
        # 在本构建的 50 克方块上，默认 TGS 夹紧后角速度未达标。PGS 使用同一套验收阈值。
        self.scene_api.CreateSolverTypeAttr().Set("PGS")
        self.load = Load(self.stage)
        self.cell.load = self.load

    async def prepare(self):
        self.load.reset()
        await super().prepare()

    def drive_width(self):
        # 读取的是主动指的驱动目标，实际开度仍须把两个移动副实测位置相加。
        return 2.*float(self.body.get_dof_position_targets()[0, self.fingers[0]])

    def scene_limits(self):
        return super().scene_limits(), self.scene_api.GetSolverTypeAttr().Get(), self.load.signature()

    def sample(self, epoch):
        state = super().sample(epoch)
        if "robot" in state:
            block = self.load.read(self)
            # 公开当前仿真标定，不把虚拟的关节附加惯量或驱动增益当作真机参数。
            material = UsdPhysics.MaterialAPI(self.load.material.GetPrim())
            state["pick_setup"] = {
                "solver": self.scene_api.GetSolverTypeAttr().Get(),
                "iterations": [self.load.articulation.GetSolverPositionIterationCountAttr().Get(),
                               self.load.articulation.GetSolverVelocityIterationCountAttr().Get()],
                "armature_kg_m2": [round(a.Get(), 6) for a in self.load.inertias],
                "armature_joints": [1, 3, 5, 6, 7],
                "mu_dynamic": round(material.GetDynamicFrictionAttr().Get(), 6),
                "mu_static": round(material.GetStaticFrictionAttr().Get(), 6),
                "drive": [self.load.drive.GetStiffnessAttr().Get(), self.load.drive.GetDampingAttr().Get(),
                          self.load.drive.GetMaxForceAttr().Get()],
                "contact_offset_m": [round(api.GetContactOffsetAttr().Get(), 6) for api in self.load.colliders]}
            state["payload"] = block
            state["objects"].append({**block, "type": "rigid_body"})
        return state
