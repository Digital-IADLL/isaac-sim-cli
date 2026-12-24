"""Isaac Sim 6.3 空壶工作台。只在创建时给茶壶设置初始位姿，运行期间只读刚体张量。"""

import math

import numpy as np
from pxr import Gf, PhysxSchema, Tf, Usd, UsdGeom, UsdPhysics, UsdShade

from geometry.panda import JOINTS, LINKS
from geometry.tea import CUP, CUP_HEIGHT, CUP_RADIUS, HANDLE, HANDLE_WIDTH, POST, POT, SIZE, SPOUT, landmarks
from simctl.protocol import Fault
from .adapter63 import BASE, _vec
from .franka63 import FrankaAdapter, PANDA
from .teaware63 import create_cup, create_teapot, surface
from .workcell63 import BENCH, POST as POST_PATH, Workcell


KETTLE = BASE + "/Teapot"
CUP_PATH = BASE + "/Cup"
FOOT = BASE + "/PostBase"
FINGERS = (PANDA + "/panda_leftfinger", PANDA + "/panda_rightfinger")


def _box(stage, path, position, dimensions, color, collision=True):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.)
    cube.AddTranslateOp().Set(Gf.Vec3d(*position))
    cube.AddScaleOp().Set(Gf.Vec3f(*dimensions))
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if collision:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube.GetPrim()


class Pot:
    def __init__(self, stage):
        self.prim = create_teapot(stage, KETTLE, POT)
        self.cup = create_cup(stage, CUP_PATH, CUP)
        self.body_api = PhysxSchema.PhysxRigidBodyAPI(self.prim)
        # 让休眠阈值不再截断接触报告，持续检测台面支撑、双指夹持和释放。
        self.body_api.CreateSleepThresholdAttr().Set(0.)
        self.reporting = PhysxSchema.PhysxContactReportAPI.Apply(self.prim)
        self.reporting.CreateThresholdAttr().Set(0.)
        self.art = PhysxSchema.PhysxArticulationAPI(stage.GetPrimAtPath(PANDA))
        self.art.CreateSolverPositionIterationCountAttr().Set(32)
        self.art.CreateSolverVelocityIterationCountAttr().Set(1)
        self.pad = UsdShade.Material.Define(stage, BASE + "/FingerPads")
        self.rubber = UsdPhysics.MaterialAPI.Apply(self.pad.GetPrim())
        self.rubber.CreateStaticFrictionAttr().Set(1.8)
        self.rubber.CreateDynamicFrictionAttr().Set(1.5)
        self.rubber.CreateRestitutionAttr().Set(0.)
        self.combine = PhysxSchema.PhysxMaterialAPI.Apply(self.pad.GetPrim()).CreateFrictionCombineModeAttr()
        self.combine.Set("max")
        self.bindings = []
        for name in FINGERS:
            binding = UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(name))
            binding.Bind(self.pad, bindingStrength=UsdShade.Tokens.strongerThanDescendants, materialPurpose="physics")
            self.bindings.append(binding.GetDirectBindingRel("physics"))
        self.colliders, self.patches = [], []
        # 杯、柱附近的默认接触外扩量会在约 2 厘米净空时提前上报。所有连杆与柱统一
        # 使用同样的 1.5 毫米接触外扩量，保持实际网格与静止距离不变，不过滤接触对。
        for link in LINKS:
            geom = stage.GetPrimAtPath(PANDA+"/"+link+"/geometry")
            if geom.IsInstance():
                geom.SetInstanceable(False)
            meshes = [p for p in Usd.PrimRange(geom) if p.HasAPI(UsdPhysics.CollisionAPI)]
            if not meshes:
                raise Fault("COLLISION_SETUP", "缺少机械臂碰撞网格", link=link)
            contacts = [PhysxSchema.PhysxCollisionAPI.Apply(p) for p in meshes]
            self.colliders.extend(contacts)
            # 22 毫米宽的平把手和软指垫有有限接触面。为两个指垫设置 6 毫米等效
            # 抗扭摩擦半径，扭矩上限仍随法向力变化，离开时没有任何粘接约束。
            if PANDA+"/"+link in FINGERS:
                for shape in contacts:
                    shape.CreateTorsionalPatchRadiusAttr().Set(.006)
                    shape.CreateMinTorsionalPatchRadiusAttr().Set(.006)
                    self.patches.append(shape)
        for path in (BENCH, FOOT, POST_PATH):
            self.colliders.append(PhysxSchema.PhysxCollisionAPI.Apply(stage.GetPrimAtPath(path)))
        for api in self.colliders:
            api.CreateContactOffsetAttr().Set(.0015)
            api.CreateRestOffsetAttr().Set(0.)
        self.inertias = []
        for j in (1, 3, 5, 6, 7):
            joint = next(p for p in stage.Traverse() if p.GetName() == f"panda_joint{j}")
            attr = PhysxSchema.PhysxJointAPI.Apply(joint).CreateArmatureAttr()
            attr.Set(.02 if j < 4 else .005)
            self.inertias.append(attr)
        # 保留原茶壶控制器的主动指力驱动与 70 N 上限，另一指保持资产自带的联动。
        joint = stage.GetPrimAtPath(PANDA + "/panda_hand/panda_finger_joint1")
        # 主动指与联动指等量计入驱动折算惯量，减小高刚度闭合时的两指位置差。
        self.finger_inertias = []
        for index in (1, 2):
            finger = stage.GetPrimAtPath(PANDA+f"/panda_hand/panda_finger_joint{index}")
            attr = PhysxSchema.PhysxJointAPI.Apply(finger).CreateArmatureAttr()
            attr.Set(.08)
            self.finger_inertias.append(attr)
        self.drive = UsdPhysics.DriveAPI(joint, "linear")
        self.drive.CreateTypeAttr("force")
        self.drive.CreateStiffnessAttr(6000.)
        self.drive.CreateDampingAttr(100.)
        self.drive.CreateMaxForceAttr(70.)
        self.reset()
        # 复合茶具含数百个子形状。只在有人改动茶具形状或固定杯时使快照失效，
        # 避免每个渲染帧重新遍历数千个网格顶点。刚体根的物理位姿另从张量读取。
        self.changed = False
        self.notice = Tf.Notice.Register(Usd.Notice.ObjectsChanged, self._changes, stage)

    def _changes(self, notice, sender):
        for p in (*notice.GetResyncedPaths(), *notice.GetChangedInfoOnlyPaths()):
            key = str(p.GetPrimPath())
            if (key in (FOOT, CUP_PATH) or key.startswith((KETTLE+"/", CUP_PATH+"/"))
                    or (key == KETTLE and not p.name.startswith("xformOp:"))):
                self.changed = True

    def reset(self):
        self.hits = [0, 0, 0]
        self.impulses = [0., 0., 0.]
        self.body = None

    def contact(self, actors, shapes, header, data):
        """只放行承重台面、双指与壶柄的碰撞对。指头碰到壶腹、壶盖或杯壁都要报告。"""
        if KETTLE not in actors:
            return False
        if BENCH in shapes or BENCH in actors:
            index = 2
        elif any(s in (KETTLE+"/HandleGrip", KETTLE+"/HandleUpper", KETTLE+"/HandleLower") for s in shapes):
            index = next((i for i, name in enumerate(FINGERS) if name in actors), None)
            if index is None:
                return False
        else:
            return False
        begin = int(header.contact_data_offset)
        total = sum(float(np.linalg.norm(data[k].impulse)) for k in range(begin, begin+int(header.num_contact_data)))
        if not math.isfinite(total):
            raise ValueError("茶具接触冲量异常")
        if total > 1e-7:
            self.hits[index] += 1
            self.impulses[index] += total
        return True

    def read(self, arm):
        if self.body is None:
            self.body = arm.reader.create_rigid_body_view(KETTLE)
            if self.body is None or self.body.count != 1:
                raise Fault("MISSING_LOAD", "未找到唯一的茶壶自由刚体")
        p = self.body.get_transforms()[0]
        v = self.body.get_velocities()[0]
        fingers = arm.body.get_dof_velocities()[0, arm.fingers]
        if not all(np.isfinite(a).all() for a in (p, v, fingers)):
            raise Fault("INVALID_READING", "茶壶或夹爪的物理读数无效")
        return {"path": KETTLE, "position_m": _vec(p[:3]), "wxyz": _vec(p[[6, 3, 4, 5]]),
                "velocity_m_s": _vec(v[:3]), "omega_rad_s": _vec(v[3:]), "finger_speed_m_s": _vec(fingers),
                "mass_kg": round(UsdPhysics.MassAPI(self.prim).GetMassAttr().Get(), 6),
                "dynamic": not UsdPhysics.RigidBodyAPI(self.prim).GetKinematicEnabledAttr().Get(),
                "left_hits": self.hits[0], "right_hits": self.hits[1], "bench_hits": self.hits[2],
                "impulse_sum_ns": [round(x, 9) for x in self.impulses]}

    def setup(self):
        body = UsdPhysics.MassAPI(self.prim)
        return {"water": False, "contact_offset_m": sorted(set(round(a.GetContactOffsetAttr().Get(), 6)
                                                               for a in self.colliders)), "handle_m": list(HANDLE), "handle_width_m": HANDLE_WIDTH, "spout_m": list(SPOUT),
                "com_m": _vec(body.GetCenterOfMassAttr().Get()), "inertia_kg_m2": _vec(body.GetDiagonalInertiaAttr().Get()),
                "drive": [self.drive.GetStiffnessAttr().Get(), self.drive.GetDampingAttr().Get(),
                          self.drive.GetMaxForceAttr().Get()], "finger_mu": [round(self.rubber.GetStaticFrictionAttr().Get(), 6),
                          round(self.rubber.GetDynamicFrictionAttr().Get(), 6)], "combine": self.combine.Get(),
                "iterations": [self.art.GetSolverPositionIterationCountAttr().Get(),
                               self.art.GetSolverVelocityIterationCountAttr().Get()],
                "pad_patch_m": [[round(a.GetTorsionalPatchRadiusAttr().Get(), 6),
                                 round(a.GetMinTorsionalPatchRadiusAttr().Get(), 6)] for a in self.patches],
                "finger_armature_kg": [round(a.Get(), 6) for a in self.finger_inertias],
                "body_iterations": [self.body_api.GetSolverPositionIterationCountAttr().Get(),
                                    self.body_api.GetSolverVelocityIterationCountAttr().Get()],
                "armature_kg_m2": [round(a.Get(), 6) for a in self.inertias]}

    def signature(self):
        body = UsdPhysics.RigidBodyAPI(self.prim)
        return (self.changed, self.setup(), self.drive.GetTypeAttr().Get(),
                tuple(tuple(b.GetTargets()) for b in self.bindings), self.reporting.GetThresholdAttr().Get(),
                body.GetRigidBodyEnabledAttr().Get(), body.GetKinematicEnabledAttr().Get(),
                self.body_api.GetDisableGravityAttr().Get(), self.body_api.GetSleepThresholdAttr().Get(),
                UsdPhysics.MassAPI(self.prim).GetMassAttr().Get(),
                tuple((a.GetContactOffsetAttr().Get(), a.GetRestOffsetAttr().Get(),
                       UsdPhysics.CollisionAPI(a.GetPrim()).GetCollisionEnabledAttr().Get()) for a in self.colliders))


class TeaAdapter(FrankaAdapter):
    scene = "tea"
    eye, target = (1.69, -.89, .994), (.36, 0., .276)

    def _lights(self):
        # 白色陶瓷和 Panda 共用画面，减少直射高光，保留壶嘴和指垫的轮廓。
        super()._lights()
        self.stage.GetPrimAtPath(BASE + "/KeyLight").GetAttribute("inputs:intensity").Set(1350.)
        self.stage.GetPrimAtPath(BASE + "/SkyLight").GetAttribute("inputs:intensity").Set(260.)

    def _workcell(self):
        bench = _box(self.stage, BENCH, (.3, 0., -.045), (1.3, 1.1, .09), (.31, .20, .115))
        _box(self.stage, BASE+"/Trim", (.3, 0., -.10), (1.32, 1.12, .025), (.035, .055, .075), False)
        _box(self.stage, FOOT, (.43, 0., .009), (.15, .19, .018), (.34, .39, .42))
        self.scene_api = PhysxSchema.PhysxSceneAPI(self.stage.GetPrimAtPath(BASE + "/Physics"))
        self.scene_api.CreateSolverTypeAttr().Set("TGS")
        self.scene_api.CreateEnableStabilizationAttr().Set(True)
        self.cell = Workcell(self.stage, self.context.get_stage_id(), PANDA, center=POST, size=SIZE,
                             probe_xy=(-.27, .48), color=(.90, .285, .055))
        # 茶具的立柱比普通抓放台宽。用肘部偏向取壶侧的冗余解作两组共同起点。
        # 只在新工作台初始化时写入驱动默认目标，复位仍由相同的 120 步物理沉降完成。
        home = (-1.168864, -.697393, .517590, -2.436634, .331971, 1.794827, -.048390)
        for joint in self.stage.Traverse():
            if joint.GetName() in JOINTS and joint.IsA(UsdPhysics.RevoluteJoint):
                q = home[JOINTS.index(joint.GetName())]
                joint.GetAttribute("drive:angular:physics:targetPosition").Set(math.degrees(q))
        # 桌面用亚光材质，柱身和绿釉在固定镜头下容易区分。背景板仅用于显示。
        def paint(prim, name, color):
            material = surface(self.stage, BASE+"/Looks/"+name, color, .72)
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)
        paint(bench, "Oak", (.205, .119, .061))
        paint(self.stage.GetPrimAtPath(BASE+"/PostVisual"), "Amber", (.69, .144, .015))
        floor = _box(self.stage, BASE+"/Backdrop", (.3, 0., -.65), (40., 40., .03), (.04, .055, .08), False)
        paint(floor, "Slate", (.027, .041, .066))
        for i, (x, y) in enumerate(((-.23, -.45), (-.23, .45), (.84, -.45), (.84, .45))):
            leg = _box(self.stage, BASE+f"/Leg{i}", (x, y, -.367), (.055, .055, .54), (.04, .05, .06), False)
            paint(leg, f"Leg{i}", (.033, .051, .078))
        self.load = Pot(self.stage)
        self.cell.load = self.load

    async def prepare(self):
        self.load.reset()
        await super().prepare()

    def scene_limits(self):
        return (super().scene_limits(), self.scene_api.GetSolverTypeAttr().Get(),
                self.scene_api.GetEnableStabilizationAttr().Get(), self.load.signature())

    def drive_width(self):
        return 2.*float(self.body.get_dof_position_targets()[0, self.fingers[0]])

    def sample(self, epoch):
        state = super().sample(epoch)
        if "robot" in state:
            pot = self.load.read(self)
            pose = UsdGeom.Xformable(self.load.cup).ComputeLocalToWorldTransform(0)
            cup = {"path": CUP_PATH, "position_m": _vec(pose.ExtractTranslation()),
                   "radius_m": CUP_RADIUS, "height_m": CUP_HEIGHT}
            refs = landmarks(pot, cup)
            setup = {**self.load.setup(), "solver": self.scene_api.GetSolverTypeAttr().Get(),
                     "stabilization": self.scene_api.GetEnableStabilizationAttr().Get()}
            state.update(payload=pot, cup=cup, tea_landmarks=refs, tea_setup=setup)
            state["objects"].extend([{**pot, "type": "rigid_body", "landmarks": refs}, {**cup, "type": "static_cup"}])
        return state
