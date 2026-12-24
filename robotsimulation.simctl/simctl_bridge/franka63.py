"""固定 Panda 资产的 PhysX 张量接口。机械臂七轴以名称映射，默认保留指位，只有抓取场景可下发主动指目标。"""

import os

import numpy as np
import omni.physics.tensors
from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

from geometry.panda import ASSET, LINKS
from simctl.protocol import Fault
from .workcell63 import Workcell
from simhost.ipc import HOME
from .adapter63 import Adapter, BASE, SM, _vec


PANDA = BASE + "/Panda"
JOINTS = [f"panda_joint{i}" for i in range(1, 8)]


class FrankaAdapter(Adapter):
    scene = "franka"
    eye, target = (1.80, -1.36, 1.57), (0.22, 0.01, 0.285)

    def _create(self):
        from .overlay import Overlay
        self.overlay = Overlay()
        self._world()
        model = HOME / "assets" / "franka63" / "franka.usda"
        self.asset_digest = os.environ["SIMCTL_ASSET_SHA256"]
        prim = self.stage.DefinePrim(PANDA, "Xform")
        if self.asset_digest != ASSET or not prim.GetReferences().AddReference(model.as_posix()):
            raise Fault("ASSET_MISSING", "无法加载部署时核对的 Panda 模型")
        self._workcell()
        self._lights()

    def _workcell(self):
        """改变台面和外物需使用单独场景，保留同一受检 Panda 的资产与关节映射。"""
        # 静态台面低于基座，固定底座由资产自身的约束提供，不添加隐式焊接或夹持。
        table = UsdGeom.Cube.Define(self.stage, BASE + "/Bench")
        table.CreateSizeAttr(1.0)
        table.AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.052))
        table.AddScaleOp().Set(Gf.Vec3f(1.45, 1.28, 0.10))
        table.CreateDisplayColorAttr([Gf.Vec3f(0.095, 0.15, 0.19)])
        UsdPhysics.CollisionAPI.Apply(table.GetPrim())
        self.cell = Workcell(self.stage, self.context.get_stage_id(), PANDA)

    async def prepare(self):
        self.cell.reset()
        # 将授权演示的初始关节状态设置为资产自己的驱动目标。后续运动只写驱动目标。
        for prim in self.stage.Traverse():
            if prim.GetName() in JOINTS and prim.IsA(UsdPhysics.RevoluteJoint):
                position = prim.GetAttribute("state:angular:physics:position")
                goal = prim.GetAttribute("drive:angular:physics:targetPosition")
                if position and goal:
                    position.Set(goal.Get())
        await self.frames(3)
        self.exact(120)
        await self.frames(5)
        self.read_arm()
        if not hasattr(self, "rmp_info"):
            from .rmp63 import inspect
            self.rmp_model, self.rmp_info = inspect(self, PANDA)

    def owned(self):
        return (self.context.get_stage() == self.stage and self.stage.GetRootLayer().anonymous and
                self.stage.GetPrimAtPath(PANDA).IsValid())

    def scene_limits(self):
        scene = UsdPhysics.Scene.Get(self.stage, BASE + "/Physics")
        # 只允许标定过的工作台、立柱和校验块。更改结构、重力或关闭报告都会使旧动作失效。
        bench = self.stage.GetPrimAtPath(BASE + "/Bench")
        if not scene or not bench:
            return None
        return (self._paths(), UsdGeom.GetStageMetersPerUnit(self.stage), UsdGeom.GetStageUpAxis(self.stage),
                tuple(scene.GetGravityDirectionAttr().Get()), scene.GetGravityMagnitudeAttr().Get(),
                PhysxSchema.PhysxSceneAPI(scene.GetPrim()).GetTimeStepsPerSecondAttr().Get(),
                UsdGeom.Xformable(bench).ComputeLocalToWorldTransform(0),
                UsdGeom.Xformable(self.stage.GetPrimAtPath(PANDA)).ComputeLocalToWorldTransform(0),
                UsdPhysics.CollisionAPI(bench).GetCollisionEnabledAttr().Get(),
                UsdGeom.Cube(bench).GetSizeAttr().Get(), self.cell.signature())

    def platform(self):
        return None

    def _attach(self):
        self.reader = omni.physics.tensors.create_simulation_view(
            "numpy", stage_id=self.context.get_stage_id(), backend="physx")
        self.reader.set_subspace_roots("/")
        self.body = self.reader.create_articulation_view(PANDA)
        if self.body is None or self.body.count != 1:
            self.body = None
            raise Fault("NO_PANDA", "该场景未提供唯一的 Panda 关节链")
        layout = self.body.shared_metatype
        names, links = list(layout.dof_names), list(layout.link_names)
        if not set(JOINTS) <= set(names) or "panda_hand" not in links:
            self.body = None
            raise Fault("JOINT_MISMATCH", "模型关节或手部名称与受测版本不符")
        self.arm = [names.index(name) for name in JOINTS]
        if not set(LINKS) <= set(links):
            raise Fault("MISSING_LINK", "模型缺少受测连杆", observed=links)
        self.link_indices = [links.index(n) for n in LINKS]
        self.cell.attach(self.reader)
        self.hand = links.index("panda_hand")
        self.fingers = [names.index(f"panda_finger_joint{i}") for i in (1, 2)]
        self.limits = self.body.get_dof_limits()[0, self.arm, :].tolist()
        self.speed = _vec(self.body.get_dof_max_velocities()[0, self.arm])

    def link_rows(self):
        """与关节角同时读取每段刚体的世界位姿。张量四元数保留原始 xyzw 顺序。"""
        transforms = self.body.get_link_transforms()[0]
        return [_vec(transforms[i]) for i in self.link_indices]

    def read_arm(self):
        """读取关节实测角、驱动目标及手部世界坐标。夹爪为移动副，单位单独标注。"""
        if self.body is None:
            self._attach()
        q = self.body.get_dof_positions()[0]
        dq = self.body.get_dof_velocities()[0]
        targets = self.body.get_dof_position_targets()[0]
        hand = self.body.get_link_transforms()[0, self.hand]
        if not all(np.isfinite(v).all() for v in (q, dq, targets, hand)):
            raise Fault("INVALID_READING", "关节观测存在非有限数值")
        return {"asset_sha256": self.asset_digest, "joints": JOINTS, "q_rad": _vec(q[self.arm]),
                "dq_rad_s": _vec(dq[self.arm]), "command_rad": _vec(targets[self.arm]),
                "limits_rad": self.limits, "speed_limits_rad_s": self.speed,
                "finger_positions_m": _vec(q[self.fingers]), "hand_position_m": _vec(hand[:3]),
                "hand_quaternion_wxyz": _vec(hand[[6, 3, 4, 5]])}

    def sample(self, epoch):
        state = self.status()
        if state == "stopped":
            self.reader = self.body = None
            return {"epoch": epoch, "physics_step": self.step_number(), "sim_time_s": 0.0,
                    "timeline": state, "objects": [], "reason": "Reset the Panda test before reading joints"}
        robot = self.read_arm()
        post = self.cell.read()
        return {"epoch": epoch, "physics_step": self.step_number(),
                "sim_time_s": round(float(SM.get_simulation_time()), 9), "timeline": state, "robot": robot,
                "contacts": self.cell.evidence(), "obstacle": post, "rmpflow": self.rmp_info,
                "objects": [{"path": PANDA, "type": "articulation", "position_m": [0, 0, 0]},
                            {"path": PANDA + "/panda_hand", "type": "link",
                             "position_m": robot["hand_position_m"]},
                            {"path": BASE + "/Post", "type": "kinematic", "position_m": post["center_m"],
                             "dimensions_m": post["size_m"]}]}

    def send_arm(self, command):
        """只提交关节驱动目标。物理引擎继续计算惯性、重力与接触产生的真实关节位置。"""
        targets = self.body.get_dof_position_targets().copy()
        targets[0, self.arm] = command
        self.body.set_dof_position_targets(targets, np.array([0], dtype=np.uint32))

    def send_servo(self, command, velocities, width):
        """双通道位置、速度目标均由控制器生成。手指使用总宽的一半作为主动指位移。"""
        indices = np.array([0], dtype=np.uint32)
        targets = self.body.get_dof_position_targets().copy()
        speeds = self.body.get_dof_velocity_targets().copy()
        targets[0, self.arm] = command
        speeds[0, self.arm] = velocities
        if self.scene in {"pick", "tea", "pour"}:
            targets[0, self.fingers[0]] = width/2
        self.body.set_dof_position_targets(targets, indices)
        self.body.set_dof_velocity_targets(speeds, indices)

    def velocity_targets(self):
        return _vec(self.body.get_dof_velocity_targets()[0, self.arm])

    def stop_servo(self):
        """清除非零前馈速度，不改变当前测量角或夹持状态。"""
        speeds = self.body.get_dof_velocity_targets().copy()
        speeds[0, self.arm] = 0.
        self.body.set_dof_velocity_targets(speeds, np.array([0], dtype=np.uint32))
