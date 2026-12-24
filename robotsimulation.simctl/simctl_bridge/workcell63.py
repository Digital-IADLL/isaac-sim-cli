"""Panda 工作台物理对象和接触报告。只使用当前受管场景和当前物理引擎的张量。"""

import math

import numpy as np
from omni.physx import get_physx_simulation_interface
from omni.physx.bindings._physx import ContactEventType
from pxr import Gf, PhysicsSchemaTools, PhysxSchema, UsdGeom, UsdPhysics

from geometry.clearance import PARK, PLAN_PAD, POST_SIZE, PROBE_XY, Z_POST, boxes, closest
from geometry.panda import LINKS, STRUCTURAL_FILTERS, measured
from simctl.protocol import Fault
from .adapter63 import BASE, _vec


POST = BASE + "/Post"
PROBE = BASE + "/ContactProbe"
BENCH = BASE + "/Bench"


def _body(stage, path, center, dimensions, color, kinematic):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.)
    cube.AddTranslateOp().Set(Gf.Vec3d(*center))
    cube.AddScaleOp().Set(Gf.Vec3f(*dimensions))
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    prim = cube.GetPrim()
    UsdPhysics.CollisionAPI.Apply(prim)
    UsdPhysics.RigidBodyAPI.Apply(prim).CreateKinematicEnabledAttr().Set(kinematic)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr().Set(.05 if not kinematic else 1.)
    return prim


class Workcell:
    def __init__(self, stage, stage_id, panda, *, center=(*PARK, Z_POST), size=POST_SIZE, probe_xy=PROBE_XY,
                 color=(.85, .023, .025)):
        # 茶壶对照沿用历史柱尺寸。普通运动试验仍沿用原停放位和红色移动柱。
        self.center, self.size, self.probe_xy = center, size, probe_xy
        self.stage, self.stage_id, self.panda = stage, stage_id, panda
        # 只在受管匿名舞台启用连杆间接触。官方源资产保留自身默认值。
        root = stage.GetPrimAtPath(panda)
        PhysxSchema.PhysxArticulationAPI.Apply(root)
        self.self_collisions = root.GetAttribute("physxArticulation:enabledSelfCollisions")
        if not self.self_collisions or not self.self_collisions.Set(True):
            raise Fault("CONTACT_UNAVAILABLE", "当前资产不能启用连杆间接触")
        for source, target in STRUCTURAL_FILTERS:
            body = stage.GetPrimAtPath(panda+"/"+source)
            relation = UsdPhysics.FilteredPairsAPI.Apply(body).CreateFilteredPairsRel()
            relation.AddTarget(stage.GetPrimAtPath(panda+"/"+target).GetPath())
        self.closed_pair = {panda + "/panda_leftfinger", panda + "/panda_rightfinger"}
        self.indices = np.array([0], dtype=np.uint32)
        self.post = self.probe = None
        self.load = None
        self.reset()
        column = _body(stage, POST, center, size, (.92, .135, .038), True)
        # 本构建的运动学刚体张量会移动，但视口保留其初始 USD 变换。碰撞体保持物理属性，
        # 单独用无碰撞的显示几何跟随每步实测中心，禁止把发出的目标位置当成已到达的位置。
        UsdGeom.Imageable(column).MakeInvisible()
        visible = UsdGeom.Cube.Define(stage, BASE + "/PostVisual")
        visible.CreateSizeAttr(1.)
        self.display = visible.AddTranslateOp()
        self.display.Set(Gf.Vec3d(*center))
        visible.AddScaleOp().Set(Gf.Vec3f(*size))
        visible.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        self.displayed = tuple(center)
        # 远角浅绿块在 120 步初始化期间落到台面，提供真实接触的阳性对照。
        # 校验块仅可接触台面。缺少这对事件，七轴试验不允许开始。
        probe = _body(stage, PROBE, (*probe_xy, .049), (.036,)*3, (.12, .74, .41), False)
        self.report_paths = [str(p.GetPath()) for p in (column, probe)] + [panda+"/"+n for n in LINKS]
        for name in self.report_paths:
            prim = stage.GetPrimAtPath(name)
            if not prim or not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                raise Fault("MISSING_BODY", "检测到未绑定的接触对象", path=name)
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.)
        self.subscription = get_physx_simulation_interface().subscribe_contact_report_events(self._contacts)

    def reset(self):
        self.hits = self.finger_hits = self.forbidden = 0
        self.pairs = []
        self.failed = ""
        self.slide = None
        self.post = self.probe = None

    def attach(self, reader):
        self.post = reader.create_rigid_body_view(POST)
        self.probe = reader.create_rigid_body_view(PROBE)
        if self.post.count != 1 or self.probe.count != 1:
            raise Fault("MISSING_BODY", "立柱或接触校验块缺失")

    def _contacts(self, headers, data):
        """回调可能早于 next_update_async。只保存路径和计数，禁止在回调里推进物理。"""
        try:
            for h in headers:
                if h.stage_id != self.stage_id or h.type == ContactEventType.CONTACT_LOST:
                    continue
                actors = [str(PhysicsSchemaTools.intToSdfPath(v)) for v in (h.actor0, h.actor1)]
                shapes = [str(PhysicsSchemaTools.intToSdfPath(v)) for v in (h.collider0, h.collider1)]
                if {PROBE, BENCH}.issubset(actors+shapes):
                    self.hits += 1
                    continue
                # 抓取舞台增列负载与台面、指垫的接触，由执行器按阶段核对。空载规则不变。
                if self.load and self.load.contact(actors, shapes, h, data):
                    continue
                # 仅允许两根闭合手指彼此接触。手指碰到其他连杆、台面或立柱仍属禁碰。
                if self.closed_pair == set(actors):
                    self.finger_hits += 1
                    continue
                if any(s.startswith(BASE + "/") for s in actors+shapes):
                    self.forbidden += 1
                    if len(self.pairs) < 8:
                        self.pairs.append({"actors": actors, "colliders": shapes,
                                           "event": str(h.type), "points": int(h.num_contact_data)})
        except Exception as exc:
            self.failed = str(exc)[:180] or type(exc).__name__

    def evidence(self):
        enabled = bool(self.self_collisions.Get())
        return {"calibrated": bool(self.subscription is not None and self.hits and enabled
                                   and self.finger_hits and not self.failed),
                "probe_hits": self.hits, "closed_finger_hits": self.finger_hits,
                "self_collisions": enabled, "structural_filters": [list(pair) for pair in STRUCTURAL_FILTERS],
                "forbidden_count": self.forbidden, "pairs": list(self.pairs),
                "error": self.failed or None}

    def signature(self):
        """只读固定属性。运行中的动态位姿取自 PhysX，不以 USD 初始值充当实测。"""
        visual = self.display.GetAttr().GetPrim()
        if (not visual or visual.HasAPI(UsdPhysics.CollisionAPI) or visual.HasAPI(UsdPhysics.RigidBodyAPI)
                or tuple(self.display.Get()) != self.displayed):
            return None
        result = [self.self_collisions.Get(), (UsdGeom.Cube(visual).GetSizeAttr().Get(), tuple(visual.GetAttribute("xformOp:scale").Get()),
                   UsdGeom.Imageable(visual).ComputeVisibility())]
        for path in self.report_paths:
            body = self.stage.GetPrimAtPath(path)
            if not body or not body.HasAPI(PhysxSchema.PhysxContactReportAPI):
                return None
            result.append((path, PhysxSchema.PhysxContactReportAPI(body).GetThresholdAttr().Get(),
                           UsdPhysics.RigidBodyAPI(body).GetRigidBodyEnabledAttr().Get()))
            if path.startswith(self.panda + "/"):
                rel = body.GetRelationship("physics:filteredPairs")
                result.append(tuple(rel.GetTargets()) if rel else ())
            if path in (POST, PROBE):
                result.append((UsdPhysics.CollisionAPI(body).GetCollisionEnabledAttr().Get(),
                               UsdPhysics.RigidBodyAPI(body).GetKinematicEnabledAttr().Get(),
                               UsdGeom.Cube(body).GetSizeAttr().Get(),
                               tuple(body.GetAttribute("xformOp:scale").Get())))
        return tuple(result)

    def read(self):
        raw = self.post.get_transforms()[0]
        witness = self.probe.get_transforms()[0, :3]
        if (not np.isfinite(raw).all() or abs(float(raw[2])-self.center[2]) > 1e-5
                or max(map(abs, raw[3:6])) > 1e-5 or abs(abs(float(raw[6]))-1.) > 1e-5):
            raise Fault("OBSTACLE_INVALID", "立柱高度、姿态或读数异常")
        if not np.isfinite(witness).all() or math.dist(witness, (*self.probe_xy, .016)) > .009:
            self.failed = "contact probe outside calibration envelope"
        center = _vec(raw[:3])
        if tuple(center) != self.displayed:
            self.display.Set(Gf.Vec3d(*center))
            self.displayed = tuple(center)
        return {"center_m": center, "size_m": list(self.size)}

    def _target(self, xy):
        return np.array([[*xy, Z_POST, 0., 0., 0., 1.]], dtype=np.float32)

    def place(self, xy, links):
        """只在暂停时重新布置。检查终点与全臂间距，并立即读回引擎位置。"""
        if closest(boxes([measured(link) for link in links]), xy)[0] < .04:
            raise Fault("PLACEMENT_BLOCKED", "新位置过于接近当前机器人，立柱未移动")
        self.slide = None
        self.post.set_transforms(self._target(xy), self.indices)
        self.post.set_kinematic_targets(self._target(xy), self.indices)
        if math.dist(self.read()["center_m"][:2], xy) > 1e-5:
            raise Fault("OBSTACLE_INVALID", "立柱位置未得到物理引擎确认")

    def begin_slide(self, xy, steps):
        if self.slide is not None:
            raise Fault("BUSY", "上一次立柱移动尚未结束")
        start = self.read()["center_m"][:2]
        if not .001 <= math.dist(start, xy) <= .012*steps:
            raise Fault("SLIDE_LIMIT", "总位移至少 1 毫米且单步不得超过 12 毫米")
        event = {"from_m": start, "to_m": list(xy), "steps": steps}
        # sent 仅供物理循环计算插值，受理时不能给出任何实测完成量。
        self.slide = {**event, "sent": 0}
        return event

    def advance(self, bounds):
        """每物理步仅写一次运动学目标。执行器在下一步用张量核对实际位移。"""
        if self.slide is None:
            return None
        s = self.slide
        s["sent"] += 1
        f = s["sent"]/s["steps"]
        xy = [a + f*(b-a) for a, b in zip(s["from_m"], s["to_m"])]
        # 即使任务已制动，外物也不能由试验接口主动推入上一帧测到的机器人包围盒。
        gap, who, other = closest(bounds, xy)
        if gap < PLAN_PAD:
            raise Fault("CLEARANCE_STOP", "立柱下一步过于接近当前机器人", gap_m=gap, link=who, object=other)
        self.post.set_kinematic_targets(self._target(xy), self.indices)
        if s["sent"] == s["steps"]:
            self.slide = None
        return xy

    def stop(self):
        self.slide = None
        if self.post is not None:
            self.post.set_kinematic_targets(self._target(self.read()["center_m"][:2]), self.indices)

    def close(self):
        self.subscription = None
