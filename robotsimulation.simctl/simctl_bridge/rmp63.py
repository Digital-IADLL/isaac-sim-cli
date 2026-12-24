"""隔离 Isaac Sim 6.3 的 cuMotion 调用。只有这个文件依赖 RobotSpec 和 RMPflow 版本接口。"""

import math

from pxr import UsdGeom

from geometry.panda import JOINTS
from simctl.protocol import Fault


def inspect(adapter, panda):
    """首次加载只读模型和工具坐标，失败时仍允许使用已验证的关节轨迹与诊断。"""
    try:
        import isaacsim.robot_motion.experimental.motion_generation as mg
        from isaacsim.robot_motion.cumotion import load_cumotion_supported_robot
        site = adapter.stage.GetPrimAtPath(panda + "/panda_hand/tool_center")
        local = UsdGeom.Xformable(site).GetLocalTransformation()
        offset = [float(v) for v in local.ExtractTranslation()]
        if math.dist(offset, [0., 0., .1034]) > 1e-6:
            raise ValueError("tool_center 不匹配")
        model = load_cumotion_supported_robot("franka")
        frames = list(model.robot_description.tool_frame_names())
        if set(model.controlled_joint_names) != set(JOINTS) or "panda_hand" not in frames:
            raise ValueError("cuMotion 模型与当前资产关节或工具名称不同")
        spec = mg.RobotSpec(joint_space=list(JOINTS), site_space=frames)
        return (model, spec), {"ready": True, "model": "franka", "site": "panda_hand",
                              "tool_center_local_m": offset, "control_hz": 60,
                              "obstacles": "external_step_monitor" if adapter.scene in {"pick", "tea", "pour"} else "parked_only",
                              "feedback": "measured_position"}
    except Exception as exc:
        return None, {"ready": False, "reason": str(exc)[:250], "type": type(exc).__name__}


class Policy:
    """一次确认只持有一个积分器。只有从实测起点初始化成功后才允许发送关节驱动目标。"""

    def __init__(self, adapter):
        import warp as wp
        from isaacsim.robot_motion.cumotion import CumotionWorldInterface, RmpFlowController
        if not adapter.rmp_model:
            raise Fault("RMP_UNAVAILABLE", "控制器模型未加载", diagnostic=adapter.rmp_info)
        self.wp = wp
        model, self.spec = adapter.rmp_model
        # 固定基座为世界原点。抓放工作台在参考路线与逐步外部监测中处理立柱移动。
        # 物块、台面和手指的接触由 PhysX 和独立监测器判断，物块不作排斥目标。
        self.world = CumotionWorldInterface()
        self.base = self._row((0., 0., 0.)), self._row((1., 0., 0., 0.))
        self._sync()
        self.controller = RmpFlowController(cumotion_robot=model, cumotion_world_interface=self.world,
                                            robot_spec=self.spec, tool_frame="panda_hand")
        # 空壶采用专用的初始肘姿，减小默认姿态对冗余自由度的回拉。其余工作台保留原参数。
        weight = .05 if adapter.scene in {"tea", "pour"} else 1.
        self.controller.get_rmp_flow_config().set_param("cspace_target_rmp/metric_scalar", weight)
        measured = self.spec.joint_state(names=list(JOINTS), positions=self._row(adapter.read_arm()["q_rad"]),
                                         as_robot_state=True)
        if not self.controller.reset(estimated_state=measured, t=0.):
            raise Fault("RMP_RESET", "RMPflow 无法从实测关节状态开始")

    def _sync(self):
        self.world.update_world_to_robot_root_transforms(poses=self.base)
        self.world.world_view.update()

    def _row(self, values):
        return self.wp.array([list(values)], dtype=self.wp.float32, device="cpu")

    @staticmethod
    def _ordered(names, values):
        if values is None or len(names) != 7 or set(names) != set(JOINTS):
            raise Fault("RMP_OUTPUT", "RMPflow 输出关节名称或数量不符")
        # 6.3 会原地复用输出张量。必须立即复制，并按资产关节名重排。
        out = dict(zip(names, values.numpy().reshape(-1).tolist(), strict=True))
        if not all(math.isfinite(v) for v in out.values()):
            raise Fault("RMP_OUTPUT", "RMPflow 输出包含非有限数值")
        return [out[k] for k in JOINTS]

    def advance(self, step, position, rotation):
        """step 是本次执行的累计物理步，从 1 开始。forward 接受时钟秒数，不能重复传入 dt。"""
        self._sync()
        target = self.spec.spatial_state(names=["panda_hand"], positions=self._row(position),
                                         orientations=self._row(rotation), as_robot_state=True)
        desired = self.controller.forward(setpoint_state=target, t=step/60)
        if desired is None or desired.joints is None:
            raise Fault("RMP_OUTPUT", "控制器未返回目标")
        joints = desired.joints
        return (self._ordered(joints.position_names, joints.positions),
                self._ordered(joints.velocity_names, joints.velocities))
