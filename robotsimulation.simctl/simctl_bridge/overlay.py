"""Panda 测试视口中的非物理引导线。七轴使用已复验的正运动学路径，旧单轴仍按旋转圆弧绘制。"""

import math

import carb


class Overlay:
    def __init__(self):
        self.draw = None
        self.reference = []
        self.actual = []
        try:
            from isaacsim.util.debug_draw import _debug_draw
            self.draw = _debug_draw.acquire_debug_draw_interface()
        except Exception as exc:
            carb.log_warn(f"[SimCtl] Debug preview unavailable {exc}")

    def clear(self):
        self.reference.clear()
        self.actual.clear()
        if self.draw:
            self.draw.clear_lines()

    def _segments(self, points, color, width, stride=1):
        # 线段由独立调试渲染器绘制，不在 USD 场景中生成几何或碰撞体。
        if self.draw and len(points) > 1:
            left, right = points[:-1:stride], points[1::stride]
            self.draw.draw_lines(left, right, [color] * len(left), [width] * len(left))

    def preview(self, plan):
        self.clear()
        x, y, z = plan["start"]["hand_position_m"]
        if plan.get("kind") == "tea":
            # 茶壶参考和实测统一跟踪壶底中心。杯上方的绿色小环是独立的壶嘴对准目标。
            from geometry.tea import DEST, PIVOT
            from planning.tea_route import position
            n = sum(plan["spans"])
            self.reference = [(*position(plan["controls"], plan["spans"], k), DEST[2]) for k in range(n+1)]
            self._ring(plan.get("pivot_m", PIVOT), (.08, .88, .33, 1.), radius=.015)
            x, y, z = plan["start_payload"]["position_m"]
        elif plan.get("kind") in {"pose", "pick", "grip"}:
            # 橙色虚线仅标记任务空间参考。反馈控制的蓝色实测路径可能偏离连线。
            self.reference = [(x, y, z)]
            for phase in plan["phases"]:
                a, b = self.reference[-1], tuple(phase["hand_m"])
                if math.dist(a, b) > .001:
                    self.reference.extend(tuple(u+(v-u)*k/24 for u, v in zip(a, b)) for k in range(1, 25))
            if plan.get("kind") == "pick":
                # 目标圆覆盖方块外接圆，放下后仍能在视口分辨落点。
                self._ring((*plan["request"]["to"], .004), (.10, .88, .35, 1.), radius=.044)
        elif plan.get("kind") == "panda7":
            self.reference = [tuple(v) for v in plan["hand_path_m"]]
        else:
            origin = plan["start"]["q_rad"][0]
            for q in plan["reference_rad"]:
                c, s = math.cos(q - origin), math.sin(q - origin)
                self.reference.append((x * c - y * s, x * s + y * c, z))
        self.actual = [(x, y, z)]
        # 按固定时间间隔取样为虚线，另用圆环标出预期终点。
        step = max(1, (len(self.reference) - 1) // 24)
        self._segments(self.reference[::step], (1.0, 0.68, 0.02, 1.0), 4.0, 2)
        # 手部坐标原点在模型内部，辅助的台面投影在手掌遮挡时仍能显示行程。
        flat = [(x, y, 0.003) for x, y, _ in self.reference[::step]]
        self._segments(flat, (1.0, 0.68, 0.02, 1.0), 4.0, 2)
        if len(plan.get("segments", [])) == 2:
            self._ring(self.reference[plan["segments"][0]["steps"]], (.44, 1., .23, 1.))
        self._target()

    def _ring(self, position, color, radius=.02):
        x, y, z = position
        ring = [(x+radius*math.cos(k*math.pi/10), y+radius*math.sin(k*math.pi/10), z) for k in range(21)]
        self._segments(ring, color, 3.)

    def _target(self):
        x, y, z = self.reference[-1]
        ring = [(x + 0.019 * math.cos(i * math.pi / 10), y + 0.019 * math.sin(i * math.pi / 10), z)
                for i in range(21)]
        self._segments(ring, (1.0, 0.65, 0.06, 1.0), 3.5)
        self._segments([(u, v, 0.003) for u, v, _ in ring], (1.0, 0.65, 0.06, 1.0), 3.5)
        guide = [(x, y, 0.006 + (z - 0.006) * k / 20) for k in range(21)]
        self._segments(guide, (1.0, 0.70, 0.14, 0.7), 1.5, 2)

    def trace(self, point):
        p = tuple(point)
        if self.draw and self.actual and math.dist(self.actual[-1], p) >= 0.001:
            self._segments([self.actual[-1], p], (0.04, 0.52, 1.0, 1.0), 3.0)
            self._segments([(q[0], q[1], 0.006) for q in (self.actual[-1], p)],
                           (0.01, 0.55, 1.0, 1.0), 4.0)
            self.actual.append(p)
