"""在抓放工作台生成水平参考折线。适用于已标定的竖直手掌和受控直线运动的单柱。"""

import math

from geometry.clearance import PARK
from simctl.protocol import Fault


def intersects(a, b, center):
    """用线段参数区间判定是否穿过放大的柱子，防止只查端点遗漏中段。

    大于方块外接球的手腕包络占用约 X ±100、Y ±140 毫米。再加柱宽一半和
    20 毫米余量得到两个投影半宽。预览只限制参考，关节运动仍须在执行中检查。
    """
    lo, hi = 0., 1.
    for x, y, p, half in zip(a, b, center, (.150, .190), strict=True):
        if abs(y-x) < 1e-12:
            if abs(x-p) > half:
                return False
            continue
        left, right = sorted(((p-half-x)/(y-x), (p+half-x)/(y-x)))
        lo, hi = max(lo, left), min(hi, right)
    return lo <= hi


def sweep_margin(start, goal, previous, target):
    """剩余手掌水平线段与柱心扫过的线段做分离轴测试，单位米。

    两线段做差，再加上腕部和立柱的保留矩形。该凸多边形的边只可能平行于
    世界轴或两条线段，检查这四类法线即可。负值或零表示保留区有交集。
    不假设两者会按某个精确时刻相遇，柱子即使最终离开路线，穿越途中也会触发。
    这里只作前瞻停机，实测时另查每根连杆、负载与真实接触。
    """
    a, b, c, d = (p[:2] for p in (start, goal, previous, target))
    axes = [(1., 0.), (0., 1.)]
    for p, q in ((a, b), (c, d)):
        x, y = p[1]-q[1], q[0]-p[0]
        size = math.hypot(x, y)
        if size > 1e-12:
            axes.append((x/size, y/size))
    gaps = []
    for x, y in axes:
        m, n, u, v = (x*i+y*j for i, j in (a, b, c, d))
        reserve = .150*abs(x)+.190*abs(y)
        gaps.append(max(min(m, n)-max(u, v), min(u, v)-max(m, n))-reserve)
    return max(gaps)


def route(task, start, goal, ticks, solver):
    """返回各段端点、参考步数和求解记录。绕行阶段只使用限定在工位内侧的折点。"""
    center = task["obstacle"]["center_m"][:2]
    if (math.dist(center, PARK) < 1e-5
            or ("continuation" in task and not intersects(start[:2], goal[:2], center))):
        # 受阻后柱子也可能已撤走。仍从实测点重求，原轨迹从不恢复。
        return [("carry", goal, ticks, solver(start[:2], goal[:2], ticks))]
    # 只有在手掌已处于方块上方，起终点分居立柱两侧时才允许此模板，避免接近阶段穿柱。
    if (math.dist(task["start"]["hand_position_m"], start) > .008
            or (start[1]-center[1])*(goal[1]-center[1]) >= 0
            or not intersects(start[:2], goal[:2], center)):
        raise Fault("POST_ACTIVE", "仅支持从上轮撤离点跨柱搬运，其他情况请先停放立柱")
    if task["request"].get("route", "direct") == "direct":
        raise Fault("LOAD_PATH_BLOCKED", "直达参考穿过立柱保留区，未下发动作，可选择 --route auto",
                    source_m=start, goal_m=goal, post_m=task["obstacle"]["center_m"], footprint_m=[.15, .19])
    x = round(center[0]-.17, 7)
    path = [start, [x, start[1], start[2]], [x, goal[1], start[2]], goal]
    legs = list(zip(path, path[1:]))
    lengths = [math.dist(a, b) for a, b in legs]
    if (not .32 <= x <= .42 or min(lengths) < .06
            or any(intersects(a[:2], b[:2], center) for a, b in legs)):
        raise Fault("NO_LOAD_ROUTE", "抓放工位没有符合参考间距和最小段长的已标定路线")
    # 每段从静止到静止。用距离的平方根分配时间，避免短段因时间过短触发很高的加速度。
    scales = [math.sqrt(d) for d in lengths]
    parts = [round(ticks*s/sum(scales)) for s in scales[:2]]
    parts.append(ticks-sum(parts))
    return [(name, b, n, solver(a[:2], b[:2], n))
            for name, (a, b), n in zip(("carry_in", "carry_pass", "carry"), legs, parts, strict=True)]
