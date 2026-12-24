"""空载 Panda 的有限绕行搜索。只选择关节空间折线，时间参数化交给 OSQP。"""

import math

from geometry.clearance import PLAN_PAD, boxes, closest, half_sweep
from geometry.panda import forward
from simctl.protocol import Fault
from .panda import MARGIN


def interpolate(a, b, s):
    return [x+(y-x)*s for x, y in zip(a, b, strict=True)]


def inside(row, limits):
    return all(lo + MARGIN <= q <= hi - MARGIN for q, (lo, hi) in zip(row, limits, strict=True))


def scan(a, b, post, fingers, pad, *, full=False):
    """在折线上取样并扣除半个采样区间的最坏扫掠。初始直达线保留最差值，绕行筛选遇阻可提前结束。"""
    count = max(2, math.ceil(half_sweep(a, b) / .006))
    margin = half_sweep(a, b) / count
    worst = (math.inf, "", "", 0)
    for i in range(count + 1):
        q = interpolate(a, b, i/count)
        d, link, obj = closest(boxes(forward(q, fingers)), post)
        worst = min(worst, (d-margin, link, obj, i))
        if not full and d - margin < pad:
            break
    return {"clear": worst[0] >= pad, "lower_m": worst[0], "link": worst[1], "object": worst[2],
            "fraction": worst[3] / count, "sweep_allowance_m": margin}


def _via_options(a, b, limits):
    """改变中间构型以抬肘、收臂或转腕。按附加关节行程排序，避免固定的世界坐标途经点。"""
    mid = interpolate(a, b, .5)
    options = []
    for amount in (.15, .25, .35, .48, .62, .78):
        for j2, j4, j6 in ((-1, 0, 0), (0, 1, 0), (-.5, .5, 0), (-.6, .6, .4),
                           (-1, -.25, .5), (0, 1, -.6), (.5, .9, .6)):
            q = mid.copy()
            q[1] += j2 * amount
            q[3] += j4 * amount
            q[5] += j6 * amount
            if inside(q, limits):
                options.append((math.dist(a, q) + math.dist(b, q), q))
    return sorted(options)


def _distance_limit(seconds):
    # 12 段控制点差分中，两端各有两个零。其余每个差值都受速度和相邻加速度限制。
    dv = .55 * seconds / 12
    da = 1.25 * seconds**2 / 132
    return sum(min(dv, da * max(0, min(i-1, 10-i))) for i in range(12))


def route(arm, goal, post, mode, seconds):
    """先尝试直达，再搜索单个中间构型。找不到候选只说明本次搜索预算内未找到。"""
    start, fingers = arm["command_rad"], arm["finger_positions_m"]
    for label, row in (("current", arm["q_rad"]), ("start", start), ("goal", goal)):
        d, link, obj = closest(boxes(forward(row, fingers)), post)
        if d < PLAN_PAD:
            raise Fault("ENDPOINT_BLOCKED", "端点间距不足，无法通过增加途经点解决",
                        endpoint=label, lower_m=d, link=link, object=obj)
    direct = scan(start, goal, post, fingers, PLAN_PAD, full=True)
    audit = {"mode": mode, "direct": direct, "tried": 0, "required_m": PLAN_PAD}
    if direct["clear"]:
        return [start, goal], {**audit, "chosen": "direct"}
    if mode == "direct":
        raise Fault("PATH_BLOCKED", "直接路线未通过扫掠检查，已拒绝预览", route=audit)

    max_span = _distance_limit(seconds / 2)
    for _, mid in _via_options(start, goal, arm["limits_rad"]):
        audit["tried"] += 1
        if max(max(abs(x-y) for x, y in zip(row, mid)) for row in (start, goal)) > max_span + 1e-8:
            continue
        # 额外保留控制滞后余量。最终时间参数化结果仍须通过独立进程的逐段检查。
        legs = []
        for a, b in ((start, mid), (mid, goal)):
            check = scan(a, b, post, fingers, PLAN_PAD + .021)
            if not check["clear"]:
                break
            legs.append(check)
        if len(legs) == 2:
            return [start, mid, goal], {**audit, "chosen": "via", "via_rad": mid, "legs": legs}
    raise Fault("NO_ROUTE", "当前时长和有限候选内未找到足够间距的路线", route=audit)
