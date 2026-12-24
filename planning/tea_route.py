"""空壶的等时间路线对照。OSQP 直接求两个水平坐标，不预设优化后的拐点或速度。"""

import math

from geometry.tea import DEST, OUTER_X, POST, SIZE
from simctl.protocol import Fault


def spans(seconds):
    """前后短段各 25%，中间跨柱段 50%。两种路线都保留相同的时间预算。"""
    return [15*seconds, 30*seconds, 15*seconds]


def _row(dimension, leg, i, factors):
    # 每轴 3 段、每段 6 个控制点。共 36 个变量，满足现有求解器的维度限制。
    begin = 18*dimension+6*leg+i
    v = [0.]*36
    v[begin:begin+len(factors)] = factors
    return v


def model(start, seconds):
    """三段五次 Bézier 曲线，约束控制点落在柱外凸区域，并令相邻位置、速度、加速度连续。

    外侧通道按茶壶和手掌共同留量。首尾段在柱的两侧，跨越段则限制 X。
    凸包性质保证参考曲线也在各自通道内，真实连杆与壶体仍须逐步核验。
    """
    h = [n/60 for n in spans(seconds)]
    p, a, lo, hi = [[0.]*36 for _ in range(36)], [], [], []

    def bound(row, lower, upper):
        a.append(row)
        lo.append(lower)
        hi.append(upper)

    # 最小化加权速度、加速度控制点平方和。它是平滑代价的上界，不能视为真实能耗。
    # 整体乘 0.01 可使二次项和位置约束在类似量级，改善迭代收敛，不改变最优点或约束。
    for d, limits in enumerate((((.42, .695), (.656, .695), (.42, .695)),
                                ((-.265, -.195), (-.265, .265), (.195, .265)))):
        for j, dt in enumerate(h):
            for i in range(6):
                lower, upper = limits[j]
                if j == 0 and i < 3:
                    lower = upper = start[d]
                if j == 2 and i >= 3:
                    lower = upper = DEST[d]
                bound(_row(d, j, i, [1.]), lower, upper)
            derivatives = (([-5/dt, 5/dt], .29, .35), ([20/dt**2, -40/dt**2, 20/dt**2], .70, 1.))
            for coeff, cap, weight in derivatives:
                count = 7-len(coeff)
                for i in range(count):
                    v = _row(d, j, i, coeff)
                    if len(coeff) == 3:
                        bound(v, -cap, cap)
                    indices = [k for k, value in enumerate(v) if value]
                    for k in indices:
                        for l in indices:
                            p[k][l] += .02*weight*dt/count*(v[k]*v[l])
            # 五次位置的导数为四次曲线。全段导数控制点可能远大于真实峰值，
            # 例如首尾静止的单段有 5 倍平均速度的控制点，实际峰值仅 1.875 倍。
            # 在中点细分一次，分别约束左右两段的控制点，保留全时域的分量限速保证。
            velocity = [_row(d, j, i, [-5/dt, 5/dt]) for i in range(5)]
            while velocity:
                bound(velocity[0], -.29, .29)
                if len(velocity) > 1:
                    bound(velocity[-1], -.29, .29)
                velocity = [[(x+y)*.5 for x, y in zip(left, right)]
                            for left, right in zip(velocity, velocity[1:])]
        for j in range(2):
            for order, coeff in enumerate(([1.], [-1., 1.], [1., -2., 1.])):
                left = _row(d, j, 5-order, [x/h[j]**order for x in coeff])
                right = _row(d, j+1, 0, [x/h[j+1]**order for x in coeff])
                bound([x-y for x, y in zip(left, right)], 0., 0.)
    return {"P": p, "q": [0.]*36, "A": a, "l": lo, "u": hi, "offset": 0.}


def position(controls, ticks, step):
    """按累计物理步取参考。反程调用时用总步数减去当前步，沿同一条曲线返回。"""
    for leg, n in enumerate(ticks):
        if step <= n:
            u = step/n
            pts = controls[leg]
            return [sum(math.comb(5, i)*u**i*(1-u)**(5-i)*pt[d] for i, pt in enumerate(pts))
                    for d in range(2)]
        step -= n
    raise ValueError("水平参考步超出时间范围")


def route(start, args, solve):
    mode, seconds = args["route"], args["seconds"]
    ticks = spans(seconds)
    if mode == "direct":
        # 起点和终点分居立柱两侧。在 Y=0 截面检查壶底中心是否已经落在柱内。
        s = (POST[1]-start[1])/(DEST[1]-start[1])
        x = start[0]+s*(DEST[0]-start[0])
        if 0 <= s <= 1 and abs(x-POST[0]) <= SIZE[0]/2:
            raise Fault("TEA_PATH_BLOCKED", "直达路线穿过立柱，已拒绝预览",
                        at_m=[x, POST[1], DEST[2]], start_m=start, end_m=list(DEST[:2]), fraction=s)
        raise Fault("UNVERIFIED_PLAN", "当前直线不在已标定实验范围内")
    if mode == "legacy":
        points = [start, [OUTER_X, start[1]], [OUTER_X, DEST[1]], list(DEST[:2])]
        # 保留旧三段途经点和每段起止静止的性质，两组都接入同一 60 Hz 反馈控制器。
        distance = max(math.dist(a, b)*60/n for a, b, n in zip(points, points[1:], ticks))
        if distance*1.875 > .29:
            raise Fault("INFEASIBLE_PLAN", "旧途经点参考速度超限，请延长单程时间")
        return {"spans": ticks, "controls": [[a]*3+[b]*3 for a, b in zip(points, points[1:])]}
    qp = model(start, seconds)
    answer = solve(qp)
    if answer["verification"]["verdict"] != "passed":
        raise Fault("UNVERIFIED_PLAN", "求解证据检查未通过")
    if answer["solution"]["status"] != "solved":
        raise Fault("INFEASIBLE_PLAN", "给定时长下没有可行的茶壶参考，保持原地",
                    model=qp, **answer)
    x = answer["solution"]["x"]
    controls = [[[x[i], x[i+18]] for i in range(j*6, j*6+6)] for j in range(3)]
    return {"spans": ticks, "controls": controls, "optimization": {"model": qp, **answer}}
