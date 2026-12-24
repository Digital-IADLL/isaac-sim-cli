"""固定试验工作台的保守间距。用外包盒做前置拦截，实际接触另查 PhysX 事件。"""

import math

from .panda import BOUNDS, LINKS, point


POST_SIZE = (.06, .06, .425)
PARK = (.65, -.56)
Z_POST = POST_SIZE[2] / 2
PROBE_XY = (-.65, .56)
PLAN_PAD = .025
STOP_PAD = .012
# 从各转轴到受影响物体任一点的路径长度上界，含手指长度和包围盒的边角。
# 对应相邻两次姿态间的弧长上界，防止采样点两侧通过、中间穿过障碍。
REACH = (1.54, 1.54, 1.16, 1.08, .68, .68, .51)
_EXTENTS = tuple((tuple((lo+hi)/2 for lo, hi in zip(b[:3], b[3:])),
                  tuple((hi-lo)/2 for lo, hi in zip(b[:3], b[3:]))) for b in BOUNDS)


def boxes(poses):
    """局部包围盒投影到世界三轴。每个局部半轴的绝对投影相加，得到世界盒半长。"""
    out = []
    for pose, (center, (a, b, c)) in zip(poses, _EXTENTS, strict=True):
        _, u, v, w = pose
        p = point(pose, center)
        half = tuple(a*abs(u[i]) + b*abs(v[i]) + c*abs(w[i]) for i in range(3))
        out.append((*p, *half))
    return out


def post_box(xy):
    return (*xy, Z_POST, POST_SIZE[0]/2, POST_SIZE[1]/2, Z_POST)


def box_gap(one, two):
    """正值为两盒欧氏间距下界。相交时返回负的最小轴向重叠量。"""
    dx = abs(one[0]-two[0])-one[3]-two[3]
    dy = abs(one[1]-two[1])-one[4]-two[4]
    dz = abs(one[2]-two[2])-one[5]-two[5]
    if max(dx, dy, dz) <= 0:
        return max(dx, dy, dz)
    return math.hypot(max(0., dx), max(0., dy), max(0., dz))


def closest(bounds, xy, *, include_post=True):
    """仅检查登记的外部物体，基座固定在台面，不能把该安装面记作碰撞。"""
    post = post_box(xy)
    witness = (*PROBE_XY, .035, .04, .04, .065)
    best = (float("inf"), "", "")
    for i, box in enumerate(bounds):
        if include_post:
            best = min(best, (box_gap(box, post), LINKS[i], "post"))
        best = min(best, (box_gap(box, witness), LINKS[i], "probe"))
        if i:
            best = min(best, (box[2]-box[5]+.002, LINKS[i], "bench"))
    return best


def _dot3(a, b):
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]


def projected_post(poses, xy):
    """有向连杆盒与轴对齐立柱的距离下界。任一单位轴上的分离量都是保守下界。

    手臂斜放时，世界外包盒的空角会遮住很大一部分可用空间。除世界坐标轴和
    局部坐标轴外，还检查两组棱的叉积。近乎平行的轴不参与放大，避免数值噪声。
    """
    return projected_box(poses, post_box(xy))


def projected_box(poses, post):
    """复用分离轴算法。post 是世界中心和三个半长，允许茶壶工作台使用原尺寸。"""
    best = (math.inf, "")
    for pose, (origin, half), link in zip(poses, _EXTENTS, LINKS, strict=True):
        center = point(pose, origin)
        delta = tuple(a-b for a, b in zip(center, post))
        axes = pose[1:]
        world = [(1., 0., 0.), (0., 1., 0.), (0., 0., 1.)]
        candidates = list(axes)+world
        for x, y, z in axes:
            candidates.extend(((0., z, -y), (-z, 0., x), (y, -x, 0.)))
        lower = -math.inf
        for axis in candidates:
            scale = math.hypot(*axis)
            if scale <= 1e-7:
                continue
            left = sum(w*abs(_dot3(axis, v)) for w, v in zip(half, axes))
            right = sum(w*abs(x) for w, x in zip(post[3:], axis))
            lower = max(lower, (abs(_dot3(delta, axis))-left-right)/scale)
        best = min(best, (lower, link))
    return best


def payload_clearance(pose, xy, edge=.05):
    """用实测方块的旋转投影求三轴半长。台面是合法的支承面，单独返回有符号底隙。

    例如方块绕竖轴转 45 度后 X 向半长约为 35 毫米，继续按 25 毫米估计会漏判。
    """
    center, *axes = pose
    half = [edge/2*sum(abs(axis[i]) for axis in axes) for i in range(3)]
    block = (*center, *half)
    external = min(box_gap(block, post_box(xy)), box_gap(block, (*PROBE_XY, .035, .04, .04, .065)))
    return external, center[2]-half[2]+.002


def half_sweep(a, b):
    """各关节单调的短区间内，任一点距较近端点的运动路程不超过全程上界的一半。"""
    return .5 * sum(r*abs(x-y) for r, x, y in zip(REACH, a, b, strict=True))
