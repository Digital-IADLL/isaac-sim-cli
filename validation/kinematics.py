"""独立几何复算。只复用受测资产参数，不调用规划器的矩阵乘法、投影或路线搜索。"""

import math

from geometry.panda import BOUNDS, LINKS


def _mul(a, b):
    w, x, y, z = a
    u, i, j, k = b
    return (w*u-x*i-y*j-z*k, w*i+x*u+y*k-z*j, w*j+y*u+z*i-x*k, w*k+z*u+x*j-y*i)


def transform(pose, xyz):
    """把局部点旋转、平移到世界坐标，位姿按位置和 wxyz 四元数组成。"""
    p, rotation = pose
    w, x, y, z = rotation
    _, a, b, c = _mul(_mul(rotation, (0., *xyz)), (w, -x, -y, -z))
    return p[0]+a, p[1]+b, p[2]+c


def _advance(pose, xyz, fixed, turn):
    # 单位四元数按父系、局部固定旋转、关节旋转依次相乘。
    h = fixed * math.pi / 4
    q = _mul(pose[1], (math.cos(h), math.sin(h), 0., 0.))
    return transform(pose, xyz), _mul(q, (math.cos(turn/2), 0., 0., math.sin(turn/2)))


def chain(row, fingers):
    """独立按资产设计尺寸复原 7 个转轴、手掌和两根手指。旋转内部统一按 wxyz 排列。"""
    links = [((0., 0., 0.), (1., 0., 0., 0.))]
    chain_mm = ((0, 0, 333, 0), (0, 0, 0, -1), (0, -316, 0, 1), (82.5, 0, 0, 1),
                (-82.5, 384, 0, -1), (0, 0, 0, 1), (88, 0, 0, 1))
    for angle, (x, y, z, turn) in zip(row, chain_mm, strict=True):
        links.append(_advance(links[-1], (x/1000, y/1000, z/1000), turn, angle))
    hand = _advance(links[-1], (0, 0, .107), 0, -math.pi/4)
    links.append(hand)
    for opening in (fingers[0], -fingers[1]):
        links.append((transform(hand, (0, opening, .0584)), hand[1]))
    return links


def pose_error(a, b):
    """四元数 q 与 −q 描述同一姿态。返回世界位置偏差和最短角偏差。"""
    q, r = a[1], b[1]
    cosine = abs(sum(x*y for x, y in zip(q, r))) / (math.hypot(*q) * math.hypot(*r))
    return math.dist(a[0], b[0]), 2*math.acos(min(1., cosine))


def tensor_pose(row):
    if abs(math.hypot(*row[3:])-1) > 1e-4:
        raise ValueError("非单位四元数")
    return row[:3], (row[6], *row[3:6])


def _gap(p, x, y, z, hx, hy, hz):
    # 两区间互相分离的距离。若某轴重叠，该轴对欧氏间距的贡献为零。
    dx = max(0., x-hx-p[3], p[0]-x-hx)
    dy = max(0., y-hy-p[4], p[1]-y-hy)
    dz = max(0., z-hz-p[5], p[2]-z-hz)
    return math.hypot(dx, dy, dz)


def separation(poses, obstacle, *, post_only=False, include_post=True):
    """独立投影八个角点求世界极值，输出本步外部障碍间距下界。"""
    x, y, z = obstacle
    best = (math.inf, "", "")
    for index, ((a, b, c, d, e, f), pose) in enumerate(zip(BOUNDS, poses, strict=True)):
        vertices = [transform(pose, (i, j, k)) for i in (a, d) for j in (b, e) for k in (c, f)]
        axes = list(zip(*vertices))
        p = [min(col) for col in axes] + [max(col) for col in axes]
        link = LINKS[index]
        if include_post:
            best = min(best, (_gap(p, x, y, z, .03, .03, .2125), link, "post"))
        if post_only:
            continue
        best = min(best, (_gap(p, -.65, .56, .035, .04, .04, .065), link, "probe"))
        if index:
            best = min(best, (p[2]+.002, link, "bench"))
    return best


def projected_post(poses, post, half=(.03, .03, .2125)):
    """独立枚举外包盒八个角点，在世界轴、局部轴和两组边的法向上复算分离量。"""
    basis = [(1., 0., 0.), (0., 1., 0.), (0., 0., 1.)]
    x, y, z = post
    a, b, c = half
    column = [(x+i, y+j, z+k) for i in (-a, a) for j in (-b, b) for k in (-c, c)]
    best = math.inf
    for params, pose in zip(BOUNDS, poses, strict=True):
        a, b, c, d, e, f = params
        vertices = [transform(pose, (i, j, k)) for i in (a, d) for j in (b, e) for k in (c, f)]
        axes = [transform(((0., 0., 0.), pose[1]), axis) for axis in basis]
        cross = [(b*r-c*q, c*p-a*r, a*q-b*p) for a, b, c in axes for p, q, r in basis]
        lower = -math.inf
        for direction in basis + axes + cross:
            length = math.hypot(*direction)
            if length <= 1e-7:
                continue
            u, v, w = [x/length for x in direction]
            arm = [u*i+v*j+w*k for i, j, k in vertices]
            fixed = [u*i+v*j+w*k for i, j, k in column]
            lower = max(lower, min(arm)-max(fixed), min(fixed)-max(arm))
        best = min(best, lower)
    return best


def block_separation(block, obstacle):
    """独立旋转方块八个顶点，用世界极值复核与立柱、校准块及支承面的间距。"""
    body = block["position_m"], block["wxyz"]
    edge = (-.025, .025)
    vertices = [transform(body, (i, j, k)) for i in edge for j in edge for k in edge]
    axes = list(zip(*vertices))
    bounds = [min(col) for col in axes] + [max(col) for col in axes]
    return min(_gap(bounds, *obstacle, .03, .03, .2125),
               _gap(bounds, -.65, .56, .035, .04, .04, .065)), bounds[2]+.002
