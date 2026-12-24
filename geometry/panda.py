"""从远端 6.3 默认 Panda 的关节框架和物理网格提取的几何量。坐标系右手，单位米、弧度。"""

import math


ASSET = "a5b1e44f5dfc9a0f337d18ce900532f005595d82dfd9ab337a20761c1d07defc"
JOINTS = tuple(f"panda_joint{i}" for i in range(1, 8))
LINKS = tuple(f"panda_link{i}" for i in range(8)) + ("panda_hand", "panda_leftfinger", "panda_rightfinger")
HAND = 8
# 当前 6.3 凸包在静止初态也会上报这两对结构件接触，均在配套 Franka XRDF 的忽略表内。
# 严格限定在这两对。相邻父子由 PhysX 自行处理，闭合双指保留作接触通路的实测对照。
STRUCTURAL_FILTERS = (("panda_link5", "panda_link7"), ("panda_link6", "panda_hand"))

# 将 USD 两侧关节框架合并。先在父坐标平移，再绕局部 X 转 0 或 ±90°，最后绕新 Z 轴转关节角。
# 数据取自 physics.usda 的 localPos 与 localRot。USD 中原始轴为 X，不能直接当成世界 X。
FRAMES = (
    (0., 0., .333, 0), (0., 0., 0., -1), (0., -.316, 0., 1),
    (.0825, 0., 0., 1), (-.0825, .384, 0., -1), (0., 0., 0., 1), (.088, 0., 0., 1),
)
# 每个碰撞网格顶点转入对应刚体局部空间，沿各轴向外取整到毫米并保留余量。
# 元组为 xmin,ymin,zmin,xmax,ymax,zmax。包含闭合夹爪的两个独立移动副。
BOUNDS = (
    (-.156, -.096, -.002, .073, .096, .142),
    (-.057, -.131, -.194, .057, .057, .057),
    (-.057, -.196, -.057, .057, .057, .131),
    (-.057, -.057, -.123, .139, .113, .057),
    (-.139, -.057, -.057, .057, .126, .113),
    (-.057, -.057, -.261, .057, .132, .054),
    (-.050, -.053, -.046, .134, .084, .058),
    (-.046, -.046, .050, .083, .083, .109),
    (-.034, -.106, -.028, .034, .103, .068),
    (-.012, -.002, -.002, .012, .028, .056),
    (-.012, -.028, -.002, .012, .002, .056),
)


def point(pose, xyz):
    """局部坐标转为世界坐标。姿态中依次存放原点及三个局部基向量在世界系的表达。"""
    p, u, v, w = pose
    x, y, z = xyz
    return tuple(p[i] + x * u[i] + y * v[i] + z * w[i] for i in range(3))


def _next(parent, shift, twist, turn):
    _, u, v, w = parent
    if twist:
        v, w = tuple(twist * a for a in w), tuple(-twist * a for a in v)
    c, s = math.cos(turn), math.sin(turn)
    x = tuple(c * a + s * b for a, b in zip(u, v))
    y = tuple(c * b - s * a for a, b in zip(u, v))
    return point(parent, shift), x, y, w


def forward(q, fingers=(0., 0.)):
    """固定基座的 11 个连杆世界姿态。分别传入两个移动副的位置，默认闭合。"""
    out = [((0., 0., 0.), (1., 0., 0.), (0., 1., 0.), (0., 0., 1.))]
    for angle, (x, y, z, twist) in zip(q, FRAMES, strict=True):
        out.append(_next(out[-1], (x, y, z), twist, angle))
    hand = _next(out[-1], (0., 0., .107), 0, -math.pi / 4)
    out.append(hand)
    for offset in (fingers[0], -fingers[1]):
        out.append((point(hand, (0., offset, .0584)), *hand[1:]))
    return out


def measured(link):
    """PhysX 的 [x,y,z,qx,qy,qz,qw] 张量行转为位姿。拒绝无效四元数。"""
    a, b, c, x, y, z, w = link
    if not all(math.isfinite(v) for v in link) or abs(x*x + y*y + z*z + w*w - 1) > 1e-4:
        raise ValueError("连杆实测姿态无效")
    return ((a, b, c), (1-2*(y*y+z*z), 2*(x*y+z*w), 2*(x*z-y*w)),
            (2*(x*y-z*w), 1-2*(x*x+z*z), 2*(y*z+x*w)),
            (2*(x*z+y*w), 2*(y*z-x*w), 1-2*(x*x+y*y)))


def orientation_error(left, right):
    """从相对旋转迹得到夹角，用于区分手掌方向误差与位置误差。"""
    trace = math.fsum(x*y for a, b in zip(left[1:], right[1:]) for x, y in zip(a, b))
    return math.acos(max(-1.0, min(1.0, (trace - 1) / 2)))
