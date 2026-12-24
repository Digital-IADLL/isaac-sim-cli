"""历史茶具的米制几何和实验基准。只共享资产与场景常量，不共享规划或评分计算。"""

# 茶壶坐标原点取底面中心，不能将非对称质心当成壶嘴的旋转原点。
POT = (.46, -.25, .006)
CUP = (.55, .25, 0.)
POST = (.43, 0., .17)
SIZE = (.10, .14, .34)
# 抓取中心沿原把手上移 6 毫米，给手掌下缘和把手上横梁留出净空，不改变碰撞几何。
HANDLE = (-.103, 0., .078)
SPOUT = (.120, 0., .094)
PAD = .1034
CUP_RADIUS = .060
CUP_HEIGHT = .092
MASS = .24
HANDLE_WIDTH = .022
COM = (-.008, 0., .050)
INERTIA = (.00065, .00090, .00085)

# 与旧茶具任务一致。壶嘴朝 +X，围绕 +Y 倾倒，目标比杯心靠近基座 25 毫米。
PIVOT = (.525, .25, .19)
TILT_DEG = 78.
OUTER_X = .656
DEST = (.43, .25, .18)
# 含把手、壶嘴与盖钮的局部保守包围盒，用于与柱身的逐步分离检查。
POT_BOUNDS = (-.116, -.062, 0., .121, .062, .127)


def landmarks(pot, cup):
    """同一步从自由刚体实测位姿计算把手和壶嘴，避免用壶底原点代替出水口。"""
    import math
    from .panda import measured, point

    w, i, j, k = pot["wxyz"]
    pose = measured([*pot["position_m"], i, j, k, w])
    mouth = point(pose, SPOUT)
    rim = [*cup["position_m"][:2], cup["position_m"][2]+cup["height_m"]]
    radius = math.dist(mouth[:2], rim[:2])
    return {"handle_m": list(point(pose, HANDLE)), "spout_m": list(mouth), "rim_center_m": rim,
            "radial_m": radius, "above_rim_m": mouth[2]-rim[2], "distance_to_rim_center_m": math.dist(mouth, rim),
            "over_opening": radius < cup["radius_m"] and mouth[2] > rim[2],
            "tilt_deg": math.degrees(math.acos(max(-1., min(1., pose[3][2]))))}
