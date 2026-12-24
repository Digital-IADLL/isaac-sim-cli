"""固定水量的初态和观测格式。只提供几何与编码约定，物理验收由独立进程完成。"""

import math

from geometry.tea import POT


COUNT = 3443
SPACING = .004
WATER = "/World/SimCtl/Water"
FORMAT = "xyz_um_i32le_zlib_v1"


def seed():
    """以旧项目的 4 毫米点阵装壶。固定顺序，粒子一经初始化只受物理引擎控制。"""
    for layer in range(11):
        for i in range(-10, 11):
            for j in range(-10, 11):
                x, y = i*SPACING, j*SPACING
                if x*x+y*y < .040**2:
                    yield (POT[0]+x, POT[1]+y, POT[2]+.017+SPACING*layer)


def in_cup(x, y, z):
    """判断杯局部坐标中的粒心。40 片直壁的内切平面到中轴的距离小于顶点半径。"""
    t = math.pi/40
    face = round(math.atan2(y, x)/(2*t))*2*t
    return .012 <= z < .092 and x*math.cos(face)+y*math.sin(face) < .060*math.cos(t)
