"""独立审核 PBD 水粒子。仅消费世界系采样、同一步杯壶姿态和固定规格，不依赖 Kit 或 NumPy。"""

import base64
import binascii
import hashlib
import math
import struct
import zlib

from validation.handling import require, vector


COUNT = 3443
RULE = "pour-pbd-v1"


def _decode(frame):
    """每个粒心是三个小端 int32，单位微米。限制解压长度，拒绝截断、拼接和多余粒心。"""
    require(frame["format"] == "xyz_um_i32le_zlib_v1" and frame["source"] == "positions_unsmoothed"
            and frame["path"] == "/World/SimCtl/Water" and frame["type"] == "pbd_fluid"
            and frame["physics_hz"] == 240 and frame["ready"] is True and type(frame["count"]) is int and frame["count"] == COUNT
            and isinstance(frame["points"], str) and 0 < len(frame["points"]) <= 56000, "物理粒子来源、数量或格式错误")
    try:
        data = base64.b64decode(frame["points"], validate=True)
        dec = zlib.decompressobj()
        raw = dec.decompress(data, 12*COUNT+1)
    except (zlib.error, binascii.Error, ValueError) as exc:
        raise ValueError("粒子帧损坏") from exc
    require(len(raw) == 12*COUNT and dec.eof and not dec.unused_data and not dec.unconsumed_tail
            and hashlib.sha256(raw).hexdigest() == frame["sha256"], "粒子长度或摘要不符")
    return [(x*1e-6, y*1e-6, z*1e-6) for x, y, z in struct.iter_unpack("<iii", raw)]


def _to_local(origin, q):
    """几何判定使用容器的逆变换。杯子平移或旋转后，旧杯位的水不属于新杯。"""
    require(vector(origin, 3) and vector(q, 4) and abs(math.hypot(*q)-1.) < 1e-5, "容器变换缺失或不规范")
    w, i, j, k = (x/math.hypot(*q) for x in q)

    def local(p):
        x, y, z = p[0]-origin[0], p[1]-origin[1], p[2]-origin[2]
        return ((1-2*(j*j+k*k))*x+2*(i*j+w*k)*y+2*(i*k-w*j)*z,
                2*(i*j-w*k)*x+(1-2*(i*i+k*k))*y+2*(j*k+w*i)*z,
                2*(i*k+w*j)*x+2*(j*k-w*i)*y+(1-2*(i*i+j*j))*z)
    return local


def _ring(x, y, radius):
    # 内壁是正四十边形，直接用圆会高估两顶点间的容积。转到最近侧面的法向。
    half = math.pi/40
    theta = (math.atan2(y, x)+half) % (2*half)-half
    return math.hypot(x, y)*math.cos(theta) < radius*math.cos(half)


def _inside_pot(x, y, z):
    """按壶底、变径壶腹、壶肩和斜出水槽逐段判定，壶内残留单独报告。"""
    if .010 <= z < .1045:
        if z < .035:
            radius = .042+.010*(z-.007)/.028
        elif z < .070:
            radius = .052-.002*(z-.035)/.035
        else:
            radius = .050-.007*min(1., (z-.070)/.033)
        if _ring(x, y, radius):
            return True
    u = (x-.044)/.076
    return 0 <= u < 1 and abs(y) < .025-.008*u and .073+.021*u <= z < .103+.009*u


def partition(points, pot, cup_m, cup_q):
    """按粒心独占分类。洒出量只算已到桌面或落到桌面下方的外部粒子，悬空部分单列。"""
    cup = _to_local(cup_m, cup_q)
    kettle = _to_local(pot["position_m"], pot["wxyz"])
    counts = dict(cup=0, pot=0, spilled=0, transit=0, unknown=0)
    for p in points:
        x, y, z = cup(p)
        captured = .012 <= z < .092 and _ring(x, y, .060)
        retained = _inside_pot(*kettle(p))
        if captured and retained:
            raise ValueError("杯壶容积重叠")
        if captured:
            key = "cup"
        elif retained:
            key = "pot"
        elif p[2] <= .008:
            key = "spilled"
        elif math.hypot(x, y) < .095 and z >= .092:
            key = "transit"
        else:
            key = "unknown"
        counts[key] += 1
    return counts


def targets(start, completed):
    """与采集端独立地从阶段末步重建应有的取样时间，两个评分窗口各含首、中、末三帧。"""
    yield "start", start
    for phase in completed:
        name, end = phase["phase"], phase["end_step"]
        if name in ("pour", "settle"):
            for delta in (9, 5, 0):
                yield name, end-delta*4
        elif name in ("lift", "outbound", "align", "tilt", "upright", "lower"):
            yield name, end


def inspect(task, result):
    start = task["start_step"]
    frames = result["liquid_frames"]
    expected = list(targets(start, result["completed"]))
    require(len(frames) == len(expected) == 13, "缺少完整液体采样窗口")
    records, hashes = [], set()
    for f, (phase, step) in zip(frames, expected, strict=True):
        require(type(f["step"]) is int and f["step"] == step and f["epoch"] == task["epoch"]
                and type(f["epoch"]) is int and f["phase"] == phase
                and (f["outside_at_rest"] == 0 if phase == "start" else f["outside_at_rest"] is None)
                and f["cup_m"] == task["cup"]["position_m"]
                and f["cup_wxyz"] == [1., 0., 0., 0.], "液体帧错位、跨轮或杯位变化")
        pot = task["start_payload"] if step == start else result["samples"][(step-start)//4-1]["payload"]
        points = _decode(f)
        require(all(abs(v) < 1000 for p in points for v in p), "测量超出支持范围")
        centroid = [math.fsum(col)/COUNT for col in zip(*points)]
        zs = [p[2] for p in points]
        require(vector(f["position_m"], 3) and math.dist(centroid, f["position_m"]) < 1.1e-6
                and vector(f["bounds_z_m"], 2) and math.dist([min(zs), max(zs)], f["bounds_z_m"]) < 1.1e-6,
                "粒子测量与摘要不符")
        counts = partition(points, pot, f["cup_m"], f["cup_wxyz"])
        require(sum(counts.values()) == COUNT and type(f["cup"]) is int and f["cup"] == counts["cup"],
                "水粒子不守恒或独立入杯计数不符")
        records.append({"phase": phase, "step": step, **counts})
        hashes.add(f["sha256"])
    require(records[0]["cup"] == 0 and records[0]["pot"] == COUNT and len(hashes) >= 7, "初始装载错误或粒子未随物理运动")
    require(task["start_liquid"]["sha256"] == frames[0]["sha256"], "液体起点与预览不符")
    for source, frame in ((task["start_liquid"], frames[0]), (result["liquid"], frames[-1])):
        require({k: v for k, v in frame.items() if k not in ("epoch", "phase", "points", "format")} == source,
                "静止快照与实测水粒子不符")
    tipping, final = (min(r["cup"] for r in records if r["phase"] == k) for k in ("pour", "settle"))
    # 三帧均有至少四分之一落杯才满足历史门槛，绝不把残留、飞行中或证据不全计成成功。
    return {"rule": RULE, "count": COUNT, "samples": records, "tilted_min": tipping, "settled_min": final,
            "tilted_fraction": tipping/COUNT, "retained_fraction": final/COUNT,
            "spilled_fraction": records[-1]["spilled"]/COUNT, "remaining_fraction": records[-1]["pot"]/COUNT,
            "threshold": .25, "met": min(tipping, final)*4 >= COUNT}
