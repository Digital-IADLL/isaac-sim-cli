"""可手算验证的三时刻关节小问题，单位为弧度。"""


def three_point(case):
    # 起终点为 0、1。二阶差分平方 (1 - 2x)^2 用 1/2 xᵀPx + qᵀx + offset 表达。
    bounds = {
        "free": ([[1]], [None], [None]),
        "limited": ([[1]], [None], [0.4]),
        "infeasible": ([[1], [1]], [None, 0.6], [0.4, None]),
    }
    a, l, u = bounds[case]
    return {"P": [[8]], "q": [-4], "A": a, "l": l, "u": u, "offset": 1}


def typed_example(name):
    """带单位的可复算小模型。示例数据并非当前场景的实测标定。"""
    if name == "duration":
        return {"schema": "simctl.model/1", "name": "一次搬运的最短时间", "revision": 1,
                "assumptions": ["示例时长下界仅适用于给定的两段路线"],
                "variables": {"out": dict(unit="s", frame="scalar", lower=8, upper=10, source="示例去程预算"),
                              "back": dict(unit="s", frame="scalar", lower=9, upper=10, source="示例返程预算")},
                "constraints": [dict(name="total", unit="s", frame="scalar", terms={"out": 1, "back": 1},
                                     lower=18, upper=None)],
                "losses": [dict(name="duration", kind="min", terms={"out": 1, "back": 1.1}, unit="s",
                                frame="scalar", scale=1., weight=1.)]}
    return {"schema": "simctl.model/1", "name": "倒茶瞄准偏移", "revision": 1,
            "assumptions": ["假定液柱中心沿世界 X 轴比壶嘴多前进 25 毫米，待仿真检验"],
            "variables": {"offset": dict(unit="m", frame="world", lower=-.042, upper=.022, source="杯口标定范围")},
            "constraints": [],
            "losses": [dict(name="aim", kind="target", target=-.025, terms={"offset": 1.}, unit="m",
                            frame="world", scale=.06, weight=1.)]}
