"""将有单位的声明式子任务编译成有限的 LP 或凸 QP。模型只产生候选数值，没有仿真写权限。"""

import hashlib
import math
import re

from simctl.protocol import Fault, encode
from solvers.qp import check_model


SCHEMA = "simctl.model/1"
# 同一行的系数均无量纲，量纲不同的损失必须先按各自尺度归一化。
UNITS = ("1", "s", "m", "rad", "m/s", "rad/s", "m/s^2", "rad/s^2", "kg", "N")
FRAMES = ("scalar", "world", "panda_hand", "joint")
NAME = re.compile(r"[A-Za-z][a-zA-Z0-9_]{0,47}\Z")
ENGINES = {
    "highs": {"binding": "scipy.optimize.linprog", "classes": ["LP"], "method": "highs",
              "version": "1.12.0", "license": "MIT", "package": "scipy", "package_version": "1.18.1"},
    "osqp": {"binding": "osqp.OSQP", "classes": ["QP", "LP"], "method": "operator splitting",
             "version": "1.1.3", "license": "Apache-2.0", "package": "osqp", "package_version": "1.1.3"},
}


def catalog(installed):
    """可用性来自目标主机，不能把本机导入成功当作远端证据。"""
    return {"schema": SCHEMA, "units": list(UNITS), "frames": list(FRAMES),
            "limits": {"variables": 48, "rows": 192, "losses": 64, "iterations": 10000,
                       "solver_seconds": 5., "worker_seconds": 40, "parallel_jobs": 1},
            "engines": {k: {**v, "installed": bool(installed)} for k, v in ENGINES.items()}}


def _require(test, msg, field):
    if not test:
        raise Fault("BAD_MODEL", msg, field=field)


def _number(x):
    return type(x) in (int, float) and abs(x) <= 1e6 and math.isfinite(x)


def _text(x):
    return isinstance(x, str) and 1 <= len(x) <= 320 and bool(x.strip()) and x.isprintable()


def _fields(obj, keys, field):
    _require(isinstance(obj, dict) and set(obj) == set(keys.split()), "字段缺失或超出模型协议", field)


def _bounds(item, field, optional=False):
    lo, hi = item["lower"], item["upper"]
    _require((lo is not None or hi is not None) and all(_number(x) or (optional and x is None) for x in (lo, hi))
             and (lo is None or hi is None or lo <= hi), "边界缺失、非有限或顺序颠倒", field)
    return lo, hi


def compile_model(spec, solver="auto"):
    """排序变量并生成 ½xᵀPx+qᵀx+c 和 l≤Ax≤u。平方残差的非负权重保证凸性。"""
    _fields(spec, "schema name revision assumptions variables constraints losses", "model")
    _require(spec["schema"] == SCHEMA and _text(spec["name"]) and type(spec["revision"]) is int
             and 1 <= spec["revision"] <= 1000000, "模型名、版本或协议不合法", "model")
    assumptions = spec["assumptions"]
    _require(isinstance(assumptions, list) and 1 <= len(assumptions) <= 16 and all(map(_text, assumptions)),
             "至少注明一个可检验的假设", "assumptions")
    variables, constraints, losses = spec["variables"], spec["constraints"], spec["losses"]
    _require(isinstance(variables, dict) and 1 <= len(variables) <= 48 and
             all(isinstance(k, str) and NAME.fullmatch(k) for k in variables), "变量名或数量不合法", "variables")
    names, n = sorted(variables), len(variables)
    _require(isinstance(constraints, list) and len(constraints)+n <= 192, "约束行数超限", "constraints")
    _require(isinstance(losses, list) and 1 <= len(losses) <= 64, "损失项数应在 1–64", "losses")
    rows, low, high = [], [], []
    for i, name in enumerate(names):
        var = variables[name]
        _fields(var, "unit frame lower upper source", name)
        _require(var["unit"] in UNITS and var["frame"] in FRAMES and _text(var["source"]),
                 "变量单位、参考系或来源不合法", name)
        lo, hi = _bounds(var, name)
        rows.append([float(i == j) for j in range(n)])
        low.append(lo)
        high.append(hi)

    labels = set(names)

    def expression(entry, keys, field):
        _fields(entry, "name terms unit frame "+keys, field)
        label, terms = entry["name"], entry["terms"]
        _require(isinstance(label, str) and NAME.fullmatch(label) and label not in labels, "名称重复或不合法", field)
        labels.add(label)
        _require(isinstance(terms, dict) and terms and set(terms) <= set(names)
                 and all(_number(x) and x != 0 for x in terms.values()), "项必须引用已声明变量及有限非零系数", field)
        _require(all(variables[k]["unit"] == entry["unit"] and variables[k]["frame"] == entry["frame"]
                     for k in terms), "同一表达式中存在单位或坐标系冲突", label)
        return [terms.get(k, 0.) for k in names]

    for i, row in enumerate(constraints):
        rows.append(expression(row, "lower upper", f"constraints[{i}]"))
        lo, hi = _bounds(row, row["name"], True)
        low.append(lo)
        high.append(hi)
    p, q, constant = [[0.]*n for _ in names], [0.]*n, 0.
    for k, loss in enumerate(losses):
        kind = loss.get("kind") if isinstance(loss, dict) else None
        squared = kind == "target"
        a = expression(loss, "kind scale weight"+(" target" if squared else ""), f"losses[{k}]")
        s, w = loss["scale"], loss["weight"]
        _require(kind in ("target", "min", "max") and _number(s) and _number(w) and s >= 1e-6 and w > 0,
                 "损失只支持正权重及正尺度归一化的目标、最小化或最大化", loss["name"])
        if squared:
            t = loss["target"]
            _require(_number(t), "目标值不是有限数值", loss["name"])
            # 如 w*((x-0.3)/0.1)²。按每项展开，直接填上下三角，避免浮点连乘打破对称性。
            coef = w/(s*s)
            constant += coef*t*t
            for i in range(n):
                q[i] -= 2*coef*t*a[i]
                for j in range(n):
                    p[i][j] += (a[i]*a[j])*(2*coef)
        else:
            for i, x in enumerate(a):
                q[i] += (1 if kind == "min" else -1)*w*x/s
    matrix = {"P": p, "q": q, "offset": constant, "A": rows, "l": low, "u": high}
    try:
        check_model(matrix)
    except ValueError as exc:
        raise Fault("BAD_MODEL", str(exc), field="matrix") from exc
    problem = "QP" if any(p[i][i] > 0 for i in range(n)) else "LP"
    engine = ("osqp" if problem == "QP" else "highs") if solver == "auto" else solver
    if not isinstance(engine, str) or engine not in ENGINES or problem not in ENGINES[engine]["classes"]:
        raise Fault("BAD_SOLVER", "求解器与模型类型不兼容", problem=problem)
    reason = ("线性损失和双边线性约束，使用 HiGHS，保留上下界对偶量" if engine == "highs" else
              "正权平方残差生成半正定目标，使用 OSQP，排除只接受线性目标的 HiGHS 接口" if problem == "QP"
              else "显式选用 OSQP 的零二次项线性模型，需另查收敛和最优性")
    return {"model": matrix, "order": names, "model_sha256": hashlib.sha256(encode(spec)).hexdigest(),
            "selection": {"problem": problem, "engine": engine, "requested": solver, "reason": reason,
                          "initial": "cold", "backend": ENGINES[engine].copy(), "limits": catalog(True)["limits"]}}
