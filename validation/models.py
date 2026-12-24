"""不导入规划器或求解器。从原始有量纲表达式核对矩阵和返回值，结果仅适用于声明的假设。"""

import hashlib
import json
import math
import sys
from pathlib import Path

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from validation.verify import check_qp, finite, dot


def _check(ok, msg):
    if not ok:
        raise ValueError(msg)


def _close(x, y):
    return finite(x) and finite(y) and math.isclose(x, y, rel_tol=1e-12, abs_tol=1e-10)


def audit(spec, package):
    """从每个变量对的表达式贡献复算 Hessian、梯度与常数，算错的系数即使碰巧最优也不放行。"""
    try:
        model, names, var = package["model"], package["order"], spec["variables"]
        raw = json.dumps(spec, sort_keys=True, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
        _check(spec["schema"] == "simctl.model/1" and hashlib.sha256(raw.encode()).hexdigest() == package["model_sha256"]
               and names == sorted(var) and 1 <= len(names) <= 48 and spec["assumptions"], "模型版本、摘要或变量排序不一致")
        n = len(names)
        rows = spec["constraints"]
        losses = spec["losses"]
        _check(1 <= len(losses) <= 64 and len(rows)+n <= 192, "问题大小超限")
        for k in names:
            v = var[k]
            _check(finite(v["lower"]) and finite(v["upper"]) and v["lower"] <= v["upper"]
                   and v["unit"] in ("1", "s", "m", "rad", "m/s", "rad/s", "m/s^2", "rad/s^2", "kg", "N")
                   and v["frame"] in ("scalar", "world", "panda_hand", "joint") and v["source"].strip(), "变量规格错误")
        for entry in rows+losses:
            _check(entry["terms"] and all(var[k]["unit"] == entry["unit"] and var[k]["frame"] == entry["frame"]
                                         and finite(t) and t != 0 for k, t in entry["terms"].items()), "变量量纲或坐标系冲突")
        expected = [dict(terms={k: 1}, **var[k]) for k in names]+rows
        for item, row, lo, hi in zip(expected, model["A"], model["l"], model["u"], strict=True):
            _check(row == [item["terms"].get(k, 0) for k in names] and lo == item["lower"] and hi == item["upper"]
                   and (lo is not None or hi is not None) and (lo is None or hi is None or lo <= hi), "约束被更换")
        for loss in losses:
            _check(loss["kind"] in ("target", "min", "max") and finite(loss["weight"]) and loss["weight"] > 0
                   and finite(loss["scale"]) and loss["scale"] >= 1e-6, "损失或尺度不合法")
        squared = [v for v in losses if v["kind"] == "target"]
        linear = [v for v in losses if v["kind"] != "target"]
        _check(_close(model["offset"], math.fsum(v["weight"]*(v["target"]/v["scale"])**2 for v in squared)),
               "目标常数项不匹配")
        _check(len(model["q"]) == len(model["P"]) == n, "目标行数错误")
        for i, x in enumerate(names):
            q = math.fsum((1 if v["kind"] == "min" else -1)*v["weight"]*v["terms"].get(x, 0)/v["scale"]
                          for v in linear)
            q -= 2*math.fsum(v["weight"]*v["target"]*v["terms"].get(x, 0)/v["scale"]**2 for v in squared)
            _check(len(model["P"][i]) == n and _close(q, model["q"][i]), "目标线性项错误")
            for j, y in enumerate(names):
                p = 2*math.fsum(v["weight"]*v["terms"].get(x, 0)*v["terms"].get(y, 0)/v["scale"]**2 for v in squared)
                _check(_close(p, model["P"][i][j]), "目标曲率不匹配")
        choice = package["selection"]
        expected = ("osqp" if squared else "highs") if choice["requested"] == "auto" else choice["requested"]
        _check(choice["problem"] == ("QP" if squared else "LP") and expected == choice["engine"] and
               (choice["engine"] == "osqp" or (not squared and choice["engine"] == "highs")), "选择与问题或后端不兼容")
        return {"verdict": "passed", "scope": "expression_only", "variables": n, "rows": len(expected),
                "physical_assumptions": "untested"}
    except (AttributeError, ArithmeticError, KeyError, TypeError, ValueError, IndexError) as exc:
        return {"verdict": "failed", "reason": str(exc)[:180]}


def check(spec, package, solution):
    """归一化目标与原单位边界也要复算。无解证书只说明这一版模型不可行。"""
    review = audit(spec, package)
    if review["verdict"] != "passed":
        return review
    try:
        _check(solution.get("solver") == package["selection"]["engine"], "回传求解器不一致")
        backend = package["selection"]["backend"]
        _check(all(backend[k] == solution[k] for k in ("binding", "version", "package_version")),
               "实际求解器或依赖版本与选择记录不一致")
        numeric = check_qp(package["model"], solution)
        if numeric["verdict"] != "passed" or numeric["kind"] != "solution":
            return numeric
        point = dict(zip(package["order"], solution["x"], strict=True))
        losses = []
        for term in spec["losses"]:
            value = dot(term["terms"].values(), [point[k] for k in term["terms"]])
            ratio = (value-term.get("target", 0))/term["scale"]
            cost = ratio**2 if term["kind"] == "target" else ratio if term["kind"] == "min" else -ratio
            losses.append({"name": term["name"], "value": value, "unit": term["unit"], "cost": cost*term["weight"]})
        _check(abs(math.fsum(v["cost"] for v in losses)-numeric["objective"]) <= 1e-6, "原损失与返回目标不符")
        return {**numeric, "losses": losses, "values": point, "scope": "numerical_only"}
    except (AttributeError, ArithmeticError, KeyError, TypeError, ValueError, IndexError) as exc:
        return {"verdict": "failed", "reason": str(exc)[:180]}


if __name__ == "__main__":
    data = json.load(sys.stdin)
    validate = check if "solution" in data else audit
    print(json.dumps(validate(**data), allow_nan=False))
