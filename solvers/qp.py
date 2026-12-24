"""将任务提供的有限维凸二次规划转换成 OSQP 的稀疏矩阵格式。"""

import json
import math
from pathlib import Path
import sys
import time


def check_model(model):
    """先限制维度与数值范围。空边界用 null 表示，禁止用非标准 JSON Infinity。"""
    if not isinstance(model, dict) or set(model) != {"P", "q", "A", "l", "u", "offset"}:
        raise ValueError("模型应且仅应包含 P、q、A、l、u、offset")
    p, q, a, lower, upper = (model[k] for k in ("P", "q", "A", "l", "u"))
    if not all(isinstance(v, list) for v in (p, q, a, lower, upper)):
        raise ValueError("矩阵和向量必须使用数组")
    n, m = len(q), len(a)
    if not 1 <= n <= 48 or not 1 <= m <= 192:
        raise ValueError("首版支持 1–48 个变量和 1–192 行约束")
    if len(p) != n or len(lower) != m or len(upper) != m:
        raise ValueError("目标或约束的维度不一致")
    if any(not isinstance(row, list) or len(row) != n for row in p + a):
        raise ValueError("矩阵的每行长度必须等于变量数")

    def finite(x):
        return type(x) in (int, float) and abs(x) <= 1e8 and math.isfinite(x)

    values = [model["offset"], *q, *(x for row in p + a for x in row)]
    if not all(finite(x) for x in values) or any(x is not None and not finite(x) for x in lower + upper):
        raise ValueError("系数应为绝对值不超过 1e8 的有限数值")
    if any(lo is not None and hi is not None and lo > hi for lo, hi in zip(lower, upper)):
        raise ValueError("同一约束的下界不能大于上界")
    if any(p[i][j] != p[j][i] for i in range(n) for j in range(i)):
        raise ValueError("二次项 P 必须对称")


def linear(model):
    """用 SciPy 的 HiGHS 求 LP。显式关闭默认非负界，所有界统一出现在 A、l、u 中。"""
    check_model(model)
    if any(c != 0 for row in model["P"] for c in row):
        raise ValueError("HiGHS 接口仅接收线性目标")
    import numpy as np
    import scipy
    from scipy.optimize import linprog
    from scipy.optimize._highspy import _core as core

    # A x >= l 等价于 -A x <= -l。记录拆行方向，把边际量还原成统一的上下界乘子。
    inequalities = []
    for i, (row, lo, hi) in enumerate(zip(model["A"], model["l"], model["u"], strict=True)):
        if hi is not None:
            inequalities.append((i, 1, row, hi))
        if lo is not None:
            inequalities.append((i, -1, [-c for c in row], -lo))
    if not inequalities:
        raise ValueError("线性接口至少需要一条有效边界")
    a = np.asarray([v[2] for v in inequalities], dtype=float)
    b = np.asarray([v[3] for v in inequalities], dtype=float)
    begin = time.monotonic()
    options = dict(maxiter=10000, time_limit=5., dual_feasibility_tolerance=1e-9,
                   primal_feasibility_tolerance=1e-9, ipm_optimality_tolerance=1e-10)
    raw = linprog(model["q"], A_ub=a, b_ub=b, bounds=(None, None), method="highs", options=options)
    # 锁定的 SciPy wheel 内含独立版本的 HiGHS，两个版本号必须分别记录。
    version = ".".join(str(v) for v in (core.HIGHS_VERSION_MAJOR, core.HIGHS_VERSION_MINOR, core.HIGHS_VERSION_PATCH))
    result = {"solver": "highs", "binding": "scipy.optimize.linprog", "version": version,
              "package_version": scipy.__version__, "numpy_version": np.__version__, "settings": dict(options),
              "iterations": int(raw.nit or 0), "status": "inconclusive", "message": str(raw.message)[:256]}

    def merge(multipliers):
        dual = [0.] * len(model["A"])
        for value, (row, direction, _, _) in zip(multipliers, inequalities, strict=True):
            dual[row] += direction*float(value)
        return dual

    if raw.success:
        result.update(status="solved", x=raw.x.tolist(), dual=merge(-raw.ineqlin.marginals),
                      objective=float(raw.fun)+model["offset"])
    elif raw.status == 2:
        # SciPy 未直接返回分离证书。在剩余预算内求一个归一化的非负组合 z，
        # 满足 Aᵀz=0 且 bᵀz<0。验收器还需用原始双边界复算，不能只信求解器状态。
        result["status"] = "primal infeasible"
        remaining = 5.-(time.monotonic()-begin)
        if remaining > .02 and result["iterations"] < 10000:
            options.update(time_limit=remaining, maxiter=10000-result["iterations"])
            other = linprog(b, A_eq=np.vstack((a.T, np.ones(len(a)))), b_eq=np.r_[np.zeros(a.shape[1]), 1.],
                            bounds=(0., None), method="highs", options=options)
            result["iterations"] += int(other.nit or 0)
            if other.success and other.fun < 0:
                result["certificate"] = merge(other.x)
    result["solve_seconds"] = time.monotonic()-begin
    return result


def solve(model):
    """在隔离进程内调用已有的 OSQP，限制线程数、迭代次数和墙钟预算。"""
    check_model(model)
    import numpy as np
    import scipy.sparse as sp
    import osqp

    p = np.asarray(model["P"], dtype=float)
    if np.linalg.eigvalsh(p).min() < -1e-10:
        raise ValueError("P 不是半正定矩阵，拒绝按凸问题求解")
    solver = osqp.OSQP()
    solver.setup(P=sp.csc_matrix(p), q=np.asarray(model["q"], dtype=float),
                 A=sp.csc_matrix(np.asarray(model["A"], dtype=float)),
                 l=np.array([-np.inf if x is None else x for x in model["l"]], dtype=float),
                 u=np.array([np.inf if x is None else x for x in model["u"]], dtype=float),
                 eps_abs=1e-8, eps_rel=1e-8, eps_prim_inf=1e-8, eps_dual_inf=1e-8,
                 verbose=False, max_iter=10000, time_limit=5.0)
    raw = solver.solve(raise_error=False)
    info = raw.info
    result = {"solver": "osqp", "version": osqp.__version__, "status": info.status,
              "binding": "osqp.OSQP", "package_version": osqp.__version__, "numpy_version": np.__version__,
              "settings": {"eps_abs": 1e-8, "eps_rel": 1e-8, "eps_prim_inf": 1e-8, "eps_dual_inf": 1e-8,
                           "max_iter": 10000, "time_limit": 5.0},
              "iterations": info.iter, "solve_seconds": info.run_time}
    if info.status == "solved":
        result.update(x=raw.x.tolist(), dual=raw.y.tolist(),
                      objective=info.obj_val + model["offset"])
    elif info.status == "primal infeasible":
        result["certificate"] = raw.prim_inf_cert.tolist()
    return result


if __name__ == "__main__":
    # 工作进程没有 Kit、服务入口和远端凭据参数。只从固定依赖目录加载 wheel。
    sys.path.insert(0, str(Path(sys.argv[1]).resolve(strict=True)))
    try:
        engine = sys.argv[2] if len(sys.argv) > 2 else "osqp"
        if engine not in {"osqp", "highs"}:
            raise ValueError("不支持的求解器")
        reply = {"solution": (linear if engine == "highs" else solve)(json.load(sys.stdin))}
    except (TypeError, ValueError) as exc:
        reply = {"error": str(exc)}
    print(json.dumps(reply, ensure_ascii=False, allow_nan=False))
