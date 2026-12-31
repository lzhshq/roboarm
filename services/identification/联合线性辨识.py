"""设计原型中与 main 的 fr3_blind_linear.fit_linear 对齐的内存版求解。"""
import cvxpy as cp
import numpy as np
import pinocchio as pin

from fr3_blind_two_step import (
    INERTIA_UNITS, STATE_COLUMNS, SVD_CUTOFF, physical_inertia_constraints,
)
from fr3_closed_loop_comparison import pseudo_inertia
from fr3_fixed_friction_inertia import design


def solve_physical(problem):
    """复用同一个压缩问题，精度不足时允许线性系统做更充分的迭代精化。"""
    attempts = []
    for options in ({}, {"iterative_refinement_stop_ratio": 1.5}):
        # 精化的停止比率只控制内部线性求解。外层验收容差始终保持一致。
        problem.solve(solver=cp.CLARABEL, warm_start=False,
                      tol_gap_abs=1e-9, tol_gap_rel=1e-9, tol_feas=1e-9, **options)
        attempts.append({"status": problem.status, "iterations": problem.solver_stats.num_iters,
                         **options})
        if problem.status != cp.OPTIMAL_INACCURATE:
            break
    return attempts


def fit_linear(trace, template):
    robot = pin.buildModelFromMJCF(str(template))
    q, velocity, acceleration = (trace[key] for key in STATE_COLUMNS)
    mask = trace["sliding"].ravel()
    target = trace["motor_nm"].ravel()[mask]
    matrix = np.zeros((len(q), 7, 91))
    matrix[:, :, :77] = design(robot, q, velocity, acceleration).reshape(len(q), 7, 77)
    joints = np.arange(7)
    matrix[:, joints, 77 + 2 * joints] = np.sign(velocity)
    matrix[:, joints, 78 + 2 * joints] = velocity
    matrix = matrix.reshape(-1, 91)[mask]

    units = np.r_[INERTIA_UNITS, np.ones(14)]
    left, singular, right = np.linalg.svd(matrix * units, full_matrices=False)
    keep = singular > SVD_CUTOFF * singular[0]
    projection = left[:, keep].T @ target
    ordinary = units * (right[keep].T @ (projection / singular[keep]))
    compressed = singular[keep, None] * right[keep]

    # The truncated SVD compresses the same linear torque regression. The tiny
    # norm term picks a realization when multiple parameter vectors fit it.
    scaled = cp.Variable(len(units))
    parameters = cp.multiply(units, scaled)
    loss = cp.sum_squares(compressed @ scaled - projection) / len(target)
    norm_weight = 1e-10
    constraints = [*physical_inertia_constraints(parameters), parameters[77:] >= 0]
    problem = cp.Problem(cp.Minimize(loss + norm_weight * cp.sum_squares(scaled)), constraints)
    attempts = solve_physical(problem)
    if problem.status not in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE) or parameters.value is None:
        raise RuntimeError(f"Physical linear fit failed: {problem.status}")
    fitted = parameters.value.copy()
    if not np.isfinite(fitted).all() or np.min(fitted[70:]) < -1e-8:
        raise RuntimeError("Invalid armature or friction coefficients")
    fitted[70:] = np.maximum(fitted[70:], 0)
    if min(np.linalg.eigvalsh(pseudo_inertia(link)).min() for link in fitted[:70].reshape(7, 10)) <= 0:
        raise RuntimeError("The fitted link inertias are not physically realizable")
    return fitted, {
        "columns": len(units), "rank": int(keep.sum()), "sample_count": len(target),
        "relative_svd_cutoff": SVD_CUTOFF, "solver_status": problem.status,
        "solver_attempts": attempts, "norm_weight": norm_weight,
        "ordinary_ls_training_rmse_nm": float(np.sqrt(np.mean((matrix @ ordinary - target)**2))),
        "ordinary_ls_negative_viscous_axes": [f"J{i + 1}" for i in np.flatnonzero(ordinary[78::2] < 0)],
        "physical_fit_training_rmse_nm": float(np.sqrt(np.mean((matrix @ fitted - target)**2))),
    }
