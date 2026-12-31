#!/usr/bin/env python3
"""Fit inertias and Coulomb–viscous friction jointly and compare with two-step FR3."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cvxpy as cp
import mujoco
import numpy as np
import pinocchio as pin

from fr3_blind_two_step import (
    INERTIA_UNITS, STATE_COLUMNS, SVD_CUTOFF, TELEMETRY_COLUMNS, frozen_robot,
    physical_inertia_constraints, write_geometry_template,
)
from fr3_closed_loop_comparison import pseudo_inertia
from fr3_fixed_friction_inertia import design
from fr3_fourier_friction_identification import TRAJECTORIES, collect, load_fourier_coefficients, write_csv
from fr3_fourier_friction_rollout import plot_torque_comparison, scores
from fr3_frankatwin_bare import ROOT
from fr3_physical_real2sim import save_json
from fr3_stribeck_friction_benchmark import FrictionPlant
from fr3_two_step_benchmark import export_model, sliding_friction


def fit_linear(telemetry, template):
    robot = pin.buildModelFromMJCF(str(template))
    with np.load(telemetry) as trace:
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
    problem.solve(solver=cp.CLARABEL, tol_gap_abs=1e-9, tol_gap_rel=1e-9, tol_feas=1e-9)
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
        "relative_svd_cutoff": SVD_CUTOFF, "solver_status": problem.status, "norm_weight": norm_weight,
        "ordinary_ls_training_rmse_nm": float(np.sqrt(np.mean((matrix @ ordinary - target)**2))),
        "ordinary_ls_negative_viscous_axes": [f"J{i + 1}" for i in np.flatnonzero(ordinary[78::2] < 0)],
        "physical_fit_training_rmse_nm": float(np.sqrt(np.mean((matrix @ fitted - target)**2))),
    }


def compare_errors(name, scope, candidate, two_step, mask, method):
    rows = []
    for joint, axis in [(f"J{i + 1}", i) for i in range(7)] + [("all", slice(None))]:
        use = mask[:, axis]
        errors = [error[:, axis][use] for error in (candidate, two_step)]
        rows.append({
            "trajectory": name, "scope": scope, "joint": joint, "samples": int(use.sum()),
            f"{method}_rmse_nm": float(np.sqrt(np.mean(errors[0]**2))) if use.any() else None,
            "two_step_rmse_nm": float(np.sqrt(np.mean(errors[1]**2))) if use.any() else None,
        })
    return rows


def score_runs(name, runs, method):
    def stack(key):
        return np.concatenate([run[key] for run in runs])

    candidate, two_step = stack(f"{method}_error_nm"), stack("two_step_error_nm")
    rows = compare_errors(name, "rollout", candidate, two_step, np.ones(candidate.shape, dtype=bool), method)
    candidate, two_step = stack(f"{method}_same_state_error_nm"), stack("two_step_same_state_error_nm")
    sliding = stack("sliding")
    rows.extend(compare_errors(name, "same_state_sliding", candidate, two_step, sliding, method))
    low_speed = sliding & (np.abs(stack("dq_rad_s")) < 0.15)
    rows.extend(compare_errors(name, "same_state_low_sliding", candidate, two_step, low_speed, method))
    return rows


def evaluate(output, two_step_dir, inertia, friction, *, method="linear"):
    path = output / f"fr3_{method}_identified.xml"
    two_step_path = two_step_dir / "fr3_identified.xml"
    with np.load(two_step_dir / "identified_parameters.npz") as data:
        two_step_friction = data["friction"]
    candidate = FrictionPlant(*friction.T[:3], transition_speed=friction[:, 3], path=path)
    two_step = FrictionPlant(*two_step_friction.T[:3], transition_speed=two_step_friction[:, 3], path=two_step_path)
    reference = frozen_robot()
    controller = mujoco.MjModel.from_xml_path(str(two_step_path))
    controller.dof_damping[:] = 0
    controller.dof_frictionloss[:] = 0
    np.testing.assert_array_equal(candidate.model.dof_armature, inertia[70:])
    robot = pin.buildModelFromMJCF(str(path))
    fourier = load_fourier_coefficients()
    rows, runs, metadata = [], [], []
    for spec in TRAJECTORIES[1:]:
        frozen, frozen_meta = collect(reference, controller, spec, fourier)
        candidate_run, candidate_meta = collect(candidate, controller, spec, fourier)
        two_step_run, two_step_meta = collect(two_step, controller, spec, fourier)
        metadata.append({"frozen": frozen_meta, method: candidate_meta, "two_step": two_step_meta})
        for details in (frozen_meta, candidate_meta, two_step_meta):
            if any(details[key] for key in ("contact_steps", "other_constraint_steps", "torque_clipped_steps")):
                raise RuntimeError(f"Unexpected contact, constraint, or clipping on {spec.name}")
        for trial in (candidate_run, two_step_run):
            for key in ("time_s", "target_rad"):
                np.testing.assert_array_equal(frozen[key], trial[key])
        with np.load(two_step_dir / f"{spec.name}.npz") as previous:
            for key in ("time_s", "target_rad"):
                np.testing.assert_array_equal(frozen[key], previous[key])
            np.testing.assert_allclose(frozen["motor_nm"], previous["reference_motor_nm"], atol=1e-9, rtol=0)
            np.testing.assert_allclose(two_step_run["motor_nm"], previous["fitted_motor_nm"], atol=1e-9, rtol=0)

        frozen_torque = frozen["motor_nm"]
        velocity = frozen["dq_rad_s"]
        candidate_rigid = (design(robot, *(frozen[key] for key in STATE_COLUMNS)) @ inertia).reshape(velocity.shape)
        candidate_prediction = candidate_rigid + sliding_friction(velocity, friction)
        two_step_prediction = frozen["fixed_nm"] + sliding_friction(velocity, two_step_friction)
        run = {
            "time_s": frozen["time_s"], "target_rad": frozen["target_rad"], "dq_rad_s": velocity,
            "sliding": frozen["sliding"], "reference_motor_nm": frozen_torque,
            "fitted_motor_nm": candidate_run["motor_nm"], "two_step_motor_nm": two_step_run["motor_nm"],
            f"{method}_error_nm": candidate_run["motor_nm"] - frozen_torque,
            "two_step_error_nm": two_step_run["motor_nm"] - frozen_torque,
            f"{method}_same_state_error_nm": candidate_prediction - frozen_torque,
            "two_step_same_state_error_nm": two_step_prediction - frozen_torque,
        }
        rows.extend(score_runs(spec.name, [run], method))
        runs.append(run)
        np.savez_compressed(output / f"{spec.name}.npz", **run)
        if method == "linear":
            labels, short = ("Joint linear fit", "联合线性辨识"), ("Linear", "线性")
        else:
            labels, short = ("Joint Stribeck fit", "联合 Stribeck 辨识"), ("Joint", "联合")
        plot_torque_comparison(
            output / f"{spec.name}_torque.png", run, spec.name, scores(spec.name, run[f"{method}_error_nm"]),
            model_labels=(("Frozen model", labels[0]), ("冻结模型", labels[1])), short_labels=short,
            additional_model=(run["two_step_motor_nm"], ("Two-step fit", "两步辨识"),
                              scores(spec.name, run["two_step_error_nm"])),
        )
    rows.extend(score_runs("held_out_pooled", runs, method))
    write_csv(output / "rmse.csv", rows)
    return {"controller": "Common PD and two-step-identified gravity feedforward for all three robots",
            "mujoco_version": mujoco.__version__, "held_out_trajectories": metadata,
            "seven_joint_rmse": [row for row in rows if row["joint"] == "all"]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=("fit", "evaluate"))
    parser.add_argument("--two-step-dir", type=Path, default=ROOT / "research/results/fr3-blind-two-step")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "research/results/fr3-blind-linear")
    args = parser.parse_args()
    output = args.output_dir
    output.mkdir(parents=True, exist_ok=True)
    if args.phase == "fit":
        template = output / "geometry_template.xml"
        write_geometry_template(template)
        fitted, diagnostics = fit_linear(args.two_step_dir / "fourier_telemetry.npz", template)
        inertia = fitted[:77]
        # FrictionPlant uses a zero Stribeck increment for a constant Coulomb bound.
        friction = np.column_stack((fitted[77:].reshape(7, 2), np.zeros(7), np.ones(7)))
        export_model(output / "fr3_linear_identified.xml", inertia, friction, template=template)
        np.savez_compressed(output / "identified_parameters.npz", inertia=inertia, friction=friction[:, :2])
        write_csv(output / "friction_parameters.csv", [{
            "joint": f"J{i + 1}", "coulomb_nm": values[0], "viscous_nm_s_per_rad": values[1],
        } for i, values in enumerate(friction)])
        save_json(output / "fit_summary.json", {
            "training_trajectory": "train_original", "fourier_inputs": TELEMETRY_COLUMNS,
            "training_friction_model": "Coulomb sign(dq) and linear viscous damping",
            "fit": diagnostics,
        })
    else:
        with np.load(output / "identified_parameters.npz") as fitted:
            inertia = fitted["inertia"]
            friction = np.column_stack((fitted["friction"], np.zeros(7), np.ones(7)))
        summary = json.loads((output / "fit_summary.json").read_text())
        summary.update(evaluate(output, args.two_step_dir, inertia, friction))
        save_json(output / "summary.json", summary)


if __name__ == "__main__":
    main()
