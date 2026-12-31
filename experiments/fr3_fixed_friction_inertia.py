#!/usr/bin/env python3
"""Refit FR3 inertias with frozen power-law friction, and test torque residuals."""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
import json
from pathlib import Path

import cvxpy as cp
import mujoco
import numpy as np
import pinocchio as pin
from scipy.signal import savgol_filter

from fr3_closed_loop_comparison import FIXED_ARMATURE, inertial_origin_to_com, pseudo_inertia
from fr3_physical_real2sim import (
    PARAMETER_COUNT, TIMESTEP, WINDOW, Moments, inertia_geometry, interpolate, nominal_rigid,
    rigid_design, save_json, write_plant,
)
from fr3_power_law_friction import friction
from fr3_public_data_identification import PINOCCHIO_TO_ROBOARM, load_base_map, preprocess_trajectory


JOINTS = np.arange(7)
INERTIA_COUNT = 77
EXAMPLE = "trajectory_001_20260515_230214.csv"
MAIN_NAMES = ("fixed_inertia", "unconstrained_refit", "physical_refit")
DIAGNOSTIC_NAMES = (
    "uniform_21_acceleration_only", "alternate_acceleration_only", "alternate_fixed_inertia",
    "alternate_unconstrained_refit", "alternate_acceleration_and_refit", "alternate_cad_bounded_refit",
)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def setup(xml, preprocessing, frozen_friction, parameters=None):
    global worker
    worker = pin.buildModelFromMJCF(str(xml.resolve())), preprocessing, frozen_friction, parameters


def states(path, preprocessing):
    record = preprocess_trajectory(path, preprocessing["savgol_window"], preprocessing["order"])
    select = slice(None, None, preprocessing["stride"])
    time = record["time"]
    # Use the prior physical experiment's 1 ms / 41-point recipe as a diagnostic,
    # then map acceleration back to the primary cohort's original sample times.
    clock = np.arange(int(np.ceil(time[-1] / TIMESTEP)) + 1) * TIMESTEP
    uniform_velocity = interpolate(time, record["qd"], clock)
    uniform_acceleration = [
        interpolate(clock, savgol_filter(uniform_velocity, width, 3, deriv=1, delta=TIMESTEP, axis=0), time[select])
        for width in (preprocessing["savgol_window"], WINDOW)
    ]
    return (*(record[key][select] for key in ("q", "qd", "qdd", "tau")), *uniform_acceleration)


def design(model, q, dq, ddq):
    matrix = np.zeros((len(q), len(JOINTS), INERTIA_COUNT))
    matrix[:, :, :70] = rigid_design(model, q, dq, ddq)
    matrix[:, JOINTS, 70 + JOINTS] = ddq
    return matrix.reshape(-1, INERTIA_COUNT)


def moments(path):
    model, preprocessing, frozen_friction, _ = worker
    q, dq, ddq, measured, _, alternate = states(path, preprocessing)
    target = (measured - friction(dq, frozen_friction)).ravel()
    output = []
    for acceleration in (ddq, alternate):
        block = design(model, q, dq, acceleration)
        result = Moments(np.zeros((INERTIA_COUNT, INERTIA_COUNT)), np.zeros(INERTIA_COUNT), 0.0, 0)
        result.add(block, target)
        output.append(result)
    return output


def fit_unconstrained(training, columns):
    gram = training.gram[np.ix_(columns, columns)]
    scale = np.sqrt(np.diag(gram))
    normalized = gram / np.outer(scale, scale)
    parameters = np.zeros(INERTIA_COUNT)
    parameters[columns] = np.linalg.solve(normalized, training.target_projection[columns] / scale) / scale
    return parameters


def fit_physical(training, center, blocks, scale, null, cad_bounds=False):
    gram = scale.T @ training.gram @ scale / training.count
    gram = (gram + gram.T) / 2
    gradient = scale.T @ (training.gram @ center - training.target_projection) / training.count
    delta = cp.Variable(INERTIA_COUNT)
    parameters = center + scale @ delta
    objective = cp.quad_form(delta, cp.psd_wrap(gram)) + 2 * gradient @ delta
    objective += 1e-8 * cp.sum_squares(delta) + 1e-3 * cp.sum_squares(null.T @ delta)
    constraints = [parameters[70:] >= 0]
    if cad_bounds:
        bounded = np.r_[np.arange(0, 70, 10), np.arange(70, INERTIA_COUNT)]
        constraints.extend([parameters[bounded] >= 0.5 * center[bounded], parameters[bounded] <= 1.5 * center[bounded]])
    for link, block in enumerate(blocks):
        normalized = sum(direction * parameters[10 * link + index] for index, direction in enumerate(block))
        constraints.append(normalized >> 0.02 * np.eye(4))
    problem = cp.Problem(cp.Minimize(objective), constraints)
    problem.solve(solver=cp.CLARABEL, tol_gap_abs=1e-7, tol_gap_rel=1e-7, tol_feas=1e-8)
    if problem.status not in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE) or parameters.value is None:
        raise RuntimeError(f"The physical inertia fit failed: {problem.status}")
    solution = parameters.value.copy()
    violation = max(float(np.max(constraint.violation())) for constraint in constraints)
    if not np.isfinite(solution).all() or violation > 1e-7:
        raise RuntimeError(f"Invalid inertia solution, maximum constraint violation {violation:g}")
    solution[70:] = np.maximum(solution[70:], 0)
    pseudo_eigenvalues = [float(np.linalg.eigvalsh(pseudo_inertia(link)).min())
                          for link in solution[:70].reshape(7, 10)]
    if min(pseudo_eigenvalues) <= 0:
        raise RuntimeError("The physical solution has a nonpositive link pseudo-inertia")
    return solution, {
        "status": problem.status, "rank": INERTIA_COUNT - null.shape[1],
        "max_constraint_violation": violation, "training_rmse_nm": training.rmse(solution),
        "link_min_pseudo_inertia_eigenvalues": pseudo_eigenvalues,
        "armature_kg_m2": solution[70:].tolist(), "link_mass_kg": solution[:70:10].tolist(),
    }


def evaluate(path):
    model, preprocessing, frozen_friction, parameters = worker
    q, dq, ddq, measured, uniform_21, alternative = states(path, preprocessing)
    torque_friction = friction(dq, frozen_friction)
    main = (design(model, q, dq, ddq) @ parameters[:3].T).reshape(len(q), 7, 3)
    uniform_21_prediction = (design(model, q, dq, uniform_21) @ parameters[2]).reshape(len(q), 7, 1)
    alternate_columns = parameters[[2, 0, 3, 4, 5]]
    diagnostic = (design(model, q, dq, alternative) @ alternate_columns.T).reshape(len(q), 7, -1)
    errors = np.concatenate((main, uniform_21_prediction, diagnostic), axis=-1) + (torque_friction - measured)[..., None]
    bias = rigid_design(model, q, dq, np.zeros_like(ddq)) @ parameters[2, :70]
    inertial_torque = main[:, :, 2] - bias
    return errors, inertial_torque, measured


def scores(squared, count):
    return {"joint_rmse_nm": np.sqrt(squared / count).tolist(),
            "pooled_rmse_nm": float(np.sqrt(np.mean(squared / count)))}


def export_and_check(output, source_xml, physical, frozen_friction, example, preprocessing):
    profile_path = write_plant(output, source_xml, "fr3_fixed_power_law_friction", 0,
                               np.r_[physical, np.zeros(PARAMETER_COUNT - INERTIA_COUNT)])
    profile = {
        "xml": profile_path.with_suffix(".xml").name,
        "armature_kg_m2": physical[70:].tolist(),
        "friction_parameters": frozen_friction.tolist(),
        "friction_parameter_order": ["coulomb_nm", "viscous_coefficient", "exponent"],
        "friction_formula": "(coulomb + viscous * abs(dq)**exponent) * sign(dq)",
        "runtime": "Subtract this resisting torque from the freshly assigned qfrc_applied each step.",
    }
    save_json(profile_path, profile)
    model = mujoco.MjModel.from_xml_path(str(profile_path.with_suffix(".xml")))
    model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONSTRAINT)
    np.testing.assert_array_equal(model.dof_damping, 0)
    np.testing.assert_array_equal(model.dof_frictionloss, 0)
    np.testing.assert_allclose(model.dof_armature, physical[70:], rtol=1e-13, atol=1e-14)
    data = mujoco.MjData(model)
    q, dq, ddq, *_ = states(example, preprocessing)
    q, dq, ddq = q[::4], dq[::4], ddq[::4]
    pin_model = pin.buildModelFromMJCF(str(source_xml.resolve()))
    expected = (design(pin_model, q, dq, ddq) @ physical).reshape(-1, 7)
    resisting = friction(dq, frozen_friction)
    inverse, forward = np.zeros_like(expected), np.zeros_like(expected)
    for index, (position, velocity, acceleration, inertial_torque, friction_torque) in enumerate(
        zip(q, dq, ddq, expected, resisting)
    ):
        data.qpos[:], data.qvel[:], data.qacc[:] = position, velocity, acceleration
        data.qfrc_applied[:] = 0.0
        mujoco.mj_inverse(model, data)
        inverse[index] = data.qfrc_inverse + friction_torque
        data.qfrc_applied[:] = inertial_torque + friction_torque
        data.qfrc_applied[:] -= friction_torque
        mujoco.mj_forward(model, data)
        forward[index] = data.qacc
    np.testing.assert_allclose(inverse, expected + resisting, atol=1e-8, rtol=0)
    np.testing.assert_allclose(forward, ddq, atol=1e-8, rtol=0)
    assert float(np.max(-resisting * dq)) <= 0
    return {"states": len(q), "max_inverse_torque_delta_nm": float(np.max(np.abs(inverse - expected - resisting))),
            "max_forward_acceleration_delta_rad_s2": float(np.max(np.abs(forward - ddq))),
            "profile": str(profile_path.relative_to(output.parent))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw-root", type=Path, default=Path.home() / ".cache/roboarm/fr3-dynamics-id/extracted-7z")
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    results = root / "research/results"
    output = results / "fr3-fixed-friction-inertia"
    prior = read_json(results / "fr3-transmission-identification/benchmark.json")
    stage1 = read_json(results / "fr3-power-law-friction/benchmark.json")
    original = read_json(results / "fr3-public-data-identification/fr3_identified_base_parameters.json")
    xml = root / original["source_model"]
    preprocessing = stage1["preprocessing"]
    frozen_friction = np.asarray(stage1["friction_parameters"]["power_law"])
    _, selected, basis = load_base_map(root / original["base_map"])
    coefficients = np.array([item["identifiedCoefficient"] for item in original["parameters"]])
    np.testing.assert_array_equal(selected, [p["basisColumnSource"]["standardColumn"] for p in original["parameters"]])
    # Our fit uses Pinocchio's 70 inertia columns followed by the seven armatures.
    standard_indices = np.r_[np.arange(70).reshape(7, 10)[:, np.argsort(PINOCCHIO_TO_ROBOARM)].ravel(), 70 + 3 * JOINTS]
    keep = np.isin(selected, standard_indices)
    assert int(keep.sum()) == stage1["fixed_base_parameter_count"]
    np.testing.assert_array_equal(basis[~keep][:, standard_indices], 0)
    columns = np.array([np.flatnonzero(standard_indices == index).item() for index in selected[keep]])
    fixed = np.zeros(INERTIA_COUNT)
    fixed[columns] = coefficients[keep]

    train = [args.raw_root / "train" / name for name in sorted(prior["training_files"] + prior["calibration_files"])]
    test = [args.raw_root / "test" / name for name in prior["held_out_files"]]
    init = xml, preprocessing, frozen_friction
    with ProcessPoolExecutor(args.workers, initializer=setup, initargs=init) as pool:
        pairs = list(pool.map(moments, train))
    primary, alternate = (sum(parts[1:], parts[0]) for parts in zip(*pairs))
    assert primary.count == alternate.count == original["training"]["joint_row_count"]
    print(f"Preprocessed {len(train)} training trajectories", flush=True)
    nominal, _ = nominal_rigid(xml)
    center = np.r_[nominal, FIXED_ARMATURE]
    blocks, scale = inertia_geometry(nominal)
    scale = scale[:INERTIA_COUNT, :INERTIA_COUNT].copy()
    scale[70:, 70:] = np.diag(FIXED_ARMATURE)
    scaled_map = basis[keep][:, standard_indices] @ scale
    assert np.linalg.matrix_rank(scaled_map) == len(columns)
    _, _, right = np.linalg.svd(scaled_map, full_matrices=True)
    null = right[len(columns):].T
    unconstrained = fit_unconstrained(primary, columns)
    unconstrained_alternate = fit_unconstrained(alternate, columns)
    physical, fit = fit_physical(primary, center, blocks, scale, null)
    refit_alternate, alternate_fit = fit_physical(alternate, center, blocks, scale, null)
    refit_bounded, bounded_fit = fit_physical(alternate, center, blocks, scale, null, cad_bounds=True)
    print(f"Physical fit {fit['status']}; training RMSE {fit['training_rmse_nm']:.6f} N·m", flush=True)
    parameters = np.stack((fixed, unconstrained, physical, unconstrained_alternate, refit_alternate, refit_bounded))

    names = MAIN_NAMES + DIAGNOSTIC_NAMES
    squared = np.zeros((7, len(names)))
    count = 0
    trajectory_rows, primary_errors, diagnostic_errors, inertial_torques, observed = [], [], [], [], []
    with ProcessPoolExecutor(args.workers, initializer=setup, initargs=(*init, parameters)) as pool:
        for index, (path, (errors, inertial_torque, measured)) in enumerate(zip(test, pool.map(evaluate, test)), 1):
            totals = np.sum(errors**2, axis=0)
            squared += totals
            count += len(errors)
            for name, values in zip(names, totals.T):
                metric = scores(values, len(errors))
                trajectory_rows.append([path.name, name, len(errors), *metric["joint_rmse_nm"], metric["pooled_rmse_nm"]])
            primary_errors.append(errors[..., 2])
            diagnostic_errors.append(errors[..., names.index("alternate_acceleration_only")])
            inertial_torques.append(inertial_torque)
            observed.append(measured)
            if index % 100 == 0:
                print(f"Compared {index}/{len(test)} held-out trajectories", flush=True)

    assert len(test) == len(set(test)) == stage1["held_out_trajectories"] == 400
    assert count == stage1["held_out_states"]
    summary = {name: scores(values, count) for name, values in zip(names, squared.T)}
    for metric in ("pooled_rmse_nm", "joint_rmse_nm"):
        np.testing.assert_allclose(summary["fixed_inertia"][metric], stage1["metrics"]["power_law"][metric], atol=1e-12, rtol=0)
    raw, sensitivity, inertial, measured = (np.concatenate(items) for items in (
        primary_errors, diagnostic_errors, inertial_torques, observed))
    delta = sensitivity - raw
    low, high = np.quantile(np.abs(inertial), [0.25, 0.75], axis=0)
    physical_error2 = raw**2
    group = [np.abs(inertial) <= low, np.abs(inertial) >= high]
    runtime_check = export_and_check(output / "models", xml, physical, frozen_friction, args.raw_root / "test" / EXAMPLE, preprocessing)
    link_data = [inertial_origin_to_com(link) for link in physical[:70].reshape(7, 10)]
    physical_fit = {**fit, "link_com_m": [com.tolist() for _, com, _ in link_data]}
    report = {
        "train_trajectories": len(train), "held_out_trajectories": len(test), "held_out_states": count,
        "primary_preprocessing": preprocessing, "frozen_friction": frozen_friction.tolist(),
        "solver": "CLARABEL SDP, positive definite link pseudo-inertia, nonnegative armature, CAD prior in the numerical null space",
        "physical_fit": physical_fit, "alternate_acceleration_fit": alternate_fit,
        "alternate_cad_bounded_fit": {**bounded_fit, "mass_and_armature_cad_multipliers": [0.5, 1.5]},
        "unconstrained_training_rmse_nm": primary.rmse(unconstrained), "metrics": summary,
        "diagnostics": {
            "alternate_acceleration": {"step_s": TIMESTEP, "window": WINDOW, "order": 3,
                                       "identical_evaluation_timestamps": True},
            "j1_to_j4_share_of_physical_squared_error": float(physical_error2[:, :4].sum() / physical_error2.sum()),
            "physical_mean_error_nm": raw.mean(axis=0).tolist(),
            "measured_torque_std_nm": measured.std(axis=0).tolist(),
            "mass_times_acceleration_rms_nm": np.sqrt(np.mean(inertial**2, axis=0)).tolist(),
            "acceleration_only_prediction_change_rms_nm": np.sqrt(np.mean(delta**2, axis=0)).tolist(),
            "inertial_torque_quartile_rmse_nm": {
                label: np.sqrt(np.sum(physical_error2, where=mask, axis=0) / mask.sum(axis=0)).tolist()
                for label, mask in zip(("lowest", "highest"), group)
            },
        },
        "mujoco_check": runtime_check,
    }
    save_json(output / "benchmark.json", report)
    labels = [f"J{joint + 1}_rmse_nm" for joint in JOINTS]
    with (output / "per_trajectory.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["trajectory", "model", "states", *labels, "pooled_rmse_nm"])
        writer.writerows(trajectory_rows)
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
