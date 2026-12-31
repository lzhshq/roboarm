#!/usr/bin/env python3
"""Fit nonlinear speed-dependent friction with RoboArm's other base terms fixed."""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import numpy as np
import pinocchio as pin
from scipy.optimize import minimize_scalar, nnls

from fr3_public_data_identification import build_base_design, load_base_map, preprocess_trajectory


MODELS = ("original_base_62", "constrained_linear", "power_law")
EXPONENT_GRID = np.r_[0.01, 0.02, 0.04, 0.08, 0.12, 0.16, np.linspace(0.2, 3.0, 15)]


def setup(xml, columns, fixed, original, preprocessing):
    global worker
    model = pin.buildModelFromMJCF(str(xml.resolve()))
    worker = model, model.createData(), columns, fixed, original, preprocessing


def sample(path):
    model, data, columns, fixed, original, preprocessing = worker
    record = preprocess_trajectory(path, preprocessing["savgol_window"], preprocessing["order"])
    q, dq, ddq, measured = (record[key][::preprocessing["stride"]] for key in ("q", "qd", "qdd", "tau"))
    inertial = (build_base_design(model, data, q, dq, ddq, columns) @ fixed).reshape(-1, 7)
    return dq, measured - inertial, friction(dq, original)


def friction(speed, parameters):
    coulomb, viscous, exponent = parameters.T
    return (coulomb + viscous * np.abs(speed)**exponent) * np.sign(speed)


def fit_joint(speed, target):
    magnitude = np.abs(speed)
    sign = np.sign(speed)

    def solve(exponent):
        design = np.column_stack((sign, sign * magnitude**exponent))
        weights, error = nnls(design, target)
        return np.r_[weights, exponent], error

    grid = [solve(exponent) for exponent in EXPONENT_GRID]
    best = int(np.argmin([error for _, error in grid]))
    neighbors = EXPONENT_GRID[[max(best - 1, 0), min(best + 1, len(grid) - 1)]]
    optimized = minimize_scalar(lambda exponent: solve(exponent)[1], bounds=neighbors, method="bounded")
    candidates = [*grid, solve(optimized.x)]
    linear = solve(1.0)[0]
    nonlinear = min(candidates, key=lambda candidate: candidate[1])[0]
    return linear, nonlinear


def scores(squared, count):
    return {
        "pooled_rmse_nm": float(np.sqrt(squared.sum() / np.broadcast_to(count, squared.shape).sum())),
        "joint_rmse_nm": np.sqrt(squared / count).tolist(),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw-root", type=Path, default=Path.home() / ".cache/roboarm/fr3-dynamics-id/extracted-7z")
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    results = root / "research/results"
    fit = json.loads((results / "fr3-public-data-identification/fr3_identified_base_parameters.json").read_text())
    prior = json.loads((results / "fr3-transmission-identification/benchmark.json").read_text())
    params = fit["parameters"]
    _, columns, basis = load_base_map(root / fit["base_map"])
    np.testing.assert_array_equal(columns, [parameter["basisColumnSource"]["standardColumn"] for parameter in params])
    coefficients = np.array([parameter["identifiedCoefficient"] for parameter in params])
    joint_columns = 70 + 3 * np.arange(7)[:, None] + np.array([2, 1])
    friction_rows = np.array([[np.flatnonzero(columns == index).item() for index in row] for row in joint_columns])
    np.testing.assert_array_equal(basis[friction_rows.ravel()], np.eye(91)[joint_columns.ravel()])
    keep = ~np.isin(columns, joint_columns)
    np.testing.assert_array_equal(basis[keep][:, joint_columns.ravel()], 0)
    original = np.column_stack((coefficients[friction_rows], np.ones(7)))
    init = root / fit["source_model"], columns[keep], coefficients[keep], original, prior["preprocessing"]

    train = sorted((args.raw_root / "train").glob("trajectory_*.csv"))
    test = [args.raw_root / "test" / name for name in prior["held_out_files"]]
    assert {path.name for path in train} == set(prior["training_files"] + prior["calibration_files"])
    assert len(test) == len(set(test)) == 400
    squared = np.zeros((len(MODELS), 7))
    low_squared = np.zeros_like(squared)
    low_count = np.zeros(7, dtype=int)
    wins = {model: 0 for model in MODELS[:-1]}
    count = 0
    with ProcessPoolExecutor(args.workers, initializer=setup, initargs=init) as pool:
        velocity, target, _ = (np.concatenate(values) for values in zip(*pool.map(sample, train)))
        assert len(velocity) == fit["training"]["sample_count"]
        linear, nonlinear = map(np.stack, zip(*(fit_joint(v, y) for v, y in zip(velocity.T, target.T))))
        print(f"Fitted from {len(train)} training trajectories", flush=True)
        for index, (dq, residual, old_friction) in enumerate(pool.map(sample, test), 1):
            estimates = np.stack((old_friction, friction(dq, linear), friction(dq, nonlinear)))
            error_squared = (estimates - residual)**2
            trajectory_sums = error_squared.sum(axis=1)
            for model_index, name in enumerate(wins):
                wins[name] += int(trajectory_sums[-1].sum() < trajectory_sums[model_index].sum())
            low = np.abs(dq) <= 0.1
            count += len(dq)
            squared += trajectory_sums
            low_count += low.sum(axis=0)
            low_squared += np.sum(error_squared, axis=1, where=low)
            if index % 100 == 0:
                print(f"Compared {index}/{len(test)} held-out trajectories", flush=True)

    assert count == prior["held_out_states"]
    aggregate = {name: scores(total, count) for name, total in zip(MODELS, squared)}
    for metric in ("joint_rmse_nm", "pooled_rmse_nm"):
        np.testing.assert_allclose(aggregate[MODELS[0]][metric], prior["metrics"]["base_62"][metric], rtol=0, atol=1e-12)
    report = {
        "training_trajectories": len(train), "held_out_trajectories": len(test), "held_out_states": count,
        "fixed_base_parameter_count": int(keep.sum()), "preprocessing": prior["preprocessing"],
        "target": "measured tau_J minus the frozen contribution of the 48 non-friction base parameters",
        "friction_formula": "(coulomb + viscous * abs(dq)**exponent) * sign(dq)",
        "parameter_order": ["coulomb_nm", "viscous_coefficient", "exponent"],
        "exponent_range": [float(EXPONENT_GRID[0]), float(EXPONENT_GRID[-1])],
        "exponents_at_search_boundary": [
            f"J{joint}" for joint, exponent in enumerate(nonlinear[:, 2], 1)
            if exponent in (EXPONENT_GRID[0], EXPONENT_GRID[-1])
        ],
        "friction_parameters": {name: values.tolist() for name, values in zip(MODELS, (original, linear, nonlinear))},
        "metrics": aggregate,
        "low_speed_max_abs_rad_s": 0.1,
        "low_speed_joint_state_counts": low_count.tolist(),
        "low_speed_metrics": {name: scores(total, low_count) for name, total in zip(MODELS, low_squared)},
        "power_law_trajectory_wins_against": wins,
    }
    output = results / "fr3-power-law-friction"
    output.mkdir(parents=True, exist_ok=True)
    serialized = json.dumps(report, indent=2, allow_nan=False)
    (output / "benchmark.json").write_text(serialized + "\n")
    print(serialized)


if __name__ == "__main__":
    main()
