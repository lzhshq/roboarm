#!/usr/bin/env python3
"""Identify RoboArm FR3 base parameters from raw measured Franka trajectories."""

from __future__ import annotations

import argparse
import csv
import json
import math
from itertools import chain
from pathlib import Path

import mujoco
import numpy as np
import pinocchio as pin
from scipy.signal import savgol_filter


JOINT_COUNT = 7
STANDARD_PARAMETER_COUNT = 91
BASE_PARAMETER_COUNT = 62
INERTIAL_LABELS = ("m", "hx", "hy", "hz", "Ixx", "Iyy", "Izz", "Ixy", "Ixz", "Iyz")
JOINT_TERMS = ("armature", "viscous", "coulomb")

# Pinocchio Inertia uses [m, mx, my, mz, Ixx, Ixy, Iyy, Ixz, Iyz, Izz].
# RoboArm's regressor uses [m, hx, hy, hz, Ixx, Iyy, Izz, Ixy, Ixz, Iyz].
PINOCCHIO_TO_ROBOARM = np.array([0, 1, 2, 3, 4, 6, 9, 5, 7, 8], dtype=int)


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--train-dir", type=Path, required=True)
    parser.add_argument("--test-csv", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument(
        "--xml",
        type=Path,
        default=Path("browser-check/public/fr3-browser.xml"),
        help="RoboArm FR3 MuJoCo model",
    )
    parser.add_argument(
        "--base-map",
        type=Path,
        default=Path("experiments/fr3-base-parameter-map.json"),
    )
    parser.add_argument("--stride", type=int, default=10)
    parser.add_argument("--test-stride", type=int, default=10)
    parser.add_argument("--probe-stride", type=int, default=50)
    parser.add_argument("--savgol-window", type=int, default=21)
    parser.add_argument("--savgol-polyorder", type=int, default=3)
    parser.add_argument("--max-train-files", type=int, default=None)
    parser.add_argument(
        "--published-test-npz",
        type=Path,
        default=None,
        help="Optional author NPZ used to cross-check raw tau_J and timestamps",
    )
    return parser.parse_args()


def load_raw_csv(path: Path) -> dict[str, np.ndarray]:
    required = ["ros_time_ns"]
    required += [f"{signal}_{joint}" for signal in ("q", "dq", "tau_J") for joint in range(7)]

    with path.open("rb") as stream:
        header = [value.decode("utf-8-sig").strip() for value in stream.readline().split(b",")]
        indices = {name: header.index(name) for name in required}
        first_fields = stream.readline().split(b",")
        if not first_fields or len(first_fields) < len(header):
            raise ValueError(f"{path}: expected a data row after the header")
        first_time = int(first_fields[indices["ros_time_ns"]])

        times: list[float] = []
        values: list[list[float]] = []
        for line_number, line in enumerate(
            chain((b",".join(first_fields),), stream), start=2
        ):
            fields = line.split(b",")
            if len(fields) != len(header):
                raise ValueError(
                    f"{path}:{line_number}: expected {len(header)} columns, received {len(fields)}"
                )
            time_ns = int(fields[indices["ros_time_ns"]])
            times.append((time_ns - first_time) * 1e-9)
            values.append(
                [float(fields[indices[name]]) for name in required[1:]]
            )

    array = np.asarray(values, dtype=np.float64)
    time = np.asarray(times, dtype=np.float64)
    if len(time) < 3:
        raise ValueError(f"{path}: fewer than three samples")
    if not np.isfinite(time).all() or np.any(np.diff(time) <= 0.0):
        raise ValueError(f"{path}: timestamps are not strictly increasing")
    if not np.isfinite(array).all():
        raise ValueError(f"{path}: non-finite signal value")
    return {
        "time": time,
        "q": array[:, 0:7],
        "qd": array[:, 7:14],
        "tau": array[:, 14:21],
    }


def preprocess_trajectory(
    path: Path, window: int, polyorder: int
) -> dict[str, np.ndarray | float]:
    raw = load_raw_csv(path)
    if window % 2 == 0 or window < 5 or polyorder >= window:
        raise ValueError("Savitzky-Golay window must be odd and larger than polyorder")
    qdd = np.gradient(raw["qd"], raw["time"], axis=0, edge_order=2)
    usable_window = min(window, len(qdd) if len(qdd) % 2 else len(qdd) - 1)
    if usable_window >= 5 and usable_window > polyorder:
        qdd = savgol_filter(qdd, usable_window, polyorder, axis=0, mode="interp")
    return {**raw, "qdd": qdd, "median_dt_s": float(np.median(np.diff(raw["time"])))}


def load_base_map(path: Path) -> tuple[dict, np.ndarray, np.ndarray]:
    model_map = json.loads(path.read_text(encoding="utf-8"))
    selected = np.asarray(model_map["selectedColumns"], dtype=int)
    if len(selected) != BASE_PARAMETER_COUNT:
        raise ValueError(f"Expected {BASE_PARAMETER_COUNT} selected columns, received {len(selected)}")
    basis = np.zeros((BASE_PARAMETER_COUNT, STANDARD_PARAMETER_COUNT), dtype=np.float64)
    for row, base_parameter in enumerate(model_map["baseParameters"]):
        for term in base_parameter["terms"]:
            basis[row, int(term["standardColumn"])] += float(term["coefficient"])
    return model_map, selected, basis


def parameter_labels() -> list[dict[str, str | int]]:
    labels: list[dict[str, str | int]] = []
    for joint in range(JOINT_COUNT):
        for parameter in INERTIAL_LABELS:
            labels.append(
                {"standardColumn": len(labels), "body": f"fr3_link{joint + 1}", "parameter": parameter, "kind": "inertia"}
            )
    for joint in range(JOINT_COUNT):
        for kind in JOINT_TERMS:
            labels.append(
                {"standardColumn": len(labels), "body": f"fr3_link{joint + 1}", "parameter": kind, "kind": kind}
            )
    return labels


def quaternion_to_rotation(quaternion: np.ndarray) -> np.ndarray:
    w, x, y, z = quaternion
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def extract_nominal_standard_parameters(xml_path: Path) -> tuple[mujoco.MjModel, np.ndarray]:
    model = mujoco.MjModel.from_xml_path(str(xml_path.resolve()))
    if model.nq != JOINT_COUNT or model.nv != JOINT_COUNT:
        raise ValueError(f"Expected seven joints, received nq={model.nq}, nv={model.nv}")
    parameters: list[float] = []
    joint_ids = [model.joint(f"fr3_joint{joint + 1}").id for joint in range(JOINT_COUNT)]
    for joint_id in joint_ids:
        body_id = int(model.jnt_bodyid[joint_id])
        mass = float(model.body_mass[body_id])
        com = np.asarray(model.body_ipos[body_id], dtype=np.float64)
        rotation = quaternion_to_rotation(np.asarray(model.body_iquat[body_id], dtype=np.float64))
        inertia_principal = np.diag(np.asarray(model.body_inertia[body_id], dtype=np.float64))
        inertia_com = rotation @ inertia_principal @ rotation.T
        inertia_origin = inertia_com + mass * (np.dot(com, com) * np.eye(3) - np.outer(com, com))
        first_moment = mass * com
        parameters.extend(
            [
                mass,
                *first_moment,
                inertia_origin[0, 0],
                inertia_origin[1, 1],
                inertia_origin[2, 2],
                inertia_origin[0, 1],
                inertia_origin[0, 2],
                inertia_origin[1, 2],
            ]
        )
    for joint_id in joint_ids:
        dof = int(model.jnt_dofadr[joint_id])
        parameters.extend(
            [
                float(model.dof_armature[dof]),
                float(model.dof_damping[dof]),
                float(model.dof_frictionloss[dof]),
            ]
        )
    return model, np.asarray(parameters, dtype=np.float64)


def compute_standard_regressor(
    pin_model: pin.Model, pin_data: pin.Data, q: np.ndarray, qd: np.ndarray, qdd: np.ndarray
) -> np.ndarray:
    joint_regressor = np.asarray(
        pin.computeJointTorqueRegressor(
            pin_model,
            pin_data,
            np.asarray(q, dtype=np.float64),
            np.asarray(qd, dtype=np.float64),
            np.asarray(qdd, dtype=np.float64),
        ),
        dtype=np.float64,
    )
    rigid = joint_regressor.reshape(JOINT_COUNT, JOINT_COUNT, 10)[:, :, PINOCCHIO_TO_ROBOARM].reshape(7, 70)
    additional = np.zeros((JOINT_COUNT, 21), dtype=np.float64)
    for joint in range(JOINT_COUNT):
        additional[joint, 3 * joint] = qdd[joint]
        additional[joint, 3 * joint + 1] = qd[joint]
        additional[joint, 3 * joint + 2] = np.sign(qd[joint])
    return np.hstack((rigid, additional))


def build_base_design(
    pin_model: pin.Model,
    pin_data: pin.Data,
    q: np.ndarray,
    qd: np.ndarray,
    qdd: np.ndarray,
    selected: np.ndarray,
) -> np.ndarray:
    design = np.empty((len(q) * JOINT_COUNT, len(selected)), dtype=np.float64)
    for sample in range(len(q)):
        standard = compute_standard_regressor(
            pin_model, pin_data, q[sample], qd[sample], qdd[sample]
        )
        beginning = sample * JOINT_COUNT
        design[beginning : beginning + JOINT_COUNT] = standard[:, selected]
    return design


def check_model_consistency(
    xml_path: Path,
    pin_model: pin.Model,
    selected: np.ndarray,
    basis: np.ndarray,
    nominal: np.ndarray,
) -> dict[str, float]:
    rng = np.random.default_rng(20261229)
    data = pin_model.createData()
    mujoco_model, _ = extract_nominal_standard_parameters(xml_path)
    mujoco_data = mujoco.MjData(mujoco_model)
    joint_ids = [mujoco_model.joint(f"fr3_joint{joint + 1}").id for joint in range(JOINT_COUNT)]
    home = np.asarray(mujoco_model.key("home").qpos, dtype=np.float64)
    maximum_mujoco_residual = 0.0
    maximum_map_residual = 0.0
    for _ in range(20):
        q = home + rng.uniform(-0.08, 0.08, JOINT_COUNT)
        qd = rng.uniform(-1.5, 1.5, JOINT_COUNT)
        qdd = rng.uniform(-4.0, 4.0, JOINT_COUNT)
        standard = compute_standard_regressor(pin_model, data, q, qd, qdd)
        maximum_map_residual = max(
            maximum_map_residual,
            float(np.max(np.abs(standard[:, selected] @ basis - standard))),
        )

        for joint, joint_id in enumerate(joint_ids):
            mujoco_data.qpos[int(mujoco_model.jnt_qposadr[joint_id])] = q[joint]
            mujoco_data.qvel[int(mujoco_model.jnt_dofadr[joint_id])] = qd[joint]
        mujoco.mj_forward(mujoco_model, mujoco_data)
        if mujoco_data.ncon > 0:
            continue
        for joint, joint_id in enumerate(joint_ids):
            mujoco_data.qacc[int(mujoco_model.jnt_dofadr[joint_id])] = qdd[joint]
        mujoco.mj_inverse(mujoco_model, mujoco_data)
        if mujoco_data.ncon > 0:
            continue
        inverse_torque = np.asarray(
            [mujoco_data.qfrc_inverse[int(mujoco_model.jnt_dofadr[joint_id])] for joint_id in joint_ids]
        )
        predicted = standard @ nominal
        maximum_mujoco_residual = max(
            maximum_mujoco_residual, float(np.max(np.abs(predicted - inverse_torque)))
        )
    if maximum_mujoco_residual > 1e-8:
        raise RuntimeError(f"Regressor/nominal parameter mismatch: {maximum_mujoco_residual} N m")
    if maximum_map_residual > 1e-8:
        raise RuntimeError(f"Fixed base map does not reconstruct the regressor: {maximum_map_residual}")
    return {
        "max_absolute_nominal_vs_mujoco_inverse_dynamics_nm": maximum_mujoco_residual,
        "max_absolute_fixed_base_map_residual": maximum_map_residual,
    }


def update_augmented_qr(previous: np.ndarray | None, design: np.ndarray, target: np.ndarray) -> np.ndarray:
    block_factor = np.linalg.qr(
        np.column_stack((design, target)), mode="reduced"
    )[1]
    if previous is None:
        return block_factor
    return np.linalg.qr(np.vstack((previous, block_factor)), mode="reduced")[1]


def main() -> None:
    args = parse_arguments()
    if args.stride < 1 or args.test_stride < 1 or args.probe_stride < 1:
        raise ValueError("All strides must be positive integers")
    args.output_dir.mkdir(parents=True, exist_ok=True)

    train_files = sorted(args.train_dir.glob("trajectory_*.csv"))
    if args.max_train_files is not None:
        train_files = train_files[: args.max_train_files]
    if not train_files:
        raise FileNotFoundError(f"No trajectory_*.csv files in {args.train_dir}")

    base_map, selected, basis = load_base_map(args.base_map)
    pin_model = pin.buildModelFromMJCF(str(args.xml.resolve()))
    pin_data = pin_model.createData()
    mujoco_model, nominal_parameters = extract_nominal_standard_parameters(args.xml)
    consistency = check_model_consistency(
        args.xml, pin_model, selected, basis, nominal_parameters
    )

    # Estimate fixed column scales from a small, deterministic subset.
    probe_files = train_files[:: max(1, len(train_files) // 10)][:10]
    column_squares = np.zeros(BASE_PARAMETER_COUNT, dtype=np.float64)
    probe_rows = 0
    for path in probe_files:
        trajectory = preprocess_trajectory(path, args.savgol_window, args.savgol_polyorder)
        indices = np.arange(0, len(trajectory["time"]), args.probe_stride)
        design = build_base_design(
            pin_model,
            pin_data,
            trajectory["q"][indices],
            trajectory["qd"][indices],
            trajectory["qdd"][indices],
            selected,
        )
        column_squares += np.square(design).sum(axis=0)
        probe_rows += len(design)
    scales = np.sqrt(column_squares / max(1, probe_rows))
    if not np.isfinite(scales).all() or np.any(scales <= 1e-12):
        raise RuntimeError("The training probe does not excite every fixed base-parameter column")

    # Stream every training trajectory through an augmented QR factorization.
    concise_qr: np.ndarray | None = None
    training_rows = 0
    training_samples = 0
    skipped: list[dict[str, str | int]] = []
    file_records: list[dict[str, str | int | float]] = []
    for index, path in enumerate(train_files, start=1):
        try:
            trajectory = preprocess_trajectory(
                path, args.savgol_window, args.savgol_polyorder
            )
        except ValueError as error:
            skipped.append({"file": path.name, "reason": str(error)})
            continue
        indices = np.arange(0, len(trajectory["time"]), args.stride)
        design = build_base_design(
            pin_model,
            pin_data,
            trajectory["q"][indices],
            trajectory["qd"][indices],
            trajectory["qdd"][indices],
            selected,
        )
        target = trajectory["tau"][indices].reshape(-1)
        concise_qr = update_augmented_qr(
            concise_qr, design / scales[None, :], target
        )
        training_rows += len(target)
        training_samples += len(indices)
        file_records.append(
            {
                "file": path.name,
                "raw_samples": len(trajectory["time"]),
                "used_samples": len(indices),
                "duration_s": float(trajectory["time"][-1]),
                "median_dt_s": float(trajectory["median_dt_s"]),
            }
        )
        if index % 10 == 0 or index == len(train_files):
            print(
                f"Fit {index}/{len(train_files)} files: "
                f"{training_samples} states, {training_rows} joint rows",
                flush=True,
            )

    if concise_qr is None:
        raise RuntimeError("No training trajectory contained at least three samples")
    scaled_triangular = concise_qr[:BASE_PARAMETER_COUNT, :BASE_PARAMETER_COUNT]
    scaled_target = concise_qr[:BASE_PARAMETER_COUNT, BASE_PARAMETER_COUNT]
    scaled_parameters = np.linalg.solve(scaled_triangular, scaled_target)
    identified_parameters = scaled_parameters / scales
    diagonal = np.abs(np.diag(scaled_triangular))
    condition_estimate = float(diagonal.max() / diagonal.min())
    training_residual = float(concise_qr[BASE_PARAMETER_COUNT, BASE_PARAMETER_COUNT])
    training_rmse = abs(training_residual) / math.sqrt(training_rows)
    nominal_base = basis @ nominal_parameters

    # Held-out trajectory: the same measured states feed both models.
    test = preprocess_trajectory(args.test_csv, args.savgol_window, args.savgol_polyorder)
    test_indices = np.arange(0, len(test["time"]), args.test_stride)
    test_time = test["time"][test_indices]
    test_measured = test["tau"][test_indices]
    nominal_prediction = np.empty_like(test_measured)
    identified_prediction = np.empty_like(test_measured)
    for sample, index in enumerate(test_indices):
        standard = compute_standard_regressor(
            pin_model,
            pin_data,
            test["q"][index],
            test["qd"][index],
            test["qdd"][index],
        )
        nominal_prediction[sample] = standard @ nominal_parameters
        identified_prediction[sample] = standard[:, selected] @ identified_parameters

    nominal_error = nominal_prediction - test_measured
    identified_error = identified_prediction - test_measured
    nominal_rmse = np.sqrt(np.mean(np.square(nominal_error), axis=0))
    identified_rmse = np.sqrt(np.mean(np.square(identified_error), axis=0))
    nominal_overall = float(np.sqrt(np.mean(np.square(nominal_error))))
    identified_overall = float(np.sqrt(np.mean(np.square(identified_error))))
    improvement = 100.0 * (nominal_rmse - identified_rmse) / np.maximum(nominal_rmse, 1e-12)

    label_table = parameter_labels()
    parameter_records = []
    for index, base_parameter in enumerate(base_map["baseParameters"]):
        selected_column = int(selected[index])
        parameter_records.append(
            {
                "index": index + 1,
                "basisColumnSource": label_table[selected_column],
                "standardParameterCombination": [
                    {**term, **label_table[int(term["standardColumn"])]} for term in base_parameter["terms"]
                ],
                "nominalCoefficient": float(nominal_base[index]),
                "identifiedCoefficient": float(identified_parameters[index]),
                "difference": float(identified_parameters[index] - nominal_base[index]),
            }
        )

    published_crosscheck = None
    if args.published_test_npz is not None:
        with np.load(args.published_test_npz, allow_pickle=False) as published:
            if published["measured"].shape != test_measured.shape:
                raise RuntimeError(
                    f"Published NPZ shape {published['measured'].shape} does not match "
                    f"raw test shape {test_measured.shape}"
                )
            published_crosscheck = {
                "source": str(args.published_test_npz),
                "max_absolute_tau_difference_nm": float(
                    np.max(np.abs(published["measured"] - test_measured))
                ),
                "max_absolute_time_difference_s": float(
                    np.max(np.abs(published["time"] - test_time))
                ),
            }

    prediction_path = args.output_dir / "fr3_trajectory_001_predictions.csv"
    header = ["time_s"]
    header += [f"measured_J{joint + 1}_Nm" for joint in range(JOINT_COUNT)]
    header += [f"nominal_J{joint + 1}_Nm" for joint in range(JOINT_COUNT)]
    header += [f"identified_J{joint + 1}_Nm" for joint in range(JOINT_COUNT)]
    with prediction_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        for sample in range(len(test_time)):
            row = [float(test_time[sample])]
            row += test_measured[sample].astype(float).tolist()
            row += nominal_prediction[sample].astype(float).tolist()
            row += identified_prediction[sample].astype(float).tolist()
            writer.writerow(row)

    rmse_path = args.output_dir / "fr3_trajectory_001_rmse.csv"
    with rmse_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            ["joint", "nominal_rmse_Nm", "identified_rmse_Nm", "improvement_percent"]
        )
        for joint in range(JOINT_COUNT):
            writer.writerow(
                [
                    f"J{joint + 1}",
                    f"{nominal_rmse[joint]:.12g}",
                    f"{identified_rmse[joint]:.12g}",
                    f"{improvement[joint]:.12g}",
                ]
            )
        writer.writerow(
            [
                "all_joints",
                f"{nominal_overall:.12g}",
                f"{identified_overall:.12g}",
                f"{100.0 * (nominal_overall - identified_overall) / nominal_overall:.12g}",
            ]
        )

    identified_path = args.output_dir / "fr3_identified_base_parameters.json"
    identified_path.write_text(
        json.dumps(
            {
                "model": "RoboArm FR3 seven-link MuJoCo model",
                "source_model": str(args.xml),
                "base_map": str(args.base_map),
                "method": "ordinary least squares solved by augmented QR on fixed independent columns",
                "target": "measured tau_J",
                "parameter_count": BASE_PARAMETER_COUNT,
                "training": {
                    "file_count": len(file_records),
                    "sample_count": training_samples,
                    "joint_row_count": training_rows,
                    "skipped_files": skipped,
                    "stride": args.stride,
                    "savgol_window": args.savgol_window,
                    "savgol_polyorder": args.savgol_polyorder,
                    "condition_estimate": condition_estimate,
                    "training_rmse_nm": training_rmse,
                },
                "parameters": parameter_records,
            },
            ensure_ascii=False,
            indent=2,
        ),
        encoding="utf-8",
    )

    summary = {
        "model": {
            "xml": str(args.xml.resolve()),
            "standard_parameter_count": STANDARD_PARAMETER_COUNT,
            "fixed_independent_column_count": BASE_PARAMETER_COUNT,
            "consistency_checks": consistency,
        },
        "data": {
            "official_package": {
                "doi": "10.57760/sciencedb.018e2",
                "archive": "raw.rar",
                "archive_md5": "f498654edd64e78a940dc59ed896e893",
                "archive_bytes": 3044089679,
                "published_package_contents": {"train_csv": 100, "test_csv": 400},
                "manifest_references": {"train_csv": 186, "test_csv": 500},
            },
            "training": {
                "directory": str(args.train_dir.resolve()),
                "file_count": len(file_records),
                "sample_count": training_samples,
                "joint_row_count": training_rows,
                "skipped_files": skipped,
                "files": file_records,
            },
            "held_out_test": {
                "file": args.test_csv.name,
                "raw_samples": len(test["time"]),
                "evaluated_samples": len(test_indices),
                "duration_s": float(test["time"][-1]),
                "stride": args.test_stride,
                "median_dt_s": float(test["median_dt_s"]),
                "timestamps_are_strictly_increasing": bool(np.all(np.diff(test["time"]) > 0)),
                "published_npz_crosscheck": published_crosscheck,
            },
            "preprocessing": {
                "acceleration": "np.gradient(measured dq, measured time, edge_order=2), then Savitzky-Golay smoothing",
                "savgol_window": args.savgol_window,
                "savgol_polyorder": args.savgol_polyorder,
                "savgol_mode": "interp",
                "q_qd_tau_smoothed": False,
            },
        },
        "identification": {
            "method": "ordinary least squares on the 62 fixed RoboArm base-parameter columns, solved by streaming augmented QR",
            "training_rmse_nm": training_rmse,
            "condition_estimate_after_fixed_column_scaling": condition_estimate,
            "base_parameters_file": identified_path.name,
        },
        "test_metrics": {
            "nominal_rmse_per_joint_nm": nominal_rmse.tolist(),
            "identified_rmse_per_joint_nm": identified_rmse.tolist(),
            "improvement_percent_per_joint": improvement.tolist(),
            "nominal_overall_rmse_nm": nominal_overall,
            "identified_overall_rmse_nm": identified_overall,
            "overall_improvement_percent": float(
                100.0 * (nominal_overall - identified_overall) / nominal_overall
            ),
            "definition": "root mean square of model torque minus same-state measured tau_J",
            "state_inputs": "measured q, measured dq, differentiated and smoothed measured qdd for both models",
        },
    }
    summary_path = args.output_dir / "fr3_trajectory_001_summary.json"
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(
        json.dumps(
            {
                "training_files": len(file_records),
                "training_samples": training_samples,
                "condition_estimate": condition_estimate,
                "training_rmse_nm": training_rmse,
                "test_samples": len(test_indices),
                "nominal_overall_rmse_nm": nominal_overall,
                "identified_overall_rmse_nm": identified_overall,
                "overall_improvement_percent": summary["test_metrics"]["overall_improvement_percent"],
                "output_dir": str(args.output_dir),
            },
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
