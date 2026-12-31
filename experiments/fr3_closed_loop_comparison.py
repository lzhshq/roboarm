#!/usr/bin/env python3
"""Project the RoboArm base-parameter fit to a MuJoCo model and compare closed loops."""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import cvxpy as cp
import mujoco
import numpy as np
import pinocchio as pin

import fr3_public_data_identification as public_id


JOINT_COUNT = 7
BASE_PARAMETER_COUNT = 62
RIGID_PARAMETER_COUNT = 70
FRICTION_PARAMETER_COUNT = 14
PHYSICAL_PARAMETER_COUNT = 84
STANDARD_PARAMETER_COUNT = 91
FIXED_ARMATURE = np.array(
    [0.605721456, 0.605721456, 0.462474144, 0.462474144, 0.205544064, 0.205544064, 0.205544064],
    dtype=np.float64,
)
FRICTION_PRIOR = np.tile(np.array([0.2, 0.003], dtype=np.float64), JOINT_COUNT)
CONTROLLER_K = np.array([1500.0, 1500.0, 1500.0, 1500.0, 900.0, 720.0, 360.0])
CONTROLLER_D = np.array([3.0, 3.0, 3.0, 3.0, 1.5, 1.5, 1.0])
FRICTION_SMOOTHING_RAD_PER_SECOND = 0.4
TORQUE_LIMITS_NM = np.array([87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0])


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--train-dir", type=Path, required=True)
    parser.add_argument("--test-csv", type=Path, required=True)
    parser.add_argument("--trajectory-json", type=Path, required=True)
    parser.add_argument(
        "--base-parameters",
        type=Path,
        default=Path(
            "research/results/fr3-public-data-identification/fr3_identified_base_parameters.json"
        ),
    )
    parser.add_argument(
        "--upstream-root",
        type=Path,
        required=True,
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("research/results/fr3-closed-loop-comparison"),
    )
    parser.add_argument("--stride", type=int, default=10)
    parser.add_argument("--timestep", type=float, default=0.001)
    return parser.parse_args()


def pseudo_inertia(parameters: np.ndarray) -> np.ndarray:
    values = np.asarray(parameters, dtype=np.float64).reshape(10)
    mass = values[0]
    first_moment = values[1:4]
    xx, xy, yy, xz, yz, zz = values[4:10]
    inertia = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]], dtype=np.float64)
    sigma = 0.5 * np.trace(inertia) * np.eye(3) - inertia
    result = np.zeros((4, 4), dtype=np.float64)
    result[:3, :3] = sigma
    result[:3, 3] = first_moment
    result[3, :3] = first_moment
    result[3, 3] = mass
    return result


def pseudo_inertia_basis() -> list[np.ndarray]:
    basis = []
    for index in range(10):
        unit = np.zeros(10, dtype=np.float64)
        unit[index] = 1.0
        basis.append(pseudo_inertia(unit))
    return basis


def inertial_origin_to_com(parameters: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
    values = np.asarray(parameters, dtype=np.float64).reshape(10)
    mass = float(values[0])
    com = values[1:4] / mass
    xx, xy, yy, xz, yz, zz = values[4:10]
    inertia_origin = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]], dtype=np.float64)
    inertia_com = inertia_origin - mass * (float(com @ com) * np.eye(3) - np.outer(com, com))
    inertia_com = 0.5 * (inertia_com + inertia_com.T)
    return mass, com, inertia_com


def load_base_fit(path: Path) -> np.ndarray:
    values = json.loads(path.read_text(encoding="utf-8"))
    parameters = values["parameters"]
    if len(parameters) != BASE_PARAMETER_COUNT:
        raise ValueError(
            f"Expected the 62-coefficient base fit, received {len(parameters)} coefficients"
        )
    return np.array([entry["identifiedCoefficient"] for entry in parameters], dtype=np.float64)


def unknown_indices_roboarm_style() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    # The physical variables use the upstream/Pinocchio rigid order
    # [m, h, Ixx, Ixy, Iyy, Ixz, Iyz, Izz], while RoboArm's regressor uses
    # [m, h, Ixx, Iyy, Izz, Ixy, Ixz, Iyz] and (armature, viscous, coulomb).
    armature_columns = np.array([70 + 3 * joint for joint in range(JOINT_COUNT)], dtype=int)
    author_to_roboarm_regressor_column = np.array([0, 1, 2, 3, 4, 7, 5, 8, 9, 6], dtype=int)
    rigid_columns = np.concatenate(
        [
            10 * joint + author_to_roboarm_regressor_column
            for joint in range(JOINT_COUNT)
        ]
    )
    friction_columns = []
    for joint in range(JOINT_COUNT):
        friction_columns.extend([72 + 3 * joint, 71 + 3 * joint])  # Coulomb, viscous
    unknown_columns = np.concatenate([rigid_columns, np.asarray(friction_columns, dtype=int)])
    return armature_columns, np.asarray(friction_columns, dtype=int), unknown_columns


def project_to_physical(
    train_files: list[Path],
    stride: int,
    selected: np.ndarray,
    beta: np.ndarray,
    pin_model: pin.Model,
    prior84: np.ndarray,
) -> tuple[np.ndarray, dict]:
    pin_data = pin_model.createData()
    armature_columns, _, unknown_columns = unknown_indices_roboarm_style()
    hessian = np.zeros((PHYSICAL_PARAMETER_COUNT, PHYSICAL_PARAMETER_COUNT), dtype=np.float64)
    gradient = np.zeros(PHYSICAL_PARAMETER_COUNT, dtype=np.float64)
    target_squared = 0.0
    sample_count = 0
    row_count = 0

    for file_index, path in enumerate(train_files, start=1):
        trajectory = public_id.preprocess_trajectory(path, 21, 3)
        indices = np.arange(0, len(trajectory["time"]), stride)
        for index in indices:
            standard = public_id.compute_standard_regressor(
                pin_model,
                pin_data,
                trajectory["q"][index],
                trajectory["qd"][index],
                trajectory["qdd"][index],
            )
            base_prediction = standard[:, selected] @ beta
            target = base_prediction - standard[:, armature_columns] @ FIXED_ARMATURE
            unknown_design = standard[:, unknown_columns]
            hessian += unknown_design.T @ unknown_design
            gradient += unknown_design.T @ target
            target_squared += float(target @ target)
            row_count += JOINT_COUNT
        sample_count += len(indices)
        if file_index % 20 == 0 or file_index == len(train_files):
            print(f"Projection design {file_index}/{len(train_files)} files", flush=True)

    del target_squared
    eigenvalues, eigenvectors = np.linalg.eigh(hessian)
    maximum_eigenvalue = max(float(eigenvalues.max()), 0.0)
    null_mask = eigenvalues < (1e-5**2) * maximum_eigenvalue
    null_vectors = eigenvectors[:, null_mask]
    data_weight = 1e-4
    null_weight = 1.0
    regularizer = data_weight * np.eye(PHYSICAL_PARAMETER_COUNT)
    if null_vectors.size:
        regularizer += (null_weight - data_weight) * (null_vectors @ null_vectors.T)
    objective_hessian = hessian + regularizer
    objective_hessian = 0.5 * (objective_hessian + objective_hessian.T)
    objective_linear = gradient + regularizer @ prior84
    minimum_objective_eigenvalue = float(np.linalg.eigvalsh(objective_hessian).min())

    parameters = cp.Variable(PHYSICAL_PARAMETER_COUNT)
    objective = cp.Minimize(
        0.5 * cp.quad_form(parameters, cp.psd_wrap(objective_hessian))
        - objective_linear @ parameters
    )
    constraints = [parameters[RIGID_PARAMETER_COUNT:] >= 0.0]
    basis = pseudo_inertia_basis()
    for joint in range(JOINT_COUNT):
        start = 10 * joint
        block = sum(basis[index] * parameters[start + index] for index in range(10))
        constraints.append(block >> 1e-6 * np.eye(4))
    problem = cp.Problem(objective, constraints)
    solver_status = []
    solution = None
    for solver_name in ("CLARABEL", "SCS"):
        solver = getattr(cp, solver_name, None)
        if solver is None:
            continue
        try:
            if solver_name == "CLARABEL":
                options = dict(
                    tol_gap_abs=1e-8,
                    tol_feas=1e-8,
                    tol_gap_rel=1e-8,
                    max_iter=1000,
                )
            else:
                options = dict(eps=1e-7, max_iters=50000)
            problem.solve(solver=solver, verbose=False, **options)
        except Exception as error:
            solver_status.append(f"{solver_name}: {type(error).__name__}: {error}")
            continue
        solver_status.append(f"{solver_name}: {problem.status}")
        if problem.status in ("optimal", "optimal_inaccurate") and parameters.value is not None:
            candidate = np.asarray(parameters.value, dtype=np.float64)
            minimum_pseudo = min(
                np.linalg.eigvalsh(
                    pseudo_inertia(candidate[10 * joint : 10 * (joint + 1)])
                ).min()
                for joint in range(JOINT_COUNT)
            )
            solver_status[-1] += (
                f" (min pseudo={minimum_pseudo:.3e}, "
                f"min friction={candidate[RIGID_PARAMETER_COUNT:].min():.3e})"
            )
            if (
                np.isfinite(candidate).all()
                and minimum_pseudo >= 1e-6 - 1e-8
                and candidate[RIGID_PARAMETER_COUNT:].min() >= -1e-8
            ):
                candidate[RIGID_PARAMETER_COUNT:] = np.maximum(
                    candidate[RIGID_PARAMETER_COUNT:], 0.0
                )
                solution = candidate
                break
    if solution is None:
        raise RuntimeError("Physical projection failed: " + "; ".join(solver_status))

    physical = []
    for joint in range(JOINT_COUNT):
        block = solution[10 * joint : 10 * (joint + 1)]
        mass, com, inertia_com = inertial_origin_to_com(block)
        physical.append(
            {
                "link": f"fr3_link{joint + 1}",
                "mass_kg": float(mass),
                "com_m": com.tolist(),
                "inertia_com_kg_m2": inertia_com.tolist(),
                "pseudo_inertia_min_eigenvalue": float(
                    np.linalg.eigvalsh(pseudo_inertia(block)).min()
                ),
            }
        )

    diagnostics = {
        "method": (
            "project the previous RoboArm 62-base-parameter torque predictions onto a "
            "physically feasible 70-link + 14-friction model with the same fixed armature "
            "using a PSD pseudo-inertia SDP and null-space prior regularization"
        ),
        "training_file_count": len(train_files),
        "training_sample_count": sample_count,
        "training_joint_row_count": row_count,
        "rank": int((~null_mask).sum()),
        "nullity": int(null_mask.sum()),
        "solver_status": solver_status,
        "data_weight": data_weight,
        "null_weight": null_weight,
        "minimum_objective_hessian_eigenvalue": minimum_objective_eigenvalue,
        "minimum_pseudo_inertia_eigenvalue": float(
            min(entry["pseudo_inertia_min_eigenvalue"] for entry in physical)
        ),
        "friction_coulomb_nm": solution[70::2].tolist(),
        "friction_viscous_nm_per_rad_s": solution[71::2].tolist(),
        "physical_links": physical,
    }
    return solution, diagnostics


def load_experiment_csv(path: Path) -> dict[str, np.ndarray]:
    required = ["ros_time_ns"]
    required += [f"{signal}_{joint}" for signal in ("q", "dq", "tau_J") for joint in range(JOINT_COUNT)]
    with path.open("rb") as stream:
        header = [value.decode("utf-8-sig").strip() for value in stream.readline().split(b",")]
        indices = {name: header.index(name) for name in required}
        first_line = stream.readline().split(b",")
        first_time = int(first_line[indices["ros_time_ns"]])
        rows = [first_line]
        rows.extend(line.split(b",") for line in stream)
    values = np.asarray(
        [[float(row[indices[name]]) for name in required[1:]] for row in rows],
        dtype=np.float64,
    )
    time = np.asarray(
        [(int(row[indices["ros_time_ns"]]) - first_time) * 1e-9 for row in rows],
        dtype=np.float64,
    )
    return {
        "time": time,
        "q": values[:, 0:7],
        "dq": values[:, 7:14],
        "tau": values[:, 14:21],
    }


def simulate_closed_loop(
    model_path: Path,
    trajectory,
    friction: np.ndarray,
    timestep: float,
    save_rate: float = 1000.0,
) -> dict[str, np.ndarray]:
    model = mujoco.MjModel.from_xml_path(str(model_path))
    model.opt.timestep = timestep
    data = mujoco.MjData(model)
    data.qpos[:JOINT_COUNT] = trajectory.initial_q
    data.qvel[:JOINT_COUNT] = 0.0
    mujoco.mj_forward(model, data)
    if model.nq != JOINT_COUNT or model.nv != JOINT_COUNT or model.nu != JOINT_COUNT:
        raise ValueError(
            f"Unexpected MuJoCo dimensions nq={model.nq}, nv={model.nv}, nu={model.nu}"
        )
    save_stride = max(1, int(round(1.0 / (save_rate * timestep))))
    step_count = int(math.ceil(trajectory.duration / timestep))
    count = step_count // save_stride + 1 + int(step_count % save_stride != 0)
    result = {
        "time": np.zeros(count),
        "q": np.zeros((count, JOINT_COUNT)),
        "dq": np.zeros((count, JOINT_COUNT)),
        "q_d": np.zeros((count, JOINT_COUNT)),
        "dq_d": np.zeros((count, JOINT_COUNT)),
        "tau": np.zeros((count, JOINT_COUNT)),
    }
    write_index = 0
    for step in range(step_count + 1):
        time_s = min(step * timestep, trajectory.duration)
        q_d, dq_d, _ = trajectory.evaluate([time_s])
        mujoco.mj_forward(model, data)
        position_error = q_d[0] - data.qpos[:JOINT_COUNT]
        velocity_error = dq_d[0] - data.qvel[:JOINT_COUNT]
        friction_torque = friction[:, 0] * np.tanh(
            data.qvel[:JOINT_COUNT] / FRICTION_SMOOTHING_RAD_PER_SECOND
        ) + friction[:, 1] * data.qvel[:JOINT_COUNT]
        torque = (
            CONTROLLER_K * position_error
            + CONTROLLER_D * velocity_error
            + data.qfrc_bias[:JOINT_COUNT]
            + friction_torque
        )
        data.qfrc_applied[:JOINT_COUNT] = -friction_torque
        data.ctrl[:JOINT_COUNT] = torque
        if not np.isfinite(torque).all():
            raise RuntimeError(f"Non-finite torque at t={time_s:.6f} s")
        if step % save_stride == 0 or step == step_count:
            result["time"][write_index] = time_s
            result["q"][write_index] = data.qpos[:JOINT_COUNT]
            result["dq"][write_index] = data.qvel[:JOINT_COUNT]
            result["q_d"][write_index] = q_d[0]
            result["dq_d"][write_index] = dq_d[0]
            result["tau"][write_index] = torque
            write_index += 1
        if step < step_count:
            mujoco.mj_step(model, data)
            warning_ids = (
                mujoco.mjtWarning.mjWARN_BADQPOS,
                mujoco.mjtWarning.mjWARN_BADQVEL,
                mujoco.mjtWarning.mjWARN_BADQACC,
                mujoco.mjtWarning.mjWARN_BADCTRL,
            )
            if (
                any(data.warning[int(code)].number for code in warning_ids)
                or not np.isfinite(data.qpos).all()
            ):
                raise RuntimeError(f"MuJoCo became unstable at t={time_s:.6f} s")
    return {key: value[:write_index] for key, value in result.items()}


def rms(values: np.ndarray) -> np.ndarray | float:
    return np.sqrt(np.mean(np.square(values), axis=0))


def tracking_metrics(simulation: dict[str, np.ndarray]) -> dict:
    error = simulation["q"] - simulation["q_d"]
    per_joint = np.sqrt(np.mean(np.square(error), axis=0))
    return {
        "rmse_per_joint_rad": per_joint.tolist(),
        "overall_rmse_rad": float(np.sqrt(np.mean(np.square(error)))),
    }


def measured_metrics(
    simulation: dict[str, np.ndarray], experiment: dict[str, np.ndarray]
) -> dict:
    mask = (simulation["time"] >= experiment["time"][0]) & (
        simulation["time"] <= experiment["time"][-1]
    )
    time = simulation["time"][mask]
    output = {"overlap_sample_count": int(mask.sum())}
    for signal in ("q", "dq", "tau"):
        actual = np.column_stack(
            [
                np.interp(time, experiment["time"], experiment[signal][:, joint])
                for joint in range(JOINT_COUNT)
            ]
        )
        error = simulation[signal][mask] - actual
        output[f"{signal}_rmse_per_joint"] = np.sqrt(np.mean(np.square(error), axis=0)).tolist()
        output[f"{signal}_overall_rmse"] = float(np.sqrt(np.mean(np.square(error))))
    return output


def validate_exported_model(
    model_path: Path,
    rigid_parameters: np.ndarray,
    experiment: dict[str, np.ndarray],
) -> float:
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    expected = np.zeros(STANDARD_PARAMETER_COUNT, dtype=np.float64)
    expected[:70] = (
        np.asarray(rigid_parameters, dtype=np.float64)
        .reshape(JOINT_COUNT, 10)[:, public_id.PINOCCHIO_TO_ROBOARM]
        .reshape(70)
    )
    for joint in range(JOINT_COUNT):
        expected[70 + 3 * joint] = FIXED_ARMATURE[joint]
    pin_model = pin.buildModelFromMJCF(str(Path("browser-check/public/fr3-browser.xml").resolve()))
    pin_data = pin_model.createData()
    maximum = 0.0
    checked = 0
    indices = np.arange(0, len(experiment["time"]), 50)
    for index in indices:
        q = experiment["q"][index]
        qd = experiment["dq"][index]
        qdd = np.zeros(JOINT_COUNT)
        data.qpos[:] = q
        data.qvel[:] = qd
        mujoco.mj_forward(model, data)
        data.qacc[:] = qdd
        mujoco.mj_inverse(model, data)
        expected_torque = public_id.compute_standard_regressor(
            pin_model, pin_data, q, qd, qdd
        ) @ expected
        inverse_torque = data.qfrc_inverse[:JOINT_COUNT].copy()
        maximum = max(maximum, float(np.max(np.abs(expected_torque - inverse_torque))))
        checked += 1
    if checked == 0:
        raise RuntimeError("No model validation states were checked")
    if maximum > 1e-8:
        raise RuntimeError(f"Exported model validation failed with residual {maximum} N m")
    return maximum


def projection_fidelity_on_measured_states(
    experiment: dict[str, np.ndarray],
    experiment_qdd: np.ndarray,
    selected: np.ndarray,
    beta: np.ndarray,
    physical_parameters84: np.ndarray,
    pin_model: pin.Model,
) -> dict:
    pin_data = pin_model.createData()
    expected = np.zeros(STANDARD_PARAMETER_COUNT, dtype=np.float64)
    expected[:70] = (
        physical_parameters84[:70]
        .reshape(JOINT_COUNT, 10)[:, public_id.PINOCCHIO_TO_ROBOARM]
        .reshape(70)
    )
    for joint in range(JOINT_COUNT):
        expected[70 + 3 * joint] = FIXED_ARMATURE[joint]
        expected[71 + 3 * joint] = physical_parameters84[70 + 2 * joint + 1]
        expected[72 + 3 * joint] = physical_parameters84[70 + 2 * joint]
    base_predictions = []
    physical_predictions = []
    measured = []
    for index in range(0, len(experiment["time"]), 10):
        standard = public_id.compute_standard_regressor(
            pin_model,
            pin_data,
            experiment["q"][index],
            experiment["dq"][index],
            experiment_qdd[index],
        )
        base_predictions.append(standard[:, selected] @ beta)
        physical_predictions.append(standard @ expected)
        measured.append(experiment["tau"][index])
    base_predictions = np.asarray(base_predictions)
    physical_predictions = np.asarray(physical_predictions)
    measured = np.asarray(measured)
    base_error = base_predictions - measured
    physical_error = physical_predictions - measured
    export_error = physical_predictions - base_predictions
    return {
        "sample_count": len(measured),
        "base_model_vs_measured_rmse_per_joint_nm": np.sqrt(
            np.mean(np.square(base_error), axis=0)
        ).tolist(),
        "projected_model_vs_measured_rmse_per_joint_nm": np.sqrt(
            np.mean(np.square(physical_error), axis=0)
        ).tolist(),
        "projected_model_vs_base_model_rmse_per_joint_nm": np.sqrt(
            np.mean(np.square(export_error), axis=0)
        ).tolist(),
        "base_model_vs_measured_overall_rmse_nm": float(
            np.sqrt(np.mean(np.square(base_error)))
        ),
        "projected_model_vs_measured_overall_rmse_nm": float(
            np.sqrt(np.mean(np.square(physical_error)))
        ),
        "projected_model_vs_base_model_overall_rmse_nm": float(
            np.sqrt(np.mean(np.square(export_error)))
        ),
    }


def main() -> None:
    args = parse_arguments()
    sys.path.insert(0, str(args.upstream_root.resolve()))
    from franka_7link_dynamics_id.estimation import load_config
    from franka_7link_dynamics_id.inertial import cad_prior_vector
    from franka_7link_dynamics_id.simulation import write_mjcf
    from franka_7link_dynamics_id.trajectory import FFSTrajectory

    args.output_dir.mkdir(parents=True, exist_ok=True)
    model_dir = args.output_dir / "models"
    model_dir.mkdir(parents=True, exist_ok=True)
    (args.output_dir / "trajectory_reference.json").write_text(
        args.trajectory_json.read_text(encoding="utf-8"), encoding="utf-8"
    )
    experiment = load_experiment_csv(args.test_csv)
    np.savez_compressed(args.output_dir / "fr3_closed_loop_measured.npz", **experiment)

    config = load_config(args.upstream_root / "config/fr3_model.yaml")
    base_map, selected, _ = public_id.load_base_map(Path("experiments/fr3-base-parameter-map.json"))
    del base_map
    beta = load_base_fit(args.base_parameters)
    test_preprocessed = public_id.preprocess_trajectory(args.test_csv, 21, 3)
    pin_model = pin.buildModelFromMJCF(str(Path("browser-check/public/fr3-browser.xml").resolve()))
    prior84 = cad_prior_vector(config)

    train_files = sorted(args.train_dir.glob("trajectory_*.csv"))
    if not train_files:
        raise FileNotFoundError(f"No trajectory_*.csv files in {args.train_dir}")
    our_parameters84, projection_diagnostics = project_to_physical(
        train_files,
        args.stride,
        selected,
        beta,
        pin_model,
        prior84,
    )
    projection_fidelity = projection_fidelity_on_measured_states(
        experiment,
        test_preprocessed["qdd"],
        selected,
        beta,
        our_parameters84,
        pin_model,
    )

    our_xml = write_mjcf(
        model_dir / "fr3_ours_identified.xml",
        our_parameters84[:70],
        config,
        "fr3_ours_identified",
    )

    with np.load(
        args.upstream_root / "results/identification/identified_params.npz",
        allow_pickle=False,
    ) as upstream_parameters:
        author_parameters84 = np.asarray(
            upstream_parameters["phi_identified"], dtype=np.float64
        )
    author_xml = write_mjcf(
        model_dir / "fr3_author_identified.xml",
        author_parameters84[:70],
        config,
        "fr3_author_identified",
    )

    validation_ours = validate_exported_model(our_xml, our_parameters84[:70], experiment)
    validation_author = validate_exported_model(author_xml, author_parameters84[:70], experiment)

    ours_friction = our_parameters84[70:84].reshape(7, 2)
    author_friction = author_parameters84[70:84].reshape(7, 2)
    trajectory = FFSTrajectory(args.trajectory_json)
    ours_simulation = simulate_closed_loop(our_xml, trajectory, ours_friction, args.timestep)
    author_simulation = simulate_closed_loop(author_xml, trajectory, author_friction, args.timestep)
    shared_friction = np.tile(
        np.array([0.2, 0.003], dtype=np.float64), (JOINT_COUNT, 1)
    )
    ours_shared_simulation = simulate_closed_loop(
        our_xml, trajectory, shared_friction, args.timestep
    )
    author_shared_simulation = simulate_closed_loop(
        author_xml, trajectory, shared_friction, args.timestep
    )

    np.savez_compressed(args.output_dir / "fr3_closed_loop_ours.npz", **ours_simulation)
    np.savez_compressed(args.output_dir / "fr3_closed_loop_author.npz", **author_simulation)
    np.savez_compressed(
        args.output_dir / "fr3_projected_physical_parameters.npz",
        phi_prior=prior84,
        phi_identified=our_parameters84,
        armature_fixed=FIXED_ARMATURE,
        solver=np.asarray(projection_diagnostics["solver_status"][-1]),
        parameter_layout=np.asarray("rigid70_friction14"),
        inertia_reference=np.asarray("link_origin"),
    )

    ours_tracking = tracking_metrics(ours_simulation)
    author_tracking = tracking_metrics(author_simulation)
    ours_measured = measured_metrics(ours_simulation, experiment)
    author_measured = measured_metrics(author_simulation, experiment)
    ours_shared_measured = measured_metrics(ours_shared_simulation, experiment)
    author_shared_measured = measured_metrics(author_shared_simulation, experiment)

    def command_metrics(simulation: dict[str, np.ndarray]) -> dict:
        absolute = np.abs(simulation["tau"])
        return {
            "peak_abs_per_joint_nm": absolute.max(axis=0).tolist(),
            "samples_over_fr3_limit": (absolute > TORQUE_LIMITS_NM).sum(axis=0).tolist(),
            "total_samples_over_fr3_limit": int((absolute > TORQUE_LIMITS_NM).sum()),
        }

    metrics = {
        "trajectory": {
            "json": str(args.trajectory_json.resolve()),
            "duration_s": float(ours_simulation["time"][-1]),
            "timestep_s": args.timestep,
            "saved_samples": len(ours_simulation["time"]),
        },
        "common_simulation_scaffold": {
            "controller_K": CONTROLLER_K.tolist(),
            "controller_D": CONTROLLER_D.tolist(),
            "friction_tanh_width_rad_s": FRICTION_SMOOTHING_RAD_PER_SECOND,
            "fixed_joint_armature_kg_m2": FIXED_ARMATURE.tolist(),
            "plant_friction": (
                "each model applies its own identified smooth friction as opposing plant "
                "torque and adds the same model's friction compensation to the controller"
            ),
            "bias_compensation": "each model's own MuJoCo qfrc_bias",
            "plugin": "bias_model(q,dq) + friction_model(dq) + K*(q_d-q) + D*(dq_d-dq)",
        },
        "physical_projection": projection_diagnostics,
        "projection_fidelity": projection_fidelity,
        "export_validation": {
            "our_model_max_abs_inverse_dynamics_residual_nm": validation_ours,
            "author_model_max_abs_inverse_dynamics_residual_nm": validation_author,
        },
        "models": {
            "ours": {
                "xml": str(our_xml.resolve()),
                "friction_coulomb_nm": ours_friction[:, 0].tolist(),
                "friction_viscous_nm_per_rad_s": ours_friction[:, 1].tolist(),
            },
            "author": {
                "xml": str(author_xml.resolve()),
                "friction_coulomb_nm": author_friction[:, 0].tolist(),
                "friction_viscous_nm_per_rad_s": author_friction[:, 1].tolist(),
            },
        },
        "tracking": {
            "ours": ours_tracking,
            "author": author_tracking,
        },
        "comparison_with_measured": {
            "ours": ours_measured,
            "author": author_measured,
        },
        "shared_friction_comparison": {
            "purpose": "hold both models at the same nominal friction to isolate rigid-body identification effects",
            "shared_friction_coulomb_nm": shared_friction[:, 0].tolist(),
            "shared_friction_viscous_nm_per_rad_s": shared_friction[:, 1].tolist(),
            "ours": ours_shared_measured,
            "author": author_shared_measured,
        },
        "torque_command": {
            "ours": command_metrics(ours_simulation),
            "author": command_metrics(author_simulation),
        },
    }
    (args.output_dir / "fr3_closed_loop_summary.json").write_text(
        json.dumps(metrics, ensure_ascii=False, indent=2), encoding="utf-8"
    )

    csv_path = args.output_dir / "fr3_closed_loop_metrics.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "joint",
                "ours_tracking_rmse_rad",
                "author_tracking_rmse_rad",
                "ours_q_rmse_rad",
                "author_q_rmse_rad",
                "ours_tau_rmse_Nm",
                "author_tau_rmse_Nm",
                "ours_tau_rmse_shared_friction_Nm",
                "author_tau_rmse_shared_friction_Nm",
            ]
        )
        for joint in range(JOINT_COUNT):
            writer.writerow(
                [
                    f"J{joint + 1}",
                    f"{ours_tracking['rmse_per_joint_rad'][joint]:.12g}",
                    f"{author_tracking['rmse_per_joint_rad'][joint]:.12g}",
                    f"{ours_measured['q_rmse_per_joint'][joint]:.12g}",
                    f"{author_measured['q_rmse_per_joint'][joint]:.12g}",
                    f"{ours_measured['tau_rmse_per_joint'][joint]:.12g}",
                    f"{author_measured['tau_rmse_per_joint'][joint]:.12g}",
                    f"{ours_shared_measured['tau_rmse_per_joint'][joint]:.12g}",
                    f"{author_shared_measured['tau_rmse_per_joint'][joint]:.12g}",
                ]
            )
        writer.writerow(
            [
                "all_joints",
                f"{ours_tracking['overall_rmse_rad']:.12g}",
                f"{author_tracking['overall_rmse_rad']:.12g}",
                f"{ours_measured['q_overall_rmse']:.12g}",
                f"{author_measured['q_overall_rmse']:.12g}",
                f"{ours_measured['tau_overall_rmse']:.12g}",
                f"{author_measured['tau_overall_rmse']:.12g}",
                f"{ours_shared_measured['tau_overall_rmse']:.12g}",
                f"{author_shared_measured['tau_overall_rmse']:.12g}",
            ]
        )
    print(
        json.dumps(
            {
                "overall_tracking_rmse_rad": {
                    "ours": ours_tracking["overall_rmse_rad"],
                    "author": author_tracking["overall_rmse_rad"],
                },
                "overall_measured_tau_rmse_nm": {
                    "ours": ours_measured["tau_overall_rmse"],
                    "author": author_measured["tau_overall_rmse"],
                },
                "overall_measured_q_rmse_rad": {
                    "ours": ours_measured["q_overall_rmse"],
                    "author": author_measured["q_overall_rmse"],
                },
                "projection_solver": projection_diagnostics["solver_status"],
                "output_dir": str(args.output_dir),
            },
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
