#!/usr/bin/env python3
"""Identify a frozen FR3 from paired sweeps and Fourier telemetry only."""

from __future__ import annotations

import argparse
import json
from os.path import relpath
from pathlib import Path
import xml.etree.ElementTree as ET

import cvxpy as cp
import mujoco
import numpy as np
import pinocchio as pin

from fr3_closed_loop_comparison import pseudo_inertia, pseudo_inertia_basis
from fr3_fixed_friction_inertia import design
from fr3_fourier_friction_identification import TRAJECTORIES, collect, load_fourier_coefficients, write_csv
from fr3_fourier_friction_rollout import plot_torque_comparison, scores
from fr3_frankatwin_bare import JOINTS, ROOT, SOURCE, TIMESTEP
from fr3_physical_real2sim import save_json
from fr3_stribeck_friction_benchmark import FrictionPlant, stribeck_weight
from fr3_two_step_benchmark import export_model, fit_stribeck_samples, sliding_friction


STATE_COLUMNS = ("q_rad", "dq_rad_s", "qdd_rad_s2")
TELEMETRY_COLUMNS = (*STATE_COLUMNS, "motor_nm", "sliding")
# Fixed unit scales balance kg, kg·m, and kg·m². They encode no link priors.
INERTIA_UNITS = np.r_[np.tile([1, *([0.1] * 3), *([0.02] * 6)], 7), np.full(7, 0.2)]
SVD_CUTOFF = 1e-8
SWEEP_SPEEDS = np.array([0.02, 0.035, 0.05, 0.07, 0.095, 0.12, 0.16, 0.21, 0.27, 0.35, 0.45, 0.55, 0.65])
SWEEP_OFFSETS = np.linspace(-0.2, 0.2, 21)


def frozen_robot():
    # Only the simulator and evaluator access the frozen parameter values.
    from fr3_frankatwin_bare import DYNAMIC, VISCOUS
    from fr3_stribeck_friction_benchmark import STRIBECK_INCREMENT_NM

    return FrictionPlant(DYNAMIC, VISCOUS, STRIBECK_INCREMENT_NM)


def collect_training(output, original_log):
    """Sample virtual prescribed motion; publish state and torque telemetry."""
    plant = frozen_robot()
    model, data = plant.model, plant.data
    home = data.qpos.copy()
    torque = np.empty((7, len(SWEEP_SPEEDS), len(SWEEP_OFFSETS), 2))
    for joint in range(7):
        for speed_index, speed in enumerate(SWEEP_SPEEDS):
            for pose_index, offset in enumerate(SWEEP_OFFSETS):
                for direction, sign in enumerate((1, -1)):
                    data.qpos[:] = home
                    data.qpos[joint] += offset
                    data.qvel[:] = 0
                    data.qvel[joint] = sign * speed
                    data.qacc[:] = 0
                    weight = stribeck_weight(data.qvel, plant.transition_speed)
                    model.dof_frictionloss[:] = plant.coulomb + plant.low_speed_increment * weight
                    mujoco.mj_inverse(model, data)
                    value = data.qfrc_inverse[joint]
                    lower, upper = model.actuator_ctrlrange[joint]
                    if data.ncon or not lower < value < upper:
                        raise RuntimeError(f"Invalid sweep sample for J{joint + 1}")
                    torque[joint, speed_index, pose_index, direction] = value
    np.savez_compressed(output / "paired_sweeps.npz", speed_rad_s=SWEEP_SPEEDS,
                        position_rad=home[:, None] + SWEEP_OFFSETS, motor_nm=torque)
    with np.load(original_log) as trace:
        np.savez_compressed(output / "fourier_telemetry.npz", **{key: trace[key] for key in TELEMETRY_COLUMNS})


def write_geometry_template(output):
    """Keep joint kinematics and limits and replace the template dynamics."""
    tree = ET.parse(SOURCE)
    root = tree.getroot()
    compiler = root.find("compiler")
    compiler.set("meshdir", relpath(SOURCE.parent / compiler.attrib["meshdir"], output.parent))
    root.find("option").set("timestep", str(TIMESTEP))
    defaults = root.find("default/default")
    defaults.remove(defaults.find("position"))
    defaults.find("joint").attrib.update(damping="0", frictionloss="0", armature="0")
    for name in JOINTS:
        joint = root.find(f".//joint[@name='{name}']")
        joint.attrib.update(armature="0", damping="0", frictionloss="0",
                            solreffriction="0 -1000", solimpfriction="0.9999 0.9999 0.001")
        servo = root.find(f"actuator/position[@name='{name}']")
        limit = servo.get("forcerange")
        servo.tag = "motor"
        servo.attrib.clear()
        servo.attrib.update(name=name, joint=name, gear="1", ctrllimited="true", ctrlrange=limit)
    for inertial in root.findall(".//inertial"):
        inertial.attrib.clear()
        inertial.attrib.update(pos="0 0 0", mass="1", diaginertia="0.02 0.02 0.02")
    root.find("keyframe/key[@name='home']").set("ctrl", "0 0 0 0 0 0 0")
    tree.write(output, encoding="unicode")


def physical_inertia_constraints(parameters):
    moment_scale = np.diag([5.0, 5.0, 5.0, 1.0])
    basis = [moment_scale @ direction @ moment_scale for direction in pseudo_inertia_basis()]
    constraints = [parameters[70:77] >= 0]
    for start in range(0, 70, 10):
        moment = sum(basis[index] * parameters[start + index] for index in range(10))
        constraints.append(moment >> 1e-6 * np.eye(4))
    return constraints


def inertia_subspace(matrix):
    left, singular, right = np.linalg.svd(matrix * INERTIA_UNITS, full_matrices=False)
    keep = singular > SVD_CUTOFF * singular[0]
    return left[:, keep], singular[keep], right[keep]


def realize_inertia(observable, estimate):
    units = INERTIA_UNITS
    # Data determine only the observable combinations. Choose a physical lift
    # with minimum scaled norm among parameter vectors with those combinations.
    scaled = cp.Variable(len(units))
    parameters = cp.multiply(units, scaled)
    constraints = [*physical_inertia_constraints(parameters), observable @ scaled == estimate]
    problem = cp.Problem(cp.Minimize(cp.sum_squares(scaled)), constraints)
    problem.solve(solver=cp.CLARABEL, tol_gap_abs=1e-9, tol_gap_rel=1e-9, tol_feas=1e-9)
    if problem.status not in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE) or parameters.value is None:
        raise RuntimeError(f"Physical inertia fit failed: {problem.status}")
    fitted = parameters.value
    if (not np.isfinite(fitted).all() or np.any(fitted[70:] < 0)
            or min(np.linalg.eigvalsh(pseudo_inertia(link)).min() for link in fitted[:70].reshape(7, 10)) <= 0):
        raise RuntimeError("Unphysical inertia solution")
    combination_error = float(np.max(np.abs(observable @ scaled.value - estimate)))
    if combination_error > 1e-7:
        raise RuntimeError("Physical realization changed the fitted combinations")
    return fitted, {
        "solver_status": problem.status, "observable_combination_max_difference": combination_error,
    }


def fit_inertias(trace, friction, template):
    robot = pin.buildModelFromMJCF(str(template))
    use = trace["sliding"].ravel()
    matrix = design(robot, *(trace[key] for key in STATE_COLUMNS))[use]
    target = (trace["motor_nm"] - sliding_friction(trace["dq_rad_s"], friction)).ravel()[use]
    left, singular, observable = inertia_subspace(matrix)
    fitted, diagnostics = realize_inertia(observable, (left.T @ target) / singular)
    diagnostics.update(rank=len(singular), columns=len(INERTIA_UNITS), relative_svd_cutoff=SVD_CUTOFF,
                       sample_count=int(use.sum()), training_rmse_nm=float(np.sqrt(np.mean((matrix @ fitted - target)**2))))
    return fitted, diagnostics


def fit_models(output):
    with np.load(output / "paired_sweeps.npz") as sweeps:
        motor = sweeps["motor_nm"]
        speed = np.repeat(sweeps["speed_rad_s"], motor.shape[2])
        torque = ((motor[..., 0] - motor[..., 1]) / 2).reshape(7, -1)
    friction = fit_stribeck_samples([speed] * 7, torque)
    residual = sliding_friction(speed[:, None], friction).T - torque
    write_csv(output / "friction_parameters.csv", [{
        "joint": f"J{i + 1}", "coulomb_nm": coulomb, "viscous_nm_s_per_rad": viscous,
        "stribeck_increment_nm": increment, "transition_speed_rad_s": transition, "exponent": 2,
        "sweep_rmse_nm": float(np.sqrt(np.mean(residual[i]**2))),
    } for i, (coulomb, viscous, increment, transition) in enumerate(friction)])
    template = output / "geometry_template.xml"
    write_geometry_template(template)
    with np.load(output / "fourier_telemetry.npz") as trace:
        fitted, details = fit_inertias(trace, friction, template)
    export_model(output / "fr3_identified.xml", fitted, friction, template=template)
    np.savez_compressed(output / "identified_parameters.npz", friction=friction, inertia=fitted)
    save_json(output / "fit_summary.json", {
        "sweep": "MuJoCo prescribed single-axis constant-velocity samples; half the paired motor torque difference",
        "sweep_pair_count_per_axis": len(speed), "sweep_rmse_nm": float(np.sqrt(np.mean(residual**2))),
        "fourier_inputs": TELEMETRY_COLUMNS, "inertial_fit": details,
    })


def evaluate(output):
    with np.load(output / "identified_parameters.npz") as parameters:
        inertia, friction = parameters["inertia"], parameters["friction"]
    path = output / "fr3_identified.xml"
    coulomb, viscous, increment, transition = friction.T
    candidate = FrictionPlant(coulomb, viscous, increment, transition_speed=transition, path=path)
    frozen = frozen_robot()
    controller_model = mujoco.MjModel.from_xml_path(str(path))
    controller_model.dof_damping[:] = 0
    controller_model.dof_frictionloss[:] = 0
    np.testing.assert_array_equal(controller_model.dof_armature, inertia[70:])
    fourier = load_fourier_coefficients()
    rows, errors, metadata = [], [], []
    for spec in TRAJECTORIES[1:]:
        ref, ref_meta = collect(frozen, controller_model, spec, fourier)
        fitted, fit_meta = collect(candidate, controller_model, spec, fourier)
        for key in ("time_s", "target_rad"):
            np.testing.assert_array_equal(ref[key], fitted[key])
        for details in (ref_meta, fit_meta):
            if any(details[key] for key in ("contact_steps", "other_constraint_steps", "torque_clipped_steps")):
                raise RuntimeError(f"Unexpected contact, constraint, or clipping on {spec.name}")
        error = fitted["motor_nm"] - ref["motor_nm"]
        stats = scores(spec.name, error)
        run = {
            "time_s": ref["time_s"], "target_rad": ref["target_rad"], "reference_motor_nm": ref["motor_nm"],
            "fitted_motor_nm": fitted["motor_nm"], "torque_error_nm": error,
        }
        np.savez_compressed(output / f"{spec.name}.npz", **run)
        plot_torque_comparison(output / f"{spec.name}_torque.png", run, spec.name, stats,
                               model_labels=(("Frozen model", "Two-step identified model"),
                                             ("冻结模型", "两步辨识模型")))
        rows.extend(stats)
        errors.append(error)
        metadata.append({"frozen": ref_meta, "identified": fit_meta})
    rows.extend(scores("held_out_pooled", np.concatenate(errors)))
    write_csv(output / "rmse.csv", rows)
    summary = json.loads((output / "fit_summary.json").read_text())
    summary.update(controller="Same PD and identified-model gravity feedforward on both robots",
                   held_out_trajectories=metadata, seven_joint_rmse=[row for row in rows if row["joint"] == "all"])
    save_json(output / "summary.json", summary)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=("collect", "fit", "evaluate"))
    parser.add_argument("--output-dir", type=Path, default=ROOT / "research/results/fr3-blind-two-step")
    parser.add_argument("--fourier-log", type=Path, default=ROOT / "research/results/fr3-stribeck-friction/train_original.npz")
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    if args.phase == "collect":
        collect_training(args.output_dir, args.fourier_log)
    elif args.phase == "fit":
        fit_models(args.output_dir)
    else:
        evaluate(args.output_dir)


if __name__ == "__main__":
    main()
