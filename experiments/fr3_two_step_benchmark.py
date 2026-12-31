#!/usr/bin/env python3
"""Identify FR3 Stribeck friction, freeze it, then fit the inertial correction."""

from __future__ import annotations

import argparse
from os.path import relpath
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pinocchio as pin
from scipy.linalg import block_diag
from scipy.optimize import minimize_scalar, nnls

from fr3_closed_loop_comparison import inertial_origin_to_com, pseudo_inertia
from fr3_fixed_friction_inertia import design
from fr3_fourier_friction_identification import TRAJECTORIES, collect, load_fourier_coefficients, plt, write_csv
from fr3_fourier_friction_rollout import plot_torque_comparison, scores
from fr3_frankatwin_bare import DYNAMIC, JOINTS, MODEL_PATH, ROOT, VISCOUS
from fr3_physical_real2sim import inertia_geometry, nominal_rigid, save_json
from fr3_stribeck_friction_benchmark import FrictionPlant, STRIBECK_INCREMENT_NM, stribeck_weight


def fit_stribeck(train):
    """Search transition speed and solve the three amplitudes by NNLS at each speed."""
    speeds, torques = [], []
    for joint in range(7):
        use = train["sliding"][:, joint]
        speed = train["dq_rad_s"][use, joint]
        residual = train["motor_nm"][use, joint] - train["fixed_nm"][use, joint]
        if not (np.min(speed) < 0 < np.max(speed)):
            raise ValueError(f"J{joint + 1} requires sliding data in both directions")
        speeds.append(np.abs(speed))
        torques.append(np.sign(speed) * residual)
    return fit_stribeck_samples(speeds, torques)


def fit_stribeck_samples(speeds, torques):
    params = []
    grid = np.geomspace(0.01, 1.0, 24)
    for joint, (speed, target) in enumerate(zip(speeds, torques, strict=True)):

        def solve(transition):
            matrix = np.column_stack((np.ones_like(speed), speed, stribeck_weight(speed, transition)))
            weights, error = nnls(matrix, target)
            return np.r_[weights, transition], error

        candidates = [solve(transition) for transition in grid]
        index = int(np.argmin([error for _, error in candidates]))
        lower, upper = grid[[max(0, index - 1), min(len(grid) - 1, index + 1)]]
        optimum = minimize_scalar(lambda value: solve(value)[1], bounds=(lower, upper), method="bounded",
                                  options={"xatol": 1e-12})
        if not optimum.success:
            raise RuntimeError(f"J{joint + 1} transition speed fit failed")
        params.append(min([candidates[index], solve(optimum.x)], key=lambda result: result[1])[0])
    return np.stack(params)


def sliding_friction(velocity, params):
    coulomb, damping, increment, transition = params.T
    bound = coulomb + increment * stribeck_weight(velocity, transition)
    return np.sign(velocity) * bound + damping * velocity


def fit_inertia(train, friction, armature_prior):
    """Fit observable inertial changes in coordinates scaled by the nominal inertias."""
    model = pin.buildModelFromMJCF(str(MODEL_PATH))
    matrix = design(model, train["q_rad"], train["dq_rad_s"], train["qdd_rad_s2"])
    rigid_prior, _ = nominal_rigid(MODEL_PATH)
    prior = np.r_[rigid_prior, armature_prior]
    np.testing.assert_allclose(matrix @ prior, train["fixed_nm"].ravel(), rtol=0, atol=1e-9)
    use = train["sliding"].ravel()
    target = (train["motor_nm"] - sliding_friction(train["dq_rad_s"], friction)).ravel()[use]
    matrix = matrix[use]
    _, scale = inertia_geometry(rigid_prior)
    scaled = block_diag(scale[:70, :70], np.diag(armature_prior))
    residual = target - matrix @ prior
    cutoff = 1e-8
    delta, _, rank, _ = np.linalg.lstsq(matrix @ scaled, residual, rcond=cutoff)
    fitted = prior + scaled @ delta
    if not np.isfinite(fitted).all() or np.any(fitted[70:] <= 0):
        raise RuntimeError("Invalid fitted armature or link parameters")
    if min(np.linalg.eigvalsh(pseudo_inertia(link)).min() for link in fitted[:70].reshape(7, 10)) <= 0:
        raise RuntimeError("The fitted link pseudo-inertia must be positive definite")
    return fitted, {
        "sliding_samples": int(use.sum()), "rank": int(rank), "columns": len(prior), "relative_svd_cutoff": cutoff,
        "max_link_mass_change_kg": float(np.max(np.abs(fitted[:70:10] - prior[:70:10]))),
        "max_armature_change_kg_m2": float(np.max(np.abs(fitted[70:] - prior[70:]))),
        "step_1_training_rmse_nm": float(np.sqrt(np.mean(residual**2))),
        "step_2_training_rmse_nm": float(np.sqrt(np.mean((target - matrix @ fitted)**2))),
    }


def export_model(output, fitted, friction, *, template=MODEL_PATH):
    tree = ET.parse(template)
    root = tree.getroot()
    root.set("model", "fr3_two_step_identified")
    compiler = root.find("compiler")
    compiler.set("meshdir", relpath(template.parent / compiler.attrib["meshdir"], output.parent))
    root.insert(0, ET.Comment("Use FrictionPlant with friction_parameters.csv for fitted runtime friction."))
    for index, joint_name in enumerate(JOINTS):
        body = root.find(f".//body[@name='fr3_link{index + 1}']")
        joint = body.find(f"joint[@name='{joint_name}']")
        joint.set("armature", repr(float(fitted[70 + index])))
        joint.set("frictionloss", repr(float(friction[index, 0])))
        joint.set("damping", repr(float(friction[index, 1])))
        inertial = body.find("inertial")
        mass, com, inertia = inertial_origin_to_com(fitted[10 * index:10 * (index + 1)])
        inertial.attrib.clear()
        inertial.set("mass", repr(mass))
        inertial.set("pos", " ".join(map(str, com)))
        inertial.set("fullinertia", " ".join(map(str, inertia[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]])))
    ET.indent(tree, space="  ")
    tree.write(output, encoding="unicode")


def comparison(name, errors):
    linear, friction_only, two_step = (scores(name, errors[key]) for key in ("linear", "friction_only", "two_step"))
    rows = []
    for linear_row, friction_row, two_step_row in zip(linear, friction_only, two_step):
        before, after = linear_row["motor_torque_rmse_nm"], two_step_row["motor_torque_rmse_nm"]
        rows.append({
            "trajectory": name, "joint": linear_row["joint"], "samples": linear_row["samples"],
            "linear_rmse_nm": before, "stribeck_only_rmse_nm": friction_row["motor_torque_rmse_nm"],
            "two_step_rmse_nm": after, "reduction_nm": before - after,
            "reduction_percent": 100 * (1 - after / before) if before else None,
        })
    return rows


def plot_rmse(output, pooled):
    fig, ax = plt.subplots(figsize=(9, 4.8), layout="constrained")
    positions = np.arange(len(pooled))
    models = (
        ("linear_rmse_nm", "Coulomb–viscous", "#d36b20"),
        ("stribeck_only_rmse_nm", "Step 1: Stribeck only", "#377e7d"),
        ("two_step_rmse_nm", "Step 2: Stribeck + refitted inertia", "#244d9b"),
    )
    for offset, (key, label, color) in zip((-0.25, 0, 0.25), models):
        ax.bar(positions + offset, [row[key] for row in pooled], width=0.22, color=color, label=label)
    ax.set_yscale("log")
    ax.set_xticks(positions, [row["joint"] for row in pooled[:-1]] + ["Pooled"])
    ax.set_title("FR3 motor torque error on three held-out trajectories")
    ax.set_ylabel("RMSE (N·m, logarithmic scale)")
    ax.set_axisbelow(True)
    ax.grid(axis="y", alpha=0.2)
    ax.legend(frameon=False, loc="lower left", bbox_to_anchor=(0, 1.07), ncol=3)
    fig.savefig(output, dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline-dir", type=Path, default=ROOT / "research/results/fr3-stribeck-friction")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "research/results/fr3-two-step")
    args = parser.parse_args()
    output = args.output_dir
    output.mkdir(parents=True, exist_ok=True)

    fixed = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    fixed.dof_frictionloss[:] = 0
    fixed.dof_damping[:] = 0
    with np.load(args.baseline_dir / "train_original.npz") as train:
        friction = fit_stribeck(train)
        inertia, diagnostics = fit_inertia(train, friction, fixed.dof_armature)
    use_path = output / "fr3_two_step.xml"
    export_model(use_path, inertia, friction)
    write_csv(output / "friction_parameters.csv", [{
        "joint": f"J{index + 1}", "coulomb_nm": coulomb, "viscous_nm_s_per_rad": damping,
        "stribeck_increment_nm": increment, "zero_speed_bound_nm": coulomb + increment,
        "transition_speed_rad_s": transition, "stribeck_exponent": 2,
    } for index, (coulomb, damping, increment, transition) in enumerate(friction)])

    frozen = FrictionPlant(DYNAMIC, VISCOUS, STRIBECK_INCREMENT_NM)
    coulomb, damping, increment, transition = friction.T
    stribeck_only = FrictionPlant(coulomb, damping, increment, transition_speed=transition)
    fitted = FrictionPlant(coulomb, damping, increment, transition_speed=transition, path=use_path)
    np.testing.assert_array_equal(fitted.model.dof_armature, inertia[70:])
    fourier = load_fourier_coefficients()
    rows, errors_by_trial, metadata = [], [], []
    for spec in TRAJECTORIES[1:]:
        frozen_run, frozen_meta = collect(frozen, fixed, spec, fourier)
        friction_run, friction_meta = collect(stribeck_only, fixed, spec, fourier)
        fitted_run, fitted_meta = collect(fitted, fixed, spec, fourier)
        metadata.append({"frozen": frozen_meta, "stribeck_only": friction_meta, "two_step": fitted_meta})
        for details in (frozen_meta, friction_meta, fitted_meta):
            if details["contact_steps"] or details["other_constraint_steps"] or details["torque_clipped_steps"]:
                raise RuntimeError(f"Unexpected constraints or clipping in {spec.name}")
        for trial in (friction_run, fitted_run):
            for key in ("time_s", "target_rad"):
                np.testing.assert_array_equal(frozen_run[key], trial[key])
        with np.load(args.baseline_dir / f"{spec.name}.npz") as previous:
            for key in ("time_s", "target_rad"):
                np.testing.assert_array_equal(frozen_run[key], previous[key])
            frozen_torque = frozen_run["motor_nm"]
            np.testing.assert_allclose(frozen_torque, previous["reference_motor_nm"], rtol=0, atol=1e-9)
            linear_torque = previous["fitted_motor_nm"]
        errors = {
            "linear": linear_torque - frozen_torque,
            "friction_only": friction_run["motor_nm"] - frozen_torque,
            "two_step": fitted_run["motor_nm"] - frozen_torque,
        }
        run = {
            "time_s": frozen_run["time_s"], "target_rad": frozen_run["target_rad"],
            "reference_motor_nm": frozen_torque, "fitted_motor_nm": fitted_run["motor_nm"],
            "linear_motor_nm": linear_torque, "stribeck_only_motor_nm": friction_run["motor_nm"],
            "torque_error_nm": errors["two_step"],
        }
        rows.extend(comparison(spec.name, errors))
        errors_by_trial.append(errors)
        np.savez_compressed(output / f"{spec.name}.npz", **run)
        plot_torque_comparison(
            output / f"{spec.name}_torque.png", run, spec.name, scores(spec.name, errors["two_step"]),
            model_labels=(("Frozen Stribeck model", "Two-step identification"), ("冻结 Stribeck 模型", "两步辨识模型")),
        )

    pooled = {key: np.concatenate([errors[key] for errors in errors_by_trial]) for key in errors_by_trial[0]}
    pooled_rows = comparison("held_out_pooled", pooled)
    rows.extend(pooled_rows)
    write_csv(output / "rollout_rmse.csv", rows)
    plot_rmse(output / "pooled_rmse.png", pooled_rows)
    save_json(output / "summary.json", {
        "training_trajectory": "train_original", "mujoco_version": mujoco.__version__, "stribeck_exponent": 2,
        "friction_fit": "Per-axis transition-speed search and three nonnegative coefficients on sliding samples",
        "inertial_fit": "Friction frozen, scaled least squares with SVD cutoff and positive pseudo-inertia checks",
        "inertial_fit_diagnostics": diagnostics, "held_out_trajectories": metadata,
        "seven_joint_rmse": [row for row in rows if row["joint"] == "all"],
    })


if __name__ == "__main__":
    main()
