#!/usr/bin/env python3
"""Fit a Coulomb–viscous model to a frozen Stribeck FR3 in MuJoCo."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from fr3_fourier_friction_identification import (
    KD, KP, MIN_SPEED, TRAJECTORIES, collect, fit, load_fourier_coefficients, plt, write_csv,
)
from fr3_fourier_friction_rollout import plot_torque_comparison, scores
from fr3_frankatwin_bare import DELAY_STEPS, DYNAMIC, MODEL_PATH, ROOT, STATIC, VISCOUS, FrankaTwinBare


# The two dry-friction limits are taken from Twin. This transition speed is a
# benchmark setting shared by all axes, not a value identified on a physical FR3.
TRANSITION_SPEED_RAD_S = __import__("json").loads((ROOT / "simulator/friction-config.json").read_text())["vs"]
HIGH_SPEED_RAD_S = 2 * TRANSITION_SPEED_RAD_S
STRIBECK_INCREMENT_NM = STATIC - DYNAMIC


def stribeck_weight(velocity, transition_speed=TRANSITION_SPEED_RAD_S):
    return np.exp(-np.square(velocity / transition_speed))


class FrictionPlant(FrankaTwinBare):
    """Set the dry-friction bound each step and let MuJoCo solve for the torque."""

    def __init__(self, coulomb, viscous, low_speed_increment=0.0, *,
                 transition_speed=TRANSITION_SPEED_RAD_S, path=MODEL_PATH):
        self.coulomb = coulomb
        self.viscous = viscous
        self.low_speed_increment = low_speed_increment
        self.transition_speed = transition_speed
        super().__init__(path)

    def reset(self):
        super().reset()
        self.model.dof_damping[:] = self.viscous
        self.forward()

    def forward(self):
        weight = stribeck_weight(self.data.qvel, self.transition_speed)
        self.model.dof_frictionloss[:] = self.coulomb + self.low_speed_increment * weight
        mujoco.mj_forward(self.model, self.data)


def velocity_scores(name, runs):
    speed = np.abs(np.concatenate([run["dq_rad_s"] for run in runs]))
    sliding = np.concatenate([run["sliding"] for run in runs])
    reference = np.concatenate([run["reference_motor_nm"] for run in runs])
    fixed = np.concatenate([run["fixed_nm"] for run in runs])
    linear = np.concatenate([run["linear_same_state_motor_nm"] for run in runs])
    groups = {
        "all_sliding": sliding,
        "low_sliding": sliding & (speed < TRANSITION_SPEED_RAD_S),
        "high_sliding": sliding & (speed >= HIGH_SPEED_RAD_S),
    }
    rows = []
    for group, mask in groups.items():
        for joint, col in [(f"J{i + 1}", i) for i in range(7)] + [("all", slice(None))]:
            use = mask[:, col]
            count = int(use.sum())
            rows.append({
                "trajectory": name, "speed_group": group, "joint": joint, "samples": count,
                "no_friction_rmse_nm": float(np.sqrt(np.mean((fixed[:, col][use] - reference[:, col][use]) ** 2))) if count else None,
                "linear_rmse_nm": float(np.sqrt(np.mean((linear[:, col][use] - reference[:, col][use]) ** 2))) if count else None,
            })
    return rows


def plot_friction_curves(output, runs, fitted):
    speed = np.abs(np.concatenate([run["dq_rad_s"] for run in runs]))
    sliding = np.concatenate([run["sliding"] for run in runs])
    residual = np.concatenate([
        np.sign(run["dq_rad_s"]) * (run["reference_motor_nm"] - run["fixed_nm"]) for run in runs
    ])
    fig, grid = plt.subplots(4, 2, figsize=(11, 8), sharex=True, layout="constrained")
    fig.suptitle("FR3 sliding friction | Frozen Stribeck vs. identified Coulomb–viscous", fontsize=15)
    velocity = np.linspace(0, 0.6, 400)
    for joint, ax in enumerate(grid.flat[:7]):
        samples = sliding[:, joint] & (speed[:, joint] <= velocity[-1])
        ax.scatter(speed[samples, joint], residual[samples, joint], s=4, color="#244d9b", alpha=0.25,
                   label="Held-out MuJoCo samples")
        ax.plot(velocity, DYNAMIC[joint] + VISCOUS[joint] * velocity
                + STRIBECK_INCREMENT_NM[joint] * stribeck_weight(velocity), color="#244d9b", lw=1.6,
                label="Frozen Stribeck curve")
        ax.plot(velocity, fitted[joint, 0] + fitted[joint, 1] * velocity, color="#d36b20", lw=1.7, ls="--",
                label="Identified linear curve")
        ax.axvspan(MIN_SPEED, TRANSITION_SPEED_RAD_S, color="#e9bf77", alpha=0.25, label="Low-speed sliding")
        ax.set_title(f"J{joint + 1}", loc="left")
        ax.set_ylabel("Friction (N·m)")
        ax.set_xlim(0, velocity[-1])
        ax.grid(alpha=0.2)
        if joint >= 5:
            ax.tick_params(labelbottom=True)
            ax.set_xlabel("Absolute joint velocity (rad/s)")
    guide = grid.flat[7]
    guide.axis("off")
    guide.legend(*grid.flat[0].get_legend_handles_labels(), loc="center", frameon=False)
    fig.savefig(output, dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=ROOT / "research/results/fr3-stribeck-friction")
    output = parser.parse_args().output_dir
    output.mkdir(parents=True, exist_ok=True)

    reference = FrictionPlant(DYNAMIC, VISCOUS, STRIBECK_INCREMENT_NM)
    np.testing.assert_allclose(reference.model.dof_frictionloss, STATIC, atol=1e-12, rtol=0)
    fixed = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    fixed.dof_frictionloss[:] = 0
    fixed.dof_damping[:] = 0
    fourier = load_fourier_coefficients()
    train, train_meta = collect(reference, fixed, TRAJECTORIES[0], fourier)
    fitted, conditions = fit(train, nonnegative=True)
    if not np.isfinite(fitted).all() or np.any(fitted < 0):
        raise RuntimeError("The linear fit produced invalid friction coefficients")
    candidate = FrictionPlant(fitted[:, 0], fitted[:, 1])
    np.testing.assert_array_equal(candidate.model.dof_frictionloss, fitted[:, 0])
    np.testing.assert_array_equal(candidate.model.dof_damping, fitted[:, 1])
    write_csv(output / "parameters.csv", [{
        "joint": f"J{i + 1}", "reference_coulomb_nm": DYNAMIC[i],
        "reference_zero_speed_bound_nm": STATIC[i], "reference_stribeck_increment_nm": STRIBECK_INCREMENT_NM[i],
        "reference_transition_speed_rad_s": TRANSITION_SPEED_RAD_S, "reference_stribeck_exponent": 2,
        "reference_viscous_nm_s_per_rad": VISCOUS[i], "fitted_coulomb_nm": fitted[i, 0],
        "fitted_viscous_nm_s_per_rad": fitted[i, 1], "fit_samples": int(train["sliding"][:, i].sum()),
        "scaled_condition_number": conditions[i],
    } for i in range(7)])
    np.savez_compressed(output / "train_original.npz", **train)

    recordings, rollout_rows, velocity_rows, trajectories = [], [], [], []
    for spec in TRAJECTORIES[1:]:
        frozen_run, frozen_meta = collect(reference, fixed, spec, fourier)
        linear_run, linear_meta = collect(candidate, fixed, spec, fourier)
        for key in ("time_s", "target_rad"):
            np.testing.assert_array_equal(frozen_run[key], linear_run[key])
        for meta in (frozen_meta, linear_meta):
            if meta["other_constraint_steps"] or meta["torque_clipped_steps"]:
                raise RuntimeError(f"Unexpected constraints or clipping in {spec.name}")
        velocity = frozen_run["dq_rad_s"]
        linear_same_state = frozen_run["fixed_nm"] + np.sign(velocity) * fitted[:, 0] + velocity * fitted[:, 1]
        run = {
            "time_s": frozen_run["time_s"], "target_rad": frozen_run["target_rad"],
            "reference_motor_nm": frozen_run["motor_nm"], "fitted_motor_nm": linear_run["motor_nm"],
            "reference_q_rad": frozen_run["q_rad"], "reference_qdd_rad_s2": frozen_run["qdd_rad_s2"],
            "fitted_q_rad": linear_run["q_rad"], "fixed_nm": frozen_run["fixed_nm"],
            "linear_same_state_motor_nm": linear_same_state, "dq_rad_s": velocity, "sliding": frozen_run["sliding"],
            "torque_error_nm": linear_run["motor_nm"] - frozen_run["motor_nm"],
        }
        per_rollout = scores(spec.name, run["torque_error_nm"])
        rollout_rows.extend(per_rollout)
        velocity_rows.extend(velocity_scores(spec.name, [run]))
        trajectories.append({"reference": frozen_meta, "fitted": linear_meta})
        recordings.append(run)
        np.savez_compressed(output / f"{spec.name}.npz", **run)
        plot_torque_comparison(
            output / f"{spec.name}_torque.png", run, spec.name, per_rollout,
            model_labels=(("Frozen Stribeck model", "Identified Coulomb–viscous model"),
                          ("冻结 Stribeck 模型", "辨识的库仑–黏性模型")),
        )

    rollout_rows.extend(scores("held_out_pooled", np.concatenate([run["torque_error_nm"] for run in recordings])))
    velocity_rows.extend(velocity_scores("held_out_pooled", recordings))
    write_csv(output / "rollout_rmse.csv", rollout_rows)
    write_csv(output / "same_state_rmse.csv", velocity_rows)
    plot_friction_curves(output / "sliding_friction_curves.png", recordings, fitted)
    summary = {
        "base_model": str(MODEL_PATH.relative_to(ROOT)), "mujoco_version": mujoco.__version__,
        "frozen_friction": "BAM M2 Stribeck dry-friction bound plus viscous damping",
        "fitted_friction": "BAM M1 constant dry-friction bound plus viscous damping",
        "fit_method": "Per-joint nonnegative least squares on sliding samples from train_original",
        "transition_speed_rad_s": TRANSITION_SPEED_RAD_S, "stribeck_exponent": 2,
        "transition_parameter_source": "Synthetic benchmark setting",
        "timestep_s": reference.model.opt.timestep, "reference_kp": KP, "reference_kd": KD,
        "delay_steps": DELAY_STEPS, "noise_added": False,
        "sliding_min_speed_rad_s": MIN_SPEED, "high_sliding_min_speed_rad_s": HIGH_SPEED_RAD_S,
        "training_trajectory": train_meta, "held_out_trajectories": trajectories,
        "rollout_rmse": [row for row in rollout_rows if row["joint"] == "all"],
        "same_state_rmse": [row for row in velocity_rows if row["joint"] == "all"],
    }
    (output / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
