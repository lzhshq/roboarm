#!/usr/bin/env python3
"""Re-run held-out Fourier tracks with fitted friction installed in MuJoCo."""

from __future__ import annotations

import argparse
import csv
import json
from os.path import relpath
from pathlib import Path
import xml.etree.ElementTree as ET

import matplotlib
import mujoco
import numpy as np

from fr3_fourier_friction_identification import (
    KD, KP, TRAJECTORIES, collect, load_fourier_coefficients, write_csv,
)
from fr3_frankatwin_bare import DELAY_STEPS, JOINTS, MODEL_PATH, ROOT, STATIC, FrankaTwinBare

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager


COMPARISON_TITLES = {
    "v1_slow": "原轨迹 · 0.8 倍速",
    "v2_fast_signed_scale": "原轨迹 · 1.3 倍速、逐轴缩放，J3 和 J6 位移取反",
    "v3_reverse": "沿原轨迹反向走完一圈",
}


def fitted_model(parameter_file, output):
    with parameter_file.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    if [row["joint"] for row in rows] != [f"J{i}" for i in range(1, 8)]:
        raise ValueError("Expected parameters in J1–J7 order")
    friction = np.array([float(row["sliding_fitted_nm"]) for row in rows])
    damping = np.array([float(row["viscous_fitted_nm_s_per_rad"]) for row in rows])
    if not (np.isfinite(friction).all() and np.isfinite(damping).all()
            and np.all((friction >= 0) & (friction <= STATIC)) and np.all(damping >= 0)):
        raise ValueError("Invalid sliding friction or joint damping")

    tree = ET.parse(MODEL_PATH)
    root = tree.getroot()
    root.set("model", "fr3_fourier_fitted_friction")
    compiler = root.find("compiler")
    assets = (MODEL_PATH.parent / compiler.attrib["meshdir"]).resolve()
    compiler.set("meshdir", relpath(assets, output.parent.resolve()))
    root.insert(0, ET.Comment("Use FrankaTwinBare to apply the static friction bounds and motor delay."))
    for name, sliding, viscous in zip(JOINTS, friction, damping):
        joint = root.find(f".//joint[@name='{name}']")
        joint.set("frictionloss", repr(float(sliding)))
        joint.set("damping", repr(float(viscous)))
    ET.indent(tree, space="  ")
    tree.write(output, encoding="utf-8")

    plant = FrankaTwinBare(output)
    np.testing.assert_array_equal(plant.sliding_friction, friction)
    np.testing.assert_array_equal(plant.model.dof_frictionloss, friction)
    np.testing.assert_array_equal(plant.model.dof_damping, damping)
    return plant


def scores(name, error):
    return [{
        "trajectory": name, "joint": f"J{joint + 1}" if joint < 7 else "all",
        "samples": values.size,
        "motor_torque_rmse_nm": float(np.sqrt(np.mean(values ** 2))),
        "motor_torque_max_abs_error_nm": float(np.max(np.abs(values))),
    } for joint, values in enumerate([*error.T, error])]


def plot_torque_comparison(output, run, trajectory, stats, *, model_labels=None, additional_model=None,
                           short_labels=("Linear", "线性")):
    family = ["Noto Sans CJK SC", "DejaVu Sans"]
    try:
        font_manager.findfont(family[0], fallback_to_default=False)
    except ValueError:
        family = ["DejaVu Sans"]
        title = "FR3 motor torque | Held-out rollout"
        subtitle = {
            "v1_slow": "Original path at 0.8× speed",
            "v2_fast_signed_scale": "1.3× speed with signed joint scaling",
            "v3_reverse": "Original path traversed in reverse",
        }[trajectory]
        reference_label, fitted_label, time_label = "Twin parameters (MuJoCo)", "Identified model", "Time (s)"
        if model_labels is not None:
            reference_label, fitted_label = model_labels[0]
    else:
        title, subtitle = "FR3 七轴电机力矩对比", COMPARISON_TITLES[trajectory]
        reference_label, fitted_label, time_label = "FrankaTwin 参数移植版", "你的辨识模型", "时间 (s)"
        if model_labels is not None:
            reference_label, fitted_label = model_labels[1]

    with plt.rc_context({"font.family": family}):
        fig, grid = plt.subplots(4, 2, figsize=(11, 8), sharex=True, layout="constrained")
        fig.suptitle(f"{title}\n{subtitle}", fontsize=15)
        time = run["time_s"]
        for joint, ax in enumerate(grid.flat[:7]):
            ax.plot(time, run["reference_motor_nm"][:, joint], color="#244d9b", lw=2.1, label=reference_label)
            error = f"RMSE {stats[joint]['motor_torque_rmse_nm']:.2e} N·m"
            if additional_model is not None:
                values, labels, additional_stats = additional_model
                ax.plot(time, values[:, joint], color="#57aeb2", lw=1.4, ls=":",
                        label=labels[0 if len(family) == 1 else 1])
                first_error = stats[joint]['motor_torque_rmse_nm']
                second_error = additional_stats[joint]['motor_torque_rmse_nm']
                first, second = (short_labels[0], "Two-step") if len(family) == 1 else (short_labels[1], "两步")
                error = f"{first} {first_error:.2e} / {second} {second_error:.2e} N·m"
            ax.plot(time, run["fitted_motor_nm"][:, joint], color="#d36b20", lw=1.4,
                    linestyle=(0, (4, 3)), label=fitted_label)
            ax.set_title(f"J{joint + 1}   ·   {error}", loc="left", fontsize=9)
            ax.set_ylabel("N·m")
            ax.set_xlim(time[0], time[-1])
            ax.grid(alpha=0.2)
            if joint >= 5:
                ax.tick_params(labelbottom=True)
                ax.set_xlabel(time_label)
        guide = grid.flat[7]
        guide.axis("off")
        guide.legend(*grid.flat[0].get_legend_handles_labels(), loc="center", frameon=False, fontsize=11)
        if additional_model is not None:
            guide.set_title("RMSE against frozen model" if len(family) == 1 else "相对冻结模型的 RMSE")
        fig.savefig(output, dpi=180)
        plt.close(fig)


def plot_error(output, recordings, pooled):
    fig, grid = plt.subplots(4, 2, figsize=(11, 8), sharex=True, layout="constrained")
    fig.suptitle("FR3 held-out rollouts | Motor torque error after fitting", fontsize=15)
    for joint, ax in enumerate(grid.flat):
        if joint == 7:
            ax.axis("off")
            continue
        for label, color, run in recordings:
            ax.plot(run["time_s"], run["torque_error_nm"][:, joint], lw=1, color=color, label=label)
        value = pooled[joint]["motor_torque_rmse_nm"]
        ax.set_title(f"J{joint + 1}  ·  pooled RMSE {value:.2e} N·m", loc="left", fontsize=9)
        ax.set_ylabel("N·m")
        ax.grid(alpha=0.2)
        if joint >= 5:
            ax.tick_params(labelbottom=True)
            ax.set_xlabel("Time (s)")
    guide = grid.flat[7]
    guide.legend(*grid.flat[0].get_legend_handles_labels(), loc="upper left", frameon=False)
    guide.text(0.04, 0.34, "Error = fitted-model rollout − virtual-robot rollout\n"
               "Full trajectories include starts, stops and reversals.",
               transform=guide.transAxes, va="top", color="#384458", fontsize=9)
    fig.savefig(output, dpi=180)
    plt.close(fig)


def main():
    results = ROOT / "research/results/fr3-fourier-linear-friction"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fit-dir", type=Path, default=results)
    parser.add_argument("--output-dir", type=Path, default=results / "rollout")
    args = parser.parse_args()
    output = args.output_dir
    output.mkdir(parents=True, exist_ok=True)

    fitted = fitted_model(args.fit_dir / "parameters.csv", output / "fr3_fitted_friction.xml")
    reference = FrankaTwinBare()
    fixed_model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    fixed_model.dof_damping[:] = 0
    fixed_model.dof_frictionloss[:] = 0
    fourier = load_fourier_coefficients()
    stats, recordings, trajectory_metadata = [], [], []
    labels = ("V1  Slow", "V2  Faster / scaled", "V3  Reverse")
    colors = ("#2459cd", "#c06436", "#167760")
    for spec, label, color in zip(TRAJECTORIES[1:], labels, colors):
        baseline, baseline_meta = collect(reference, fixed_model, spec, fourier)
        candidate, candidate_meta = collect(fitted, fixed_model, spec, fourier)
        with np.load(args.fit_dir / f"{spec.name}.npz") as saved:
            np.testing.assert_array_equal(baseline["time_s"], saved["time_s"])
            np.testing.assert_allclose(baseline["target_rad"], saved["target_rad"], atol=1e-13, rtol=0)
            np.testing.assert_allclose(baseline["motor_nm"], saved["motor_nm"], atol=1e-8, rtol=0)
        for key in ("time_s", "target_rad"):
            np.testing.assert_array_equal(baseline[key], candidate[key])
        torque_error = candidate["motor_nm"] - baseline["motor_nm"]
        trajectory_scores = scores(spec.name, torque_error)
        stats.extend(trajectory_scores)
        run = {
            "time_s": baseline["time_s"], "target_rad": baseline["target_rad"],
            "reference_motor_nm": baseline["motor_nm"], "fitted_motor_nm": candidate["motor_nm"],
            "torque_error_nm": torque_error,
            "reference_q_rad": baseline["q_rad"], "fitted_q_rad": candidate["q_rad"],
        }
        np.savez_compressed(output / f"{spec.name}.npz", **run)
        plot_torque_comparison(output / f"{spec.name}_twin_vs_fitted.png", run, spec.name, trajectory_scores)
        recordings.append((label, color, run))
        trajectory_metadata.append({
            "reference": baseline_meta, "fitted": candidate_meta,
            "max_angle_disagreement_deg": float(np.rad2deg(np.max(np.abs(candidate["q_rad"] - baseline["q_rad"])))),
        })

    pooled = scores("held_out_pooled", np.concatenate([run["torque_error_nm"] for _, _, run in recordings]))
    stats.extend(pooled)
    write_csv(output / "rmse.csv", stats)
    plot_error(output / "seven_joint_torque_error.png", recordings, pooled)
    summary = {
        "mujoco_version": mujoco.__version__, "timestep_s": reference.model.opt.timestep,
        "delay_steps": DELAY_STEPS, "reference_kp": KP, "reference_kd": KD,
        "static_friction_nm": STATIC.tolist(),
        "trajectories": trajectory_metadata,
        "seven_joint_rmse": [row for row in stats if row["joint"] == "all"],
    }
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
