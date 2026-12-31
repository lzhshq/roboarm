#!/usr/bin/env python3
"""Fit sliding and viscous friction on the original FR3 Fourier excitation."""

from __future__ import annotations

import argparse
import csv
import json
import subprocess
from dataclasses import asdict, dataclass
from pathlib import Path

import matplotlib
import mujoco
import numpy as np

from fr3_frankatwin_bare import DELAY_STEPS, FRICTION_CONSTRAINT, MODEL_PATH, ROOT, FrankaTwinBare

matplotlib.use("Agg")
import matplotlib.pyplot as plt


MIN_SPEED = 0.05
KP, KD = 120.0, 12.0


@dataclass(frozen=True)
class Trajectory:
    name: str
    speed: float
    amplitude: tuple[float, ...] = (1.0,) * 7
    reverse: bool = False


TRAJECTORIES = (
    Trajectory("train_original", 1.0),
    Trajectory("v1_slow", 0.8),
    Trajectory("v2_fast_signed_scale", 1.3, (0.75, 0.82, -0.80, 0.80, 0.86, -0.72, 0.90)),
    Trajectory("v3_reverse", 1.0, reverse=True),
)


def load_fourier_coefficients():
    # Read the same coefficients the existing browser trajectory uses.
    source = """
    import {FR3_FOURIER_BASE_FREQUENCY_RAD_PER_SEC as omega,
            FR3_FOURIER_COEFFICIENTS as coeff} from './experiments/fr3-fourier-excitation.mjs';
    console.log(JSON.stringify({omega, ...coeff}));
    """
    parameters = json.loads(subprocess.check_output(
        ["node", "--input-type=module", "-e", source], cwd=ROOT, text=True,
    ))
    return parameters["omega"] * np.arange(1, 6), np.array(parameters["a"]), np.array(parameters["b"])


def collect(plant, fixed_model, spec, fourier):
    omega, a, b = fourier
    plant.reset()
    model, data = plant.model, plant.data
    fixed = mujoco.MjData(fixed_model)
    dt = model.opt.timestep
    home = data.qpos.copy()
    period = 2 * np.pi / omega[0]
    duration = period / spec.speed
    time = np.arange(int(np.ceil(duration / dt))) * dt
    phase_time = period - spec.speed * time if spec.reverse else spec.speed * time
    phase = phase_time[:, None] * omega
    sine, cosine = np.sin(phase), np.cos(phase)
    target = home + (sine @ (a / omega).T + (1 - cosine) @ (b / omega).T) * spec.amplitude
    rate = -spec.speed if spec.reverse else spec.speed
    target_velocity = (cosine @ a.T + sine @ b.T) * spec.amplitude * rate

    plant.delay.clear()
    plant.delay.extend(data.qfrc_bias.copy() for _ in range(DELAY_STEPS))
    arrays = {name: np.empty_like(target) for name in (
        "q_rad", "dq_rad_s", "qdd_rad_s2", "motor_nm", "fixed_nm",
    )}
    contact = np.zeros(len(time), dtype=bool)
    other_constraint = contact.copy()
    saturated = np.zeros_like(target, dtype=bool)
    mass_times_acceleration = np.empty(model.nv)
    lower, upper = model.actuator_ctrlrange.T
    for index, (q_ref, dq_ref) in enumerate(zip(target, target_velocity)):
        q, dq = arrays["q_rad"][index], arrays["dq_rad_s"][index]
        q[:], dq[:] = data.qpos, data.qvel
        fixed.qpos[:] = q
        fixed.qvel[:] = 0
        mujoco.mj_fwdPosition(fixed_model, fixed)
        mujoco.mj_fwdVelocity(fixed_model, fixed)
        command = fixed.qfrc_bias + KP * (q_ref - q) + KD * (dq_ref - dq)
        plant.step(command)

        # mj_step leaves these force and acceleration fields at the pre-step state.
        arrays["qdd_rad_s2"][index] = data.qacc
        arrays["motor_nm"][index] = data.qfrc_actuator
        fixed.qvel[:] = dq
        mujoco.mj_fwdVelocity(fixed_model, fixed)
        mujoco.mj_mulM(fixed_model, fixed, mass_times_acceleration, data.qacc)
        arrays["fixed_nm"][index] = mass_times_acceleration + fixed.qfrc_bias
        contact[index] = data.ncon > 0
        other_constraint[index] = np.any(data.efc_type[:data.nefc] != FRICTION_CONSTRAINT)
        saturated[index] = (data.ctrl < lower) | (data.ctrl > upper)

    if not all(np.isfinite(values).all() for values in arrays.values()):
        raise RuntimeError(f"Nonfinite simulation data in {spec.name}")
    usable = ~(other_constraint[:, None] | saturated)
    sliding = usable & (np.abs(arrays["dq_rad_s"]) >= MIN_SPEED)
    range_min, range_max = model.jnt_range.T
    margin = np.minimum(arrays["q_rad"] - range_min, range_max - arrays["q_rad"])
    metadata = {
        **asdict(spec), "duration_s": duration, "samples": len(time),
        "contact_steps": int(contact.sum()), "other_constraint_steps": int(other_constraint.sum()),
        "torque_clipped_steps": int(saturated.any(axis=1).sum()),
        "joint_limit_margin_rad": float(margin.min()),
        "max_tracking_error_deg": float(np.rad2deg(np.max(np.abs(arrays["q_rad"] - target)))),
    }
    return dict(time_s=time, target_rad=target, sliding=sliding, usable=usable, **arrays), metadata


def fit(train, *, nonnegative=False):
    if nonnegative:
        from scipy.optimize import nnls

    speed = train["dq_rad_s"]
    residual = train["motor_nm"] - train["fixed_nm"]
    parameters = np.empty((7, 2))
    conditions = []
    for joint in range(7):
        use = train["sliding"][:, joint]
        dq = speed[use, joint]
        matrix = np.column_stack((np.sign(dq), dq))
        torque = residual[use, joint]
        coefficients, _, rank, _ = np.linalg.lstsq(matrix, torque, rcond=None)
        if rank != 2 or not (np.any(dq > 0) and np.any(dq < 0)):
            raise RuntimeError(f"Inadequate sliding excitation at J{joint + 1}")
        scale = np.linalg.norm(matrix, axis=0)
        if nonnegative and np.any(coefficients < 0):
            coefficients = nnls(matrix / scale, torque)[0] / scale
        parameters[joint] = coefficients
        conditions.append(float(np.linalg.cond(matrix / scale)))
    return parameters, conditions


def rmse(error, use):
    return float(np.sqrt(np.mean(np.square(error[use]))))


def score(name, runs):
    rows = []
    baseline = np.concatenate([run["fixed_nm"] - run["motor_nm"] for run in runs])
    fitted = np.concatenate([run["predicted_nm"] - run["motor_nm"] for run in runs])
    for scope in ("sliding", "usable"):
        mask = np.concatenate([run[scope] for run in runs])
        for joint in [*range(7), None]:
            index = np.s_[:, joint] if joint is not None else np.s_[:, :]
            use = mask[index]
            rows.append({
                "trajectory": name, "scope": "sliding" if scope == "sliding" else "full",
                "joint": f"J{joint + 1}" if joint is not None else "all",
                "samples": int(use.sum()),
                "no_friction_rmse_nm": rmse(baseline[index], use),
                "fitted_rmse_nm": rmse(fitted[index], use),
            })
    return rows


def plot(output, run, stats, spec):
    titles = {
        "v1_slow": "V1 | Original path at 0.8× speed",
        "v2_fast_signed_scale": "V2 | 1.3× speed with signed joint scaling",
        "v3_reverse": "V3 | Original path traversed in reverse",
    }
    fig, grid = plt.subplots(4, 2, figsize=(12, 9), sharex=True, layout="constrained")
    fig.suptitle(f"FR3 held-out torque predictions\n{titles[spec.name]}", fontsize=15)
    for joint, ax in enumerate(grid.flat):
        if joint == 7:
            ax.axis("off")
            continue
        time = run["time_s"]
        ax.plot(time, run["fixed_nm"][:, joint], color="#9199a8", lw=1.05, label="No friction")
        ax.plot(time, run["motor_nm"][:, joint], color="#182337", lw=1.5, label="Virtual robot")
        ax.plot(time, run["predicted_nm"][:, joint], color="#2866dd", ls="--", lw=1.2, label="Fitted friction")
        sliding, full = (next(row["fitted_rmse_nm"] for row in stats
                              if row["scope"] == scope and row["joint"] == f"J{joint + 1}")
                         for scope in ("sliding", "full"))
        ax.set_title(f"J{joint + 1}  ·  RMSE {sliding:.2g} sliding  /  {full:.3f} full", loc="left", fontsize=9)
        ax.set_ylabel("N·m")
        ax.grid(alpha=0.19)
        ax.set_xlim(time[0], time[-1])
        if joint >= 5:
            ax.tick_params(labelbottom=True)
            ax.set_xlabel("Time (s)")
    handles, labels = grid.flat[0].get_legend_handles_labels()
    guide = grid.flat[7]
    guide.legend(handles, labels, loc="upper left", frameon=False)
    guide.text(0.03, 0.35, f"RMSE in N·m\nSliding: |dq| ≥ {MIN_SPEED:.2f} rad/s\nFull: includes starts, stops and reversals",
               transform=guide.transAxes, va="top", color="#384458", fontsize=9)
    fig.savefig(output, dpi=180)
    plt.close(fig)


def write_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=ROOT / "research/results/fr3-fourier-linear-friction")
    output = parser.parse_args().output_dir
    output.mkdir(parents=True, exist_ok=True)

    plant = FrankaTwinBare()
    fixed_model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    fixed_model.dof_damping[:] = 0
    fixed_model.dof_frictionloss[:] = 0
    fourier = load_fourier_coefficients()
    train, train_meta = collect(plant, fixed_model, TRAJECTORIES[0], fourier)
    fitted, conditions = fit(train)
    # The runtime friction bound switches during each step. Reset to read sliding values.
    plant.reset()
    truth = np.column_stack((plant.model.dof_frictionloss, plant.model.dof_damping))
    write_csv(output / "parameters.csv", [{
        "joint": f"J{joint + 1}",
        "sliding_reference_nm": truth[joint, 0], "sliding_fitted_nm": fitted[joint, 0],
        "viscous_reference_nm_s_per_rad": truth[joint, 1], "viscous_fitted_nm_s_per_rad": fitted[joint, 1],
        "fit_samples": int(train["sliding"][:, joint].sum()), "scaled_condition_number": conditions[joint],
    } for joint in range(7)])

    stats, held_out, metadata = [], [], []
    for spec in TRAJECTORIES:
        run, details = (train, train_meta) if spec == TRAJECTORIES[0] else collect(plant, fixed_model, spec, fourier)
        speed = run["dq_rad_s"]
        run["predicted_nm"] = run["fixed_nm"] + np.sign(speed) * fitted[:, 0] + speed * fitted[:, 1]
        result = score(spec.name, [run])
        stats.extend(result)
        metadata.append(details)
        np.savez_compressed(output / f"{spec.name}.npz", **run)
        if spec != TRAJECTORIES[0]:
            plot(output / f"{spec.name}_torque.png", run, result, spec)
            held_out.append(run)

    stats.extend(score("held_out_pooled", held_out))
    write_csv(output / "rmse.csv", stats)
    summary = {
        "virtual_robot": str(MODEL_PATH.relative_to(ROOT)), "mujoco_version": mujoco.__version__,
        "timestep_s": plant.model.opt.timestep, "delay_steps": DELAY_STEPS, "noise_added": False,
        "acceleration_source": "MuJoCo qacc at the same pre-step state as applied torque",
        "sliding_min_speed_rad_s": MIN_SPEED, "reference_kp": KP, "reference_kd": KD,
        "trajectories": metadata, "max_abs_parameter_errors": np.max(np.abs(truth - fitted), axis=0).tolist(),
        "seven_joint_rmse": [row for row in stats if row["joint"] == "all"],
    }
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
