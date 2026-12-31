#!/usr/bin/env python3
"""Fit a physical FR3 plant directly to the public measured-torque logs."""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from itertools import product
import json
import os
import tempfile
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor

import cvxpy as cp
import mujoco
import numpy as np
import pinocchio as pin
from scipy.linalg import block_diag
from scipy.signal import savgol_filter

from fr3_closed_loop_comparison import (
    CONTROLLER_D, CONTROLLER_K, TORQUE_LIMITS_NM, FIXED_ARMATURE,
    inertial_origin_to_com, pseudo_inertia, pseudo_inertia_basis,
)
from fr3_public_data_identification import PINOCCHIO_TO_ROBOARM, extract_nominal_standard_parameters


N = 7
ARMATURE = slice(70, 77)
FRICTION = slice(77, 112)
BIAS = slice(112, 119)
PARAMETER_COUNT = 119
WIDTHS = (0.06, 0.2, 0.4)
LOW_SPEED_SCALE = 0.18
TIMESTEP = 0.001
WINDOW = 41
TRIM = 20
JOINTS = [f"fr3_joint{i}" for i in range(1, 8)]
JOINT_INDEX = np.arange(N)
SIGNALS = ("q", "dq", "tau_J", "tau_J_d", "q_d", "dq_d")
BAD_WARNINGS = (
    mujoco.mjtWarning.mjWARN_BADQPOS, mujoco.mjtWarning.mjWARN_BADQVEL,
    mujoco.mjtWarning.mjWARN_BADQACC, mujoco.mjtWarning.mjWARN_BADCTRL,
)


def save_json(path, payload):
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False) + "\n")


def read_log(path):
    with path.open() as stream:
        header = stream.readline().strip().split(",")
        columns = ["ros_time_ns"] + [f"{name}_{j}" for name in SIGNALS for j in range(N)]
        records = np.loadtxt(stream, delimiter=",", usecols=[header.index(c) for c in columns])
    time = (records[:, 0] - records[0, 0]) * 1e-9
    if len(time) < WINDOW or not np.isfinite(records).all() or np.any(np.diff(time) <= 0):
        raise ValueError(f"{path}: invalid telemetry or timestamps")
    values = np.split(records[:, 1:], len(SIGNALS), axis=1)
    return time, dict(zip(SIGNALS, values))


def interpolate(time, values, query):
    return np.column_stack([np.interp(query, time, values[:, joint]) for joint in range(N)])


def measured_states(time, log, stride):
    # Regularize irregular ROS timestamps before taking a Savitzky–Golay derivative.
    clock = np.arange(int(time[-1] / TIMESTEP) + 1) * TIMESTEP
    velocity = interpolate(time, log["dq"], clock)
    acceleration = savgol_filter(velocity, WINDOW, 3, deriv=1, delta=TIMESTEP, axis=0)
    sample = np.arange(TRIM, len(clock) - TRIM, stride)
    time_sample = clock[sample]
    return (
        time_sample, interpolate(time, log["q"], time_sample), velocity[sample],
        acceleration[sample], interpolate(time, log["tau_J"], time_sample),
    )


def friction_basis(dq, width, low_speed_scale=LOW_SPEED_SCALE):
    smooth = np.tanh(dq / width)
    positive = np.maximum(smooth, 0)
    negative = np.minimum(smooth, 0)
    envelope = np.exp(-np.square(dq / low_speed_scale))
    return np.stack((dq, positive, negative, positive * envelope, negative * envelope), axis=-1)


def rigid_design(model, q, dq, ddq):
    data = model.createData()
    design = np.empty((len(q), N, 70))
    for row, (position, velocity, acceleration) in enumerate(zip(q, dq, ddq)):
        design[row] = pin.computeJointTorqueRegressor(model, data, position, velocity, acceleration)
    return design


def build_design(rigid, dq, ddq, width):
    design = np.zeros((len(dq), N, PARAMETER_COUNT))
    design[:, :, :70] = rigid
    design[:, JOINT_INDEX, 70 + JOINT_INDEX] = ddq
    design[:, JOINT_INDEX[:, None], 77 + JOINT_INDEX[:, None] * 5 + np.arange(5)] = friction_basis(dq, width)
    design[:, JOINT_INDEX, 112 + JOINT_INDEX] = 1
    return design.reshape(-1, PARAMETER_COUNT)


@dataclass
class Moments:
    gram: np.ndarray
    target_projection: np.ndarray
    target_energy: float
    count: int

    @classmethod
    def empty(cls):
        return cls(np.zeros((PARAMETER_COUNT, PARAMETER_COUNT)), np.zeros(PARAMETER_COUNT), 0.0, 0)

    def add(self, design, target):
        self.gram += design.T @ design
        self.target_projection += design.T @ target
        self.target_energy += float(target @ target)
        self.count += len(target)

    def rmse(self, parameters):
        error = parameters @ self.gram @ parameters - 2 * parameters @ self.target_projection + self.target_energy
        return float(np.sqrt(max(error, 0) / self.count))

    def __add__(self, other):
        return Moments(self.gram + other.gram, self.target_projection + other.target_projection,
                       self.target_energy + other.target_energy, self.count + other.count)


@dataclass(frozen=True)
class Candidate:
    width: float
    friction: str
    armature_penalty: float | None
    inertia_penalty: float
    observation_bias: bool
    minimum_armature_fraction: float = 0.0


def nominal_rigid(source_xml):
    _, standard = extract_nominal_standard_parameters(source_xml)
    return standard[:70].reshape(N, 10)[:, np.argsort(PINOCCHIO_TO_ROBOARM)].ravel(), standard[70:].reshape(N, 3)


def inertia_geometry(prior):
    directions = pseudo_inertia_basis()
    whitened_blocks = []
    for rigid in prior.reshape(N, 10):
        values, vectors = np.linalg.eigh(pseudo_inertia(rigid))
        inverse_sqrt = (vectors / np.sqrt(values)) @ vectors.T
        whitened_blocks.append(np.array([inverse_sqrt @ direction @ inverse_sqrt for direction in directions]))
    scales = []
    for block in whitened_blocks:
        _, singular, vectors = np.linalg.svd(block.reshape(10, 16).T, full_matrices=False)
        scales.append(vectors.T / singular)
    return whitened_blocks, block_diag(*scales, np.eye(PARAMETER_COUNT - 70))


def solve(moments, candidate, prior, geometry):
    blocks, scale = geometry
    center = np.r_[prior, FIXED_ARMATURE, np.zeros(PARAMETER_COUNT - 77)]
    delta = cp.Variable(PARAMETER_COUNT)
    parameters = center + scale @ delta
    friction = cp.reshape(parameters[FRICTION], (N, 5), order="C")
    arms = parameters[ARMATURE]
    bias = parameters[BIAS]
    gram = scale.T @ moments.gram @ scale / moments.count
    gradient = scale.T @ (moments.gram @ center - moments.target_projection) / moments.count
    objective = cp.quad_form(delta, cp.psd_wrap((gram + gram.T) / 2)) + 2 * gradient @ delta
    objective += candidate.inertia_penalty * cp.sum_squares(delta[:70])
    objective += 0.001 * cp.sum_squares(friction)
    objective += 0.02 * cp.sum_squares(bias)
    constraints = [friction >= 0]
    if candidate.friction == "symmetric":
        constraints += [friction[:, 1] == friction[:, 2]]
    if candidate.friction != "asymmetric_low_speed":
        constraints += [friction[:, 3:] == 0]
    if candidate.armature_penalty is None:
        constraints += [arms == FIXED_ARMATURE]
    else:
        objective += candidate.armature_penalty * cp.sum_squares(arms / FIXED_ARMATURE - 1)
        constraints += [arms >= candidate.minimum_armature_fraction * FIXED_ARMATURE,
                        arms <= 2 * FIXED_ARMATURE]
    if not candidate.observation_bias:
        constraints += [bias == 0]
    for link, matrices in enumerate(blocks):
        first = 10 * link
        mass = parameters[first]
        constraints += [mass >= 0.5 * prior[first], mass <= 2 * prior[first]]
        normalized = sum(matrix * parameters[first + index] for index, matrix in enumerate(matrices))
        constraints += [normalized >> 0.02 * np.eye(4)]
    problem = cp.Problem(cp.Minimize(objective), constraints)
    problem.solve(solver=cp.CLARABEL, tol_gap_abs=2e-6, tol_gap_rel=2e-6, tol_feas=1e-7)
    if problem.status not in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE) or not np.isfinite(parameters.value).all():
        raise RuntimeError(f"Fit failed: {candidate}, {problem.status}")
    violation = max(float(np.max(constraint.violation())) for constraint in constraints)
    if violation > 1e-6:
        raise RuntimeError(f"Fit violated constraints by {violation:.3g}: {candidate}")
    solution = parameters.value.copy()
    if min(np.linalg.eigvalsh(pseudo_inertia(link)).min() for link in solution[:70].reshape(N, 10)) <= 0:
        raise RuntimeError("Fitted pseudo-inertia is not positive definite")
    solution[ARMATURE] = np.maximum(solution[ARMATURE], 0)
    solution[FRICTION] = np.maximum(solution[FRICTION], 0)
    if candidate.friction != "asymmetric_low_speed":
        solution[FRICTION].reshape(N, 5)[:, 3:] = 0
    if not candidate.observation_bias:
        solution[BIAS] = 0
    return solution, {"status": problem.status, "max_constraint_violation": violation}


def armature_diagnostics(moments):
    # Project scaled acceleration columns away from the span of all other columns.
    gram = moments.gram
    scale = np.sqrt(np.diag(gram))
    support = np.outer(scale, scale)
    correlation = np.divide(gram, support, out=np.zeros_like(gram), where=support > 0)
    nuisance = np.r_[0:70, 77:PARAMETER_COUNT]
    cross = correlation[nuisance, ARMATURE]
    remaining = correlation[ARMATURE, ARMATURE] - cross.T @ np.linalg.pinv(
        correlation[np.ix_(nuisance, nuisance)], rcond=1e-10, hermitian=True
    ) @ cross
    return {
        "isolated_column_norm_fraction": np.sqrt(np.clip(np.diag(remaining), 0, 1)).tolist(),
        "conditional_eigenvalues": np.linalg.eigvalsh(remaining).tolist(),
        "scaled_design_rank": int(np.linalg.matrix_rank(correlation, tol=1e-10, hermitian=True)),
    }


def fit_cohort(train_paths, pin_model, source_xml, stride, workers):
    training = {width: Moments.empty() for width in WIDTHS}
    validation = {width: Moments.empty() for width in WIDTHS}
    manifests = {"tuning_fit": [], "tuning_validation": []}
    command_peak = np.zeros(N)
    validation_paths = []
    for index, path in enumerate(train_paths):
        time, log = read_log(path)
        command_peak = np.maximum(command_peak, np.abs(log["tau_J_d"]).max(axis=0))
        _, q, dq, ddq, torque = measured_states(time, log, stride)
        rigid = rigid_design(pin_model, q, dq, ddq)
        use_validation = index % 5 == 4
        destination = validation if use_validation else training
        if use_validation:
            validation_paths.append(path)
        manifests["tuning_validation" if use_validation else "tuning_fit"].append(path.name)
        for width, accumulator in destination.items():
            accumulator.add(build_design(rigid, dq, ddq, width), torque.ravel())
        if (index + 1) % 20 == 0 or index + 1 == len(train_paths):
            print(f"Training telemetry {index + 1}/{len(train_paths)}", flush=True)

    prior, _ = nominal_rigid(source_xml)
    geometry = inertia_geometry(prior)
    candidates = []
    grid = product(WIDTHS, ("symmetric", "asymmetric_low_speed"), (None, 0.003, 0.03),
                   (0.0003, 0.003), (False, True))
    for settings in grid:
        candidate = Candidate(*settings)
        parameters, solver = solve(training[candidate.width], candidate, prior, geometry)
        candidates.append({
            "settings": vars(candidate),
            "solver": solver,
            "train_rmse_nm": training[candidate.width].rmse(parameters),
            "validation_rmse_nm": validation[candidate.width].rmse(parameters),
            "tuning_armature_kg_m2": parameters[ARMATURE].tolist(),
        })
    candidates.sort(key=lambda entry: entry["validation_rmse_nm"])
    selected = Candidate(**candidates[0]["settings"])
    comparison = next(item for item in candidates if
                      (item["settings"]["armature_penalty"] is None) != (selected.armature_penalty is None))
    alternate = Candidate(**comparison["settings"])
    full = training[selected.width] + validation[selected.width]
    primary_parameters, primary_solver = solve(full, selected, prior, geometry)
    alternate_parameters, alternate_solver = solve(
        training[alternate.width] + validation[alternate.width], alternate, prior, geometry
    )
    forward, forward_parameters, forward_details = select_forward_model(
        selected, alternate, training, validation, prior, geometry, validation_paths, source_xml, workers,
    )
    details = {
        "splits": manifests,
        "candidates": candidates,
        "best_other_armature_candidate": comparison,
        "train_refit_rmse_nm": full.rmse(primary_parameters),
        "train_refit_state_count": full.count // N,
        "training_tau_J_d_abs_max_nm": command_peak.tolist(),
        "refit_solver": primary_solver,
        "other_armature_refit_solver": alternate_solver,
        "forward_selection": forward_details,
        "identifiability": armature_diagnostics(full),
    }
    return selected, primary_parameters, alternate, alternate_parameters, forward, forward_parameters, details


def make_baselines(source_xml, upstream_root, previous_fit):
    nominal, joint_terms = nominal_rigid(source_xml)
    with np.load(upstream_root / "results/identification/identified_params.npz", allow_pickle=False) as author:
        published = author["phi_identified"]
    with np.load(previous_fit, allow_pickle=False) as existing:
        previous = existing["phi_identified"]
        previous_armature = existing["armature_fixed"]
    models = {}
    for name, rigid, arms, damping, coulomb in (
        ("nominal", nominal, joint_terms[:, 0], joint_terms[:, 1], joint_terms[:, 2]),
        ("author_pc_irls", published[:70], FIXED_ARMATURE, published[71::2], published[70::2]),
        ("previous_projection", previous[:70], previous_armature, previous[71::2], previous[70::2]),
    ):
        parameters = np.zeros(PARAMETER_COUNT)
        parameters[:70] = rigid
        parameters[ARMATURE] = arms
        friction = parameters[FRICTION].reshape(N, 5)
        friction[:, 0] = damping
        friction[:, 1] = friction[:, 2] = coulomb
        models[name] = 0.4, parameters
    return models


def write_plant(output, source_xml, name, width, parameters):
    import xml.etree.ElementTree as ET

    def fmt(values):
        return " ".join(f"{value:.15g}" for value in np.ravel(values))

    output.mkdir(parents=True, exist_ok=True)
    root = ET.parse(source_xml).getroot()
    root.set("model", f"fr3_{name}")
    compiler = root.find("compiler")
    compiler.set("meshdir", os.path.relpath(source_xml.parent / compiler.get("meshdir"), output))
    root.find("option").set("timestep", str(TIMESTEP))
    profile = {
        "xml": f"{name}.xml",
        "friction_transition_rad_s": width,
        "low_speed_envelope_rad_s": LOW_SPEED_SCALE,
        "friction_columns": ["viscous", "coulomb_positive", "coulomb_negative",
                             "low_speed_positive", "low_speed_negative"],
        "friction_coefficients": parameters[FRICTION].reshape(N, 5).tolist(),
        "armature_kg_m2": parameters[ARMATURE].tolist(),
        "observation_offset_nm": parameters[BIAS].tolist(),
        "runtime": "MJCF includes viscous damping; subtract smooth_friction from qfrc_applied on each step. "
                   "Add observation offset only to predicted torque sensor readings.",
    }
    actuator = root.find("actuator")
    actuator.clear()
    for index, joint_name in enumerate(JOINTS):
        body = root.find(f".//body[@name='fr3_link{index + 1}']")
        inertial = body.find("inertial")
        mass, com, inertia = inertial_origin_to_com(parameters[index*10:(index+1)*10])
        inertial.attrib.clear()
        inertial.set("mass", fmt(mass))
        inertial.set("pos", fmt(com))
        inertial.set("fullinertia", fmt(inertia[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]))
        joint = body.find(f"joint[@name='{joint_name}']")
        joint.set("armature", fmt(parameters[ARMATURE][index]))
        joint.set("damping", fmt(parameters[FRICTION].reshape(N, 5)[index, 0]))
        joint.set("frictionloss", "0")
        torque_limit = TORQUE_LIMITS_NM[index]
        ET.SubElement(actuator, "motor", {
            "name": f"motor{index + 1}", "joint": joint_name, "gear": "1",
            "ctrllimited": "true", "ctrlrange": fmt([-torque_limit, torque_limit]),
        })
    ET.indent(root)
    ET.ElementTree(root).write(output / profile["xml"], encoding="unicode")
    profile_path = output / f"{name}.json"
    save_json(profile_path, profile)
    return profile_path


def load_plant(profile_path):
    profile = json.loads(profile_path.read_text())
    model = mujoco.MjModel.from_xml_path(str(profile_path.parent / profile["xml"]))
    # This dataset is free motion. Exclude collisions from the benchmark dynamics.
    model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
    return model, profile


def smooth_friction(profile, dq):
    basis = friction_basis(dq, profile["friction_transition_rad_s"], profile["low_speed_envelope_rad_s"])
    return np.sum(basis[..., 1:] * np.asarray(profile["friction_coefficients"])[:, 1:], axis=-1)


def inverse_dynamics(model, profile, q, dq, ddq):
    data = mujoco.MjData(model)
    predictions = np.empty_like(q)
    velocity_torque = smooth_friction(profile, dq) + profile["observation_offset_nm"]
    for index in range(len(q)):
        data.qpos[:] = q[index]
        data.qvel[:] = dq[index]
        data.qacc[:] = ddq[index]
        mujoco.mj_inverse(model, data)
        predictions[index] = data.qfrc_inverse + velocity_torque[index]
    return predictions


def score_replay(path):
    time, log = read_log(path)
    clock = np.arange(int(time[-1] / TIMESTEP) + 1) * TIMESTEP
    measured = {name: interpolate(time, log[name], clock) for name in ("q", "dq", "tau_J")}
    result = {}
    for name, (model, profile) in _worker_plants.items():
        error = open_loop_segments(model, profile, measured, path)
        result[name] = np.sum(np.square(error), axis=(0, 2)), len(error) * N
    return result


def select_forward_model(best_inverse, other_armature, training, validation, prior,
                         geometry, validation_paths, source_xml, workers):
    from dataclasses import replace

    fixed = next(option for option in (best_inverse, other_armature) if option.armature_penalty is None)
    free = next(option for option in (best_inverse, other_armature) if option.armature_penalty is not None)
    settings = {
        "fixed": fixed,
        "fixed_symmetric": replace(fixed, friction="symmetric"),
        "fixed_asymmetric": replace(fixed, friction="asymmetric"),
        "fixed_width_0.2": replace(fixed, width=0.2),
        "fixed_width_0.4": replace(fixed, width=0.4),
        "fixed_no_offset": replace(fixed, observation_bias=False),
        "fixed_stronger_inertia_prior": replace(fixed, inertia_penalty=0.003),
    }
    settings.update({f"fraction_{fraction:g}": replace(free, minimum_armature_fraction=fraction)
                     for fraction in (0.0, 0.25, 0.5, 0.75, 0.9)})
    diagnostics = {}
    with tempfile.TemporaryDirectory(prefix="fr3-forward-calibration-") as folder:
        profiles = {}
        for name, candidate in settings.items():
            parameters, solver = solve(training[candidate.width], candidate, prior, geometry)
            profiles[name] = write_plant(Path(folder), source_xml, name, candidate.width, parameters)
            diagnostics[name] = {
                "settings": vars(candidate), "solver": solver,
                "tuning_inverse_rmse_nm": validation[candidate.width].rmse(parameters),
                "tuning_armature_kg_m2": parameters[ARMATURE].tolist(),
            }
        squared = {name: np.zeros(2) for name in profiles}
        samples = dict.fromkeys(profiles, 0)
        with ProcessPoolExecutor(max_workers=workers, initializer=setup_evaluation,
                                 initargs=(profiles, None, None)) as pool:
            for results in pool.map(score_replay, validation_paths):
                for name, (error, count) in results.items():
                    squared[name] += error
                    samples[name] += count
        for name in profiles:
            position, velocity = np.sqrt(squared[name] / samples[name])
            diagnostics[name].update(tuning_replay_q_rmse_rad=float(position),
                                     tuning_replay_dq_rmse_rad_s=float(velocity),
                                     tuning_replay_segments=samples[name] // N)
    ceiling = 1.01 * diagnostics["fixed"]["tuning_inverse_rmse_nm"]
    eligible = [name for name in settings if diagnostics[name]["tuning_inverse_rmse_nm"] <= ceiling]
    winner = min(eligible, key=lambda name: diagnostics[name]["tuning_replay_q_rmse_rad"])
    chosen = settings[winner]
    refit = training[chosen.width] + validation[chosen.width]
    parameters, solver = solve(refit, chosen, prior, geometry)
    print(f"Selected forward armature policy: {winner}", flush=True)
    return chosen, parameters, {
        "candidate_scores": diagnostics,
        "inverse_rmse_ceiling_nm": ceiling,
        "selected": winner,
        "refit_solver": solver,
        "refit_inverse_rmse_nm": refit.rmse(parameters),
    }


def check_export(pin_model, fitted_models, profiles, example_path, stride):
    time, log = read_log(example_path)
    _, q, dq, ddq, _ = measured_states(time, log, stride)
    sample = np.linspace(0, len(q) - 1, min(len(q), 60), dtype=int)
    errors = {}
    rigid = rigid_design(pin_model, q[sample], dq[sample], ddq[sample])
    for name, (width, values) in fitted_models.items():
        model, profile = load_plant(profiles[name])
        torque = inverse_dynamics(model, profile, q[sample], dq[sample], ddq[sample])
        expected = (build_design(rigid, dq[sample], ddq[sample], width) @ values).reshape(-1, N)
        errors[name] = float(np.max(np.abs(torque - expected)))
        if errors[name] > 1e-7:
            raise RuntimeError(f"{name}: exported inverse dynamics error {errors[name]:.3g} N m")
    return errors


def forward_check(data, path, time):
    if any(data.warning[int(code)].number for code in BAD_WARNINGS):
        raise RuntimeError(f"{path}: invalid MuJoCo state at {time:.3f} s")


def feedforward_torques(model, profile, q_ref, dq_ref):
    data = mujoco.MjData(model)
    outputs = smooth_friction(profile, dq_ref) + dq_ref * model.dof_damping
    for index, (q, dq) in enumerate(zip(q_ref, dq_ref)):
        data.qpos[:] = q
        data.qvel[:] = dq
        mujoco.mj_forward(model, data)
        outputs[index] += data.qfrc_bias
    return outputs


def closed_loop(model, profile, measured, reference, feedforward, path, *,
                actuator_response=None, joint_friction=None):
    data = mujoco.MjData(model)
    data.qpos[:] = measured["q"][0]
    data.qvel[:] = measured["dq"][0]
    q_ref, dq_ref = reference
    count = len(q_ref)
    signals = np.empty((count, 3, N))
    saturated = np.zeros(N, dtype=int)
    nonlinear_coefficients = np.asarray(profile["friction_coefficients"])[:, 1:]
    width = profile["friction_transition_rad_s"]
    low_speed_scale = profile["low_speed_envelope_rad_s"]
    observation_offset = np.asarray(profile["observation_offset_nm"])
    # The feedforward and feedback gains are exactly the same for all plants.
    for step in range(count):
        q, dq = data.qpos, data.qvel
        target = feedforward[step] + CONTROLLER_K * (q_ref[step] - q) + CONTROLLER_D * (dq_ref[step] - dq)
        if actuator_response is not None:
            target = actuator_response(step, q, dq, target)
        saturated += np.abs(target) > TORQUE_LIMITS_NM
        applied = np.clip(target, -TORQUE_LIMITS_NM, TORQUE_LIMITS_NM)
        signals[step] = q, dq, applied + observation_offset
        if step + 1 < count:
            if joint_friction is None:
                dq_smooth = np.tanh(dq / width)
                directional = np.where(dq >= 0, nonlinear_coefficients[:, 0], nonlinear_coefficients[:, 1])
                low_speed = np.where(dq >= 0, nonlinear_coefficients[:, 2], nonlinear_coefficients[:, 3])
                friction = dq_smooth * (directional + low_speed * np.exp(-np.square(dq / low_speed_scale)))
            else:
                friction = joint_friction(dq)
            data.qfrc_applied[:] = -friction
            data.ctrl[:] = applied
            mujoco.mj_step(model, data)
    forward_check(data, path, (count - 1) * TIMESTEP)
    if not np.isfinite(signals).all():
        raise RuntimeError(f"{path}: simulation produced nonfinite samples")
    return dict(zip(("q", "dq", "tau_J"), signals.transpose(1, 0, 2))), saturated


def open_loop_segments(model, profile, measured, path, duration_steps=50, gap_steps=200):
    """Short-horizon plant check with the same recorded torque signal for every model."""
    data = mujoco.MjData(model)
    terminal_errors = []
    # Input is the common raw apparent torque, independent of the fitted sensor offset.
    for start in range(0, len(measured["q"]) - duration_steps, gap_steps):
        stop = start + duration_steps
        mujoco.mj_resetData(model, data)
        data.qpos[:] = measured["q"][start]
        data.qvel[:] = measured["dq"][start]
        for step in range(start, stop):
            data.ctrl[:] = measured["tau_J"][step]
            data.qfrc_applied[:] = -smooth_friction(profile, data.qvel)
            mujoco.mj_step(model, data)
        forward_check(data, path, stop * TIMESTEP)
        terminal_errors.append([data.qpos - measured["q"][stop], data.qvel - measured["dq"][stop]])
    return np.asarray(terminal_errors)


def error_row(path, protocol, name, signal, error):
    squared = np.square(error)
    return [path.name, protocol, name, signal, len(error), *squared.sum(axis=0),
            float(np.sqrt(squared.mean()))]


_worker_plants = None
_worker_stride = None
_worker_visuals = None


def setup_evaluation(profile_paths, stride, visuals):
    global _worker_plants, _worker_stride, _worker_visuals
    _worker_plants = {name: load_plant(path) for name, path in profile_paths.items()}
    _worker_stride = stride
    _worker_visuals = visuals


def evaluate(job):
    path, run_forward, example = job
    time, log = read_log(path)
    sample_time, q, dq, ddq, target = measured_states(time, log, _worker_stride)
    records = []
    example_data = {"time_inverse": sample_time, "measured_inverse_tau": target}
    for name, (model, profile) in _worker_plants.items():
        prediction = inverse_dynamics(model, profile, q, dq, ddq)
        records.append(error_row(path, "inverse_dynamics", name, "tau_J", prediction - target))
        if example:
            example_data[f"{name}_inverse_tau"] = prediction
    if run_forward:
        clock = np.arange(int(time[-1] / TIMESTEP) + 1) * TIMESTEP
        measured = {signal: interpolate(time, log[signal], clock) for signal in SIGNALS}
        reference = measured["q_d"], measured["dq_d"]
        nominal_model, nominal_profile = _worker_plants["nominal"]
        feedforward = feedforward_torques(nominal_model, nominal_profile, *reference)
        example_data["time_closed_loop"] = clock
        for signal in ("q", "dq", "tau_J"):
            example_data[f"measured_closed_{signal}"] = measured[signal]
        for name, (model, profile) in _worker_plants.items():
            results, saturated = closed_loop(model, profile, measured, reference, feedforward, path)
            for signal, outcome in results.items():
                records.append(error_row(path, "closed_loop", name, signal, outcome - measured[signal]))
                if example:
                    example_data[f"{name}_closed_{signal}"] = outcome
            for signal, errors in zip(("q", "dq"), open_loop_segments(model, profile, measured, path).transpose(1, 0, 2)):
                records.append(error_row(path, "torque_replay_50ms", name, signal, errors))
            example_data[f"{name}_saturation_counts"] = saturated
        if example:
            np.savez_compressed(_worker_visuals / f"{path.stem}.npz", **example_data)
        saturation = {name: example_data[f"{name}_saturation_counts"].tolist() for name in _worker_plants}
    else:
        saturation = None
    return records, np.abs(log["tau_J_d"]).max(axis=0), saturation


def aggregate(rows):
    groups = {}
    for _, protocol, name, signal, count, *metrics in rows:
        groups.setdefault((protocol, name, signal), []).append((count, metrics[:7], metrics[-1]))
    result = {}
    for (protocol, name, signal), entries in groups.items():
        counts, squared, file_rmse = zip(*entries)
        mse = np.sum(squared, axis=0) / sum(counts)
        result.setdefault(protocol, {}).setdefault(name, {})[signal] = {
            "trajectory_count": len(entries), "sample_count": sum(counts),
            "rmse": float(np.sqrt(mse.mean())),
            "joint_rmse": np.sqrt(mse).tolist(),
            "trajectory_rmse_percentiles_10_50_90_100": np.percentile(file_rmse, [10, 50, 90, 100]).tolist(),
        }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw-root", type=Path, required=True)
    parser.add_argument("--upstream-root", type=Path, required=True)
    parser.add_argument("--source-xml", type=Path, default=Path("browser-check/public/fr3-browser.xml"))
    parser.add_argument("--previous-fit", type=Path, default=Path(
        "research/results/fr3-closed-loop-comparison/fr3_projected_physical_parameters.npz"))
    parser.add_argument("--output-dir", type=Path, default=Path("research/results/fr3-physical-real2sim"))
    parser.add_argument("--stride", type=int, default=10)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--forward-count", type=int, default=48)
    parser.add_argument("--reuse-fit", action="store_true")
    args = parser.parse_args()
    if min(args.stride, args.workers, args.forward_count) <= 0:
        parser.error("stride, workers and forward-count must be positive")
    train_paths, test_paths = (sorted((args.raw_root / group).glob("trajectory_*.csv"))
                               for group in ("train", "test"))
    if not train_paths or not test_paths:
        parser.error("raw-root must contain nonempty train and test trajectory directories")
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    source_xml = args.source_xml.resolve()
    pin_model = pin.buildModelFromMJCF(str(source_xml))
    if args.reuse_fit:
        fit_summary = json.loads((output / "fit.json").read_text())
        selected = Candidate(**fit_summary["selected"])
        alternate = Candidate(**fit_summary["other_armature"])
        forward = Candidate(**fit_summary["forward"])
        cached_files = fit_summary["splits"]["tuning_fit"] + fit_summary["splits"]["tuning_validation"]
        if sorted(cached_files) != [path.name for path in train_paths] or fit_summary["stride"] != args.stride:
            parser.error("cached fit does not match the train file list and stride")
        with np.load(output / "parameters.npz", allow_pickle=False) as saved:
            params, alternate_params, forward_params = saved["identified"], saved["other_armature"], saved["forward"]
    else:
        selected, params, alternate, alternate_params, forward, forward_params, details = fit_cohort(
            train_paths, pin_model, source_xml, args.stride, args.workers,
        )
        fit_summary = {"selected": vars(selected), "other_armature": vars(alternate),
                       "forward": vars(forward), "stride": args.stride, **details}
        save_json(output / "fit.json", fit_summary)
        np.savez_compressed(output / "parameters.npz", identified=params, other_armature=alternate_params,
                            forward=forward_params)

    models = make_baselines(source_xml, args.upstream_root, args.previous_fit)
    models.update(identified=(selected.width, params), other_armature=(alternate.width, alternate_params),
                  forward=(forward.width, forward_params))
    profile_paths = {name: write_plant(output / "models", source_xml, name, width, parameters)
                     for name, (width, parameters) in models.items()}
    export_errors = check_export(pin_model, models, profile_paths, train_paths[0], args.stride)
    print(f"Validated MuJoCo exports: {export_errors}", flush=True)
    initial_indices = np.linspace(0, len(test_paths) - 1, min(24, args.forward_count, len(test_paths)), dtype=int)
    remainder = np.setdiff1d(np.arange(len(test_paths)), initial_indices)
    additional_count = min(args.forward_count - len(initial_indices), len(remainder))
    additional_indices = remainder[np.linspace(0, len(remainder) - 1, additional_count, dtype=int)]
    forward_indices = np.sort(np.r_[initial_indices, additional_indices])
    examples = set(initial_indices[np.linspace(0, len(initial_indices) - 1, min(3, len(initial_indices)), dtype=int)])
    forward_set = set(forward_indices)
    examples_dir = output / "examples"
    examples_dir.mkdir(exist_ok=True)
    jobs = [(path, index in forward_set, index in examples) for index, path in enumerate(test_paths)]
    rows = []
    saturation = {}
    test_command_peak = np.zeros(N)
    with ProcessPoolExecutor(max_workers=args.workers, initializer=setup_evaluation,
                             initargs=(profile_paths, args.stride, examples_dir)) as pool:
        for index, (records, command_peak, clips) in enumerate(pool.map(evaluate, jobs)):
            rows.extend(records)
            test_command_peak = np.maximum(test_command_peak, command_peak)
            if clips is not None:
                saturation[test_paths[index].name] = clips
            if (index + 1) % 40 == 0 or index + 1 == len(jobs):
                print(f"Held-out trajectories {index + 1}/{len(jobs)}", flush=True)
    with (output / "per_trajectory.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["trajectory", "protocol", "model", "signal", "sample_count",
                         *[f"J{i}_sum_squared_error" for i in range(1, N + 1)], "pooled_rmse"])
        writer.writerows(rows)
    additional_names = {test_paths[index].name for index in additional_indices}
    summary = {
        "training_file_count": len(train_paths),
        "inverse_files": [path.name for path in test_paths],
        "forward_files": [test_paths[index].name for index in forward_indices],
        "additional_forward_files": [test_paths[index].name for index in additional_indices],
        "additional_forward_metrics": aggregate([row for row in rows
            if row[0] in additional_names and row[1] != "inverse_dynamics"]),
        "test_tau_J_d_abs_max_nm": test_command_peak.tolist(),
        "export_max_abs_error_nm": export_errors,
        "mujoco_version": mujoco.__version__,
        "preprocessing": {"clock_s": TIMESTEP, "savgol_window": WINDOW, "trim_samples_per_side": TRIM,
                          "fit_and_inverse_stride": args.stride},
        "forward_test": {"controller_k": CONTROLLER_K.tolist(), "controller_d": CONTROLLER_D.tolist(),
                         "limits_nm": TORQUE_LIMITS_NM.tolist(), "saturation_counts": saturation},
        "metrics": aggregate(rows),
    }
    save_json(output / "benchmark.json", summary)


if __name__ == "__main__":
    main()
