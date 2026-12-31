#!/usr/bin/env python3
"""Build and check a bare FR3 MuJoCo baseline using FrankaTwin joint parameters."""

from __future__ import annotations

from collections import deque
import json
from os.path import relpath
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "browser-check/public/fr3-browser.xml"
OUTPUT = ROOT / "research/results/fr3-frankatwin-bare"
MODEL_PATH = OUTPUT / "fr3_frankatwin_bare.xml"
TIMESTEP = 0.001
DELAY_STEPS = 3

# J1–J7 in the published "Fitted parameters" table, using its displayed precision.
# https://tsrobcvai.github.io/frankatwin/sysid.html#which-trajectories-to-fit-on
ARMATURE = np.array([0.425, 0.281, 0.185, 0.189, 0.182, 0.159, 0.106])
_friction = json.loads((ROOT / "simulator/friction-config.json").read_text())
STATIC = np.array(_friction["Fs"])
DYNAMIC = np.array(_friction["Fc"])
VISCOUS = np.array(_friction["B"])
JOINTS = tuple(f"fr3_joint{i}" for i in range(1, 8))
FRICTION_CONSTRAINT = mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF


def build_model():
    tree = ET.parse(SOURCE)
    root = tree.getroot()
    root.set("model", "fr3_frankatwin_bare")
    root.insert(0, ET.Comment(" For breakaway friction and command delay, use experiments/fr3_frankatwin_bare.py. "))
    root.find("compiler").set("meshdir", relpath(SOURCE.parent / "assets", OUTPUT))
    root.find("option").set("timestep", str(TIMESTEP))
    defaults = root.find("default/default")
    defaults.remove(defaults.find("position"))
    for name, inertia, damping, friction in zip(JOINTS, ARMATURE, VISCOUS, DYNAMIC):
        joint = root.find(f".//joint[@name='{name}']")
        joint.attrib.update(armature=str(inertia), damping=str(damping), frictionloss=str(friction))
        # The dry friction constraint damps its velocity on the 1 ms step scale.
        joint.attrib.update(solreffriction="0 -1000", solimpfriction="0.9999 0.9999 0.001")
        actuator = root.find(f"actuator/position[@name='{name}']")
        limits = actuator.get("forcerange")
        actuator.tag = "motor"
        actuator.attrib.clear()
        actuator.attrib.update(name=name, joint=name, gear="1", ctrllimited="true", ctrlrange=limits)
    root.find("keyframe/key[@name='home']").set("ctrl", "0 0 0 0 0 0 0")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    ET.indent(tree, space="  ")
    MODEL_PATH.write_text(ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")


def dry_torque(model, data):
    """Return only the solver's joint friction forces, even if other constraints are active."""
    active = data.efc_type[:data.nefc] == FRICTION_CONSTRAINT
    dofs = data.efc_id[:data.nefc][active]
    return np.bincount(dofs, weights=data.efc_force[:data.nefc][active], minlength=model.nv)


class FrankaTwinBare:
    """Apply one seven-axis torque command per millisecond from the home state."""

    def __init__(self, path=MODEL_PATH):
        self.model = mujoco.MjModel.from_xml_path(str(path))
        self.sliding_friction = self.model.dof_frictionloss.copy()
        self.data = mujoco.MjData(self.model)
        self.reset()

    def reset(self):
        mujoco.mj_resetDataKeyframe(self.model, self.data, self.model.key("home").id)
        self.delay = deque(np.zeros(7) for _ in range(DELAY_STEPS))
        self.model.dof_frictionloss[:] = self.sliding_friction
        mujoco.mj_forward(self.model, self.data)

    def forward(self):
        """Use the static limit until the solver reaches that joint's friction bound."""
        sticking = np.ones(7, dtype=bool)
        while True:
            self.model.dof_frictionloss[:] = np.where(sticking, STATIC, self.sliding_friction)
            mujoco.mj_forward(self.model, self.data)
            release = sticking & (np.abs(dry_torque(self.model, self.data)) >= STATIC - 1e-6)
            if not release.any():
                return
            sticking[release] = False

    def step(self, torque):
        torque = np.asarray(torque, dtype=float)
        if torque.shape != (7,) or not np.isfinite(torque).all():
            raise ValueError("Expected seven finite joint torques in N·m")
        self.delay.append(torque.copy())
        self.data.ctrl[:] = self.delay.popleft()
        self.forward()
        mujoco.mj_step(self.model, self.data)


def mass_matrix(model, data):
    columns = []
    for unit in np.eye(model.nv):
        column = np.empty(model.nv)
        mujoco.mj_mulM(model, data, column, unit)
        columns.append(column)
    return np.column_stack(columns)


def check_gravity(plant):
    model, data = plant.model, plant.data
    torques, errors = [], []
    home = model.key("home").qpos
    offsets = ([0] * 7, [0.2, -0.4, 0.3, -0.3, 0.2, 0.5, -0.3],
               [-0.3, 0.6, -0.2, 0.4, -0.1, -0.4, 0.2])
    for offset in offsets:
        plant.reset()
        data.qpos[:] = home + offset
        mujoco.mj_forward(model, data)
        expected = np.zeros(model.nv)
        jacobian = np.empty((3, model.nv))
        for body in range(1, model.nbody):
            mujoco.mj_jacBodyCom(model, data, jacobian, None, body)
            expected -= jacobian.T @ (model.body_mass[body] * model.opt.gravity)
        np.testing.assert_allclose(data.qfrc_bias, expected, atol=1e-11, rtol=0)
        torques.append(data.qfrc_bias.tolist())
        errors.append(float(np.max(np.abs(data.qfrc_bias - expected))))
    return {"pose_count": len(offsets), "gravity_torque_nm": torques, "max_abs_error_nm": max(errors)}


def check_inertia(plant):
    plant.reset()
    model, data = plant.model, plant.data
    reference = mujoco.MjModel.from_xml_path(str(SOURCE))
    reference.dof_armature[:] = 0
    reference_data = mujoco.MjData(reference)
    mujoco.mj_setConst(reference, reference_data)
    reference_data.qpos[:] = data.qpos
    mujoco.mj_forward(reference, reference_data)
    full = mass_matrix(model, data)
    delta = full - mass_matrix(reference, reference_data)
    np.testing.assert_allclose(delta, np.diag(ARMATURE), atol=1e-12, rtol=0)

    data.qvel[:] = 0.3
    plant.forward()
    assert data.nefc == 7 and data.ncon == 0
    initial_acceleration = data.qacc.copy()
    torque = np.array([0.8, -0.7, 0.6, -0.5, 0.4, -0.3, 0.2])
    data.ctrl[:] = torque
    plant.forward()
    expected = np.linalg.solve(full, torque)
    acceleration = data.qacc - initial_acceleration
    np.testing.assert_allclose(data.qfrc_actuator, torque, atol=1e-12, rtol=0)
    np.testing.assert_allclose(acceleration, expected, atol=1e-9, rtol=0)
    return {"max_armature_matrix_error_kg_m2": float(np.max(np.abs(delta - np.diag(ARMATURE)))),
            "max_acceleration_error_rad_s2": float(np.max(np.abs(acceleration - expected)))}


def check_friction(plant):
    model, data = plant.model, plant.data
    sliding_errors = []
    for speed in (-0.3, -0.15, 0.15, 0.3):
        plant.reset()
        data.qvel[:] = speed
        plant.forward()
        dry = dry_torque(model, data)
        expected = -np.sign(speed) * DYNAMIC - VISCOUS * speed
        np.testing.assert_array_equal(model.dof_frictionloss, DYNAMIC)
        actual = dry + data.qfrc_passive
        np.testing.assert_allclose(actual, expected, atol=1e-12, rtol=0)
        assert np.all(actual * data.qvel < 0)
        sliding_errors.append(float(np.max(np.abs(actual - expected))))

    plant.reset()
    home = data.qpos.copy()
    data.qfrc_applied[:] = data.qfrc_bias
    peak_speed = 0.0
    for _ in range(60):
        plant.step(0.6 * STATIC)
        peak_speed = max(peak_speed, float(np.max(np.abs(data.qvel))))
    drift = float(np.max(np.abs(data.qpos - home)))
    assert peak_speed < 1e-5 and drift < 1e-6
    np.testing.assert_array_equal(model.dof_frictionloss, STATIC)

    for joint in range(model.nv):
        plant.reset()
        data.qfrc_applied[:] = data.qfrc_bias
        data.ctrl[joint] = 1.5 * STATIC[joint]
        plant.forward()
        assert data.qacc[joint] > 0 and model.dof_frictionloss[joint] == DYNAMIC[joint]
        np.testing.assert_allclose(dry_torque(model, data)[joint], -DYNAMIC[joint], atol=1e-12, rtol=0)
    return {"sliding_speeds_rad_s": [-0.3, -0.15, 0.15, 0.3],
            "max_sliding_torque_error_nm": max(sliding_errors), "static_steps": 60,
            "subthreshold_peak_speed_rad_s": peak_speed, "subthreshold_max_drift_rad": drift,
            "breakaway_axes": model.nv}


def check_delay(plant):
    plant.reset()
    command = np.arange(1, 8, dtype=float) / 4
    for tick in range(DELAY_STEPS + 1):
        plant.step(command)
        expected = command if tick == DELAY_STEPS else np.zeros(7)
        np.testing.assert_allclose(plant.data.qfrc_actuator, expected, atol=1e-12, rtol=0)
    plant.reset()
    plant.step(np.zeros(7))
    np.testing.assert_array_equal(plant.data.qfrc_actuator, 0)
    return {"first_nonzero_output_step_zero_based": DELAY_STEPS, "lag_ms": DELAY_STEPS * TIMESTEP * 1000}


def check_rollout(plant):
    plant.reset()
    model, data = plant.model, plant.data
    home = data.qpos.copy()
    amplitude = np.array([0.08, -0.06, 0.08, -0.06, 0.07, -0.07, 0.06])
    peak_displacement = np.zeros(7)
    for index in range(2000):
        target = home + amplitude * np.sin(2 * np.pi * 0.75 * index * TIMESTEP)
        plant.step(data.qfrc_bias + 100 * (target - data.qpos) - 14 * data.qvel)
        assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all() and data.ncon == 0
        assert np.all((model.jnt_range[:, 0] < data.qpos) & (data.qpos < model.jnt_range[:, 1]))
        peak_displacement = np.maximum(peak_displacement, np.abs(data.qpos - home))
    assert np.all(peak_displacement > 0.01)
    np.testing.assert_allclose(data.time, 2.0, atol=1e-12, rtol=0)
    return {"duration_s": 2, "peak_joint_displacement_rad": peak_displacement.tolist()}


def main():
    build_model()
    plant = FrankaTwinBare()
    model = plant.model
    assert (model.nq, model.nv, model.nu) == (7, 7, 7)
    assert model.opt.timestep == TIMESTEP
    np.testing.assert_array_equal(model.dof_armature, ARMATURE)
    np.testing.assert_array_equal(model.dof_damping, VISCOUS)
    result = {
        "model": MODEL_PATH.name,
        "configuration": "RoboArm bare FR3 with FrankaTwin joint parameter priors, no hand or payload",
        "parameter_source": "https://tsrobcvai.github.io/frankatwin/sysid.html#which-trajectories-to-fit-on",
        "source_robot_configuration": "FR3 with Franka Hand, fitted in IsaacLab/PhysX",
        "dry_friction_implementation": "MuJoCo friction limits switched at static saturation in the Python stepper",
        "timestep_s": model.opt.timestep,
        "armature_kg_m2": ARMATURE.tolist(), "static_friction_nm": STATIC.tolist(),
        "dynamic_friction_nm": DYNAMIC.tolist(), "viscous_friction_nm_s_per_rad": VISCOUS.tolist(),
        "gravity": check_gravity(plant), "inertia": check_inertia(plant),
        "friction": check_friction(plant), "command_delay": check_delay(plant), "rollout": check_rollout(plant),
    }
    serialized = json.dumps(result, indent=2, allow_nan=False)
    (OUTPUT / "verification.json").write_text(serialized + "\n", encoding="utf-8")
    print(serialized)


if __name__ == "__main__":
    main()
