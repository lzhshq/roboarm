import fs from 'node:fs/promises';
import path from 'node:path';
import { pathToFileURL } from 'node:url';
import loadMujoco from '@mujoco/mujoco';
import baseParameterMap from './fr3-base-parameter-map.json' with { type: 'json' };
import { computeFr3Regressor, extractFr3ParameterVector, fitFr3BaseParameters, predictFr3Torque } from './fr3-rnea-regressor.mjs';
import { FR3_FOURIER_BASE_FREQUENCY_RAD_PER_SEC, FR3_FOURIER_COEFFICIENTS, fr3FourierReferenceAt } from './fr3-fourier-excitation.mjs';

export const FR3_JOINT_NAMES = Array.from({ length: 7 }, (_, i) => `fr3_joint${i + 1}`);
export const FR3_TORQUE_LIMITS_NM = [87, 87, 87, 87, 12, 12, 12];

const KP = [4000, 4000, 3200, 3200, 1120, 1120, 720];
const KD = [120, 120, 100, 100, 48, 48, 36];

export function replacePositionActuatorsWithMotors(xml) {
  let replacements = 0;
  const motorXml = xml.replace(
    /<position class="fr3" name="(fr3_joint\d+)" joint="\1" kp="\d+" kv="\d+" forcerange="(-?\d+) (-?\d+)"\/>/g,
    (_, name, lower, upper) => {
      replacements += 1;
      return `<motor class="fr3" name="${name}" joint="${name}" gear="1" ctrllimited="true" ctrlrange="${lower} ${upper}" forcelimited="true" forcerange="${lower} ${upper}"/>`;
    },
  );
  if (replacements !== FR3_JOINT_NAMES.length) {
    throw new Error(`Expected 7 FR3 position actuators, converted ${replacements}`);
  }
  // Preserve the model's viscous damping and Coulomb frictionloss as the plant truth.
  return motorXml;
}

async function createMotorModel(mujoco, xmlPath) {
  const xml = await fs.readFile(xmlPath, 'utf8');
  const vfs = new mujoco.MjVFS();
  const assetDirectory = path.join(path.dirname(xmlPath), 'assets');
  const meshFiles = [...xml.matchAll(/<mesh\b[^>]*\bfile="([^"]+)"/g)].map((match) => match[1]);
  try {
    await Promise.all(meshFiles.map(async (file) => {
      const bytes = await fs.readFile(path.join(assetDirectory, file));
      vfs.addBuffer(`assets/${file}`, new Uint8Array(bytes));
    }));
    return mujoco.MjModel.from_xml_string(replacePositionActuatorsWithMotors(xml), vfs);
  } finally {
    vfs.delete();
  }
}

function rootMeanSquare(sumSquares, count) {
  return Math.sqrt(sumSquares / count);
}

export async function runFr3TorqueBaseline({
  xmlPath = path.resolve('browser-check/public/fr3-browser.xml'),
  durationSeconds = 6,
} = {}) {
  const mujoco = await loadMujoco();
  const model = await createMotorModel(mujoco, xmlPath);
  const data = new mujoco.MjData(model);
  if (model.njnt !== 7 || model.nu !== 7 || model.nq !== 7 || model.nv !== 7) {
    throw new Error(`Unexpected FR3 dimensions njnt=${model.njnt}, nu=${model.nu}, nq=${model.nq}, nv=${model.nv}`);
  }

  const jointIds = FR3_JOINT_NAMES.map((name) => model.jnt(name));
  const qposAddresses = jointIds.map((joint) => joint.qposadr);
  const dofAddresses = jointIds.map((joint) => joint.dofadr);
  const actuatorIds = FR3_JOINT_NAMES.map((name) => model.actuator(name).id);
  const homeKey = model.key('home');
  const home = Float64Array.from(homeKey.qpos);

  // Static check: inverse dynamics gives the motor torques needed to hold home.
  mujoco.mj_resetDataKeyframe(model, data, homeKey.id);
  data.ctrl.fill(0);
  mujoco.mj_forward(model, data);
  data.qacc.fill(0);
  mujoco.mj_inverse(model, data);
  const gravityHoldTorqueNm = dofAddresses.map((address) => data.qfrc_inverse[address]);
  const overLimit = gravityHoldTorqueNm.some((torque, i) => Math.abs(torque) > FR3_TORQUE_LIMITS_NM[i]);
  if (overLimit) throw new Error('The home gravity-hold torque exceeds an FR3 actuator limit');
  actuatorIds.forEach((actuatorId, i) => { data.ctrl[actuatorId] = gravityHoldTorqueNm[i]; });
  mujoco.mj_forward(model, data);
  const staticHoldMaxAccelerationRadPerSec2 = Math.max(...dofAddresses.map((address) => Math.abs(data.qacc[address])));

  // Dynamic check: inverse-dynamics feedforward plus joint PD tracking.
  mujoco.mj_resetDataKeyframe(model, data, homeKey.id);
  data.ctrl.fill(0);
  mujoco.mj_forward(model, data);
  const stepCount = Math.round(durationSeconds / model.opt.timestep);
  const trackingSquared = Array(7).fill(0);
  const trackingMaxAbsRad = Array(7).fill(0);
  const torquePeakAbsNm = Array(7).fill(0);
  let saturatedJointSteps = 0;
  let anyContactSteps = 0;
  let inverseResidualSquared = 0;
  let inverseResidualMaxAbsNm = 0;
  let inverseConsistencyJointSamples = 0;
  let actuatorMappingMaxAbsNm = 0;
  const identificationSamples = [];

  for (let step = 0; step < stepCount; step += 1) {
    const reference = fr3FourierReferenceAt(data.time, home);
    mujoco.mj_forward(model, data);

    // RNEA reference torque at the actual q and qdot for the desired qdd.
    data.qacc.set(reference.qdd);
    mujoco.mj_inverse(model, data);
    const feedforward = dofAddresses.map((address) => data.qfrc_inverse[address]);
    for (let i = 0; i < 7; i += 1) {
      const qpos = data.qpos[qposAddresses[i]];
      const qvel = data.qvel[dofAddresses[i]];
      const rawTorque = feedforward[i]
        + KP[i] * (reference.q[i] - qpos)
        + KD[i] * (reference.qd[i] - qvel);
      const limitedTorque = Math.max(-FR3_TORQUE_LIMITS_NM[i], Math.min(FR3_TORQUE_LIMITS_NM[i], rawTorque));
      if (limitedTorque !== rawTorque) saturatedJointSteps += 1;
      data.ctrl[actuatorIds[i]] = limitedTorque;
    }

    // Recompute at the current state, then log actual motor torque and acceleration.
    mujoco.mj_forward(model, data);
    const measuredJointTorqueNm = dofAddresses.map((address) => data.qfrc_actuator[address]);
    const actuatorForce = actuatorIds.map((actuatorId) => data.actuator_force[actuatorId]);
    const actualAcceleration = dofAddresses.map((address) => data.qacc[address]);
    data.qacc.set(actualAcceleration);
    mujoco.mj_inverse(model, data);

    if (step % 10 === 0) {
      const { matrix, labels } = computeFr3Regressor(model, data);
      // Coulomb friction is a sliding-friction model. MuJoCo permits any
      // static-friction reaction at zero velocity, so omit those rows.
      for (let joint = 0; joint < 7; joint += 1) {
        if (Math.abs(data.qvel[dofAddresses[joint]]) < 5e-2) continue;
        identificationSamples.push({
          regressor: [matrix[joint]],
          labels,
          torque: [measuredJointTorqueNm[joint]],
        });
      }
    }

    for (let i = 0; i < 7; i += 1) {
      const positionError = data.qpos[qposAddresses[i]] - reference.q[i];
      trackingSquared[i] += positionError ** 2;
      trackingMaxAbsRad[i] = Math.max(trackingMaxAbsRad[i], Math.abs(positionError));
      torquePeakAbsNm[i] = Math.max(torquePeakAbsNm[i], Math.abs(measuredJointTorqueNm[i]));
      if (Math.abs(data.qvel[dofAddresses[i]]) >= 5e-2) {
        const inverseResidual = data.qfrc_inverse[dofAddresses[i]] - measuredJointTorqueNm[i];
        inverseResidualSquared += inverseResidual ** 2;
        inverseResidualMaxAbsNm = Math.max(inverseResidualMaxAbsNm, Math.abs(inverseResidual));
        inverseConsistencyJointSamples += 1;
      }
      actuatorMappingMaxAbsNm = Math.max(actuatorMappingMaxAbsNm, Math.abs(actuatorForce[i] - measuredJointTorqueNm[i]));
    }
    if (data.ncon > 0) anyContactSteps += 1;
    mujoco.mj_step(model, data);
  }

  const sampleCount = stepCount * 7;
  const identification = fitFr3BaseParameters(identificationSamples, { selectedIndices: baseParameterMap.selectedColumns });
  const modelParameters = extractFr3ParameterVector(model);
  const modelRegressionResiduals = identificationSamples.flatMap((sample) => predictFr3Torque(sample.regressor, modelParameters)
    .map((predicted, row) => predicted - sample.torque[row]));
  const modelRegressionRmsNm = rootMeanSquare(
    modelRegressionResiduals.reduce((sum, value) => sum + value ** 2, 0),
    modelRegressionResiduals.length,
  );
  return {
    model: { njnt: model.njnt, nu: model.nu, nq: model.nq, nv: model.nv, timestepSeconds: model.opt.timestep },
    configuration: {
      durationSeconds: stepCount * model.opt.timestep,
      samples: stepCount,
      controlLaw: 'tau = tau_inverse_desired_acceleration + Kp(qd-q) + Kd(qdotd-qdot)',
      torqueLimitsNm: FR3_TORQUE_LIMITS_NM,
      fourierBaseFrequencyRadPerSec: FR3_FOURIER_BASE_FREQUENCY_RAD_PER_SEC,
      harmonicCount: FR3_FOURIER_COEFFICIENTS.a[0].length,
      frictionModel: 'tau_f = f_v*qdot + f_c*sign(qdot), represented by MuJoCo damping and frictionloss',
      viscousFriction: FR3_JOINT_NAMES.map((name) => model.dof_damping[model.jnt(name).dofadr]),
      coulombFriction: FR3_JOINT_NAMES.map((name) => model.dof_frictionloss[model.jnt(name).dofadr]),
    },
    staticHold: {
      torqueNm: gravityHoldTorqueNm,
      maxAccelerationRadPerSec2: staticHoldMaxAccelerationRadPerSec2,
    },
    tracking: {
      rmsErrorDegPerJoint: trackingSquared.map((sum) => rootMeanSquare(sum, stepCount) * 180 / Math.PI),
      maxAbsErrorDegPerJoint: trackingMaxAbsRad.map((value) => value * 180 / Math.PI),
      saturatedJointSteps,
      contactSteps: anyContactSteps,
    },
    torque: {
      peakAbsNmPerJoint: torquePeakAbsNm,
      actuatorForceToJointForceMaxAbsDifferenceNm: actuatorMappingMaxAbsNm,
    },
    inverseConsistency: {
      slidingJointSamples: inverseConsistencyJointSamples,
      rmsDifferenceNm: rootMeanSquare(inverseResidualSquared, inverseConsistencyJointSamples),
      maxAbsDifferenceNm: inverseResidualMaxAbsNm,
    },
    identification: {
      samples: identificationSamples.length,
      standardParameterCount: identification.standardParameterCount,
      baseParameterCount: identification.rank,
      conditionEstimate: identification.conditionEstimate,
      trainingRmsNm: identification.trainingRmsNm,
      knownModelRegressionRmsNm: modelRegressionRmsNm,
      knownModelRegressionMaxAbsNm: Math.max(...modelRegressionResiduals.map(Math.abs)),
      baseParameters: identification.labels.map((label, index) => ({
        label: `${label.bodyName}.${label.parameter}`,
        value: identification.selectedParameters[index],
      })),
    },
  };
}

if (process.argv[1] && import.meta.url === pathToFileURL(path.resolve(process.argv[1])).href) {
  const result = await runFr3TorqueBaseline();
  process.stdout.write(`${JSON.stringify(result, null, 2)}\n`);
}
