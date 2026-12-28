import fs from 'node:fs/promises';
import path from 'node:path';
import { pathToFileURL } from 'node:url';
import loadMujoco from '@mujoco/mujoco';
import baseParameterMap from './fr3-base-parameter-map.json' with { type: 'json' };
import {
  computeFr3Regressor,
  extractFr3ParameterVector,
  fitFr3BaseParameters,
  predictFr3Torque,
} from './fr3-rnea-regressor.mjs';
import { fr3FourierReferenceAt } from './fr3-fourier-excitation.mjs';

const JOINT_COUNT = 7;
const HOME = [0, 0, 0, -1.57079, 0, 1.57079, -0.7853];
export const FR3_IDENTIFICATION_SAMPLE_FREQUENCY_HZ = 500;
const SLIDING_SPEED_THRESHOLD = 0.05;

function seededGaussian(seed = 0x17a2b309) {
  let state = seed >>> 0;
  const random = () => {
    state = (Math.imul(state, 1664525) + 1013904223) >>> 0;
    return (state + 1) / 4294967297;
  };
  let spare = null;
  return () => {
    if (spare !== null) {
      const value = spare;
      spare = null;
      return value;
    }
    const radius = Math.sqrt(-2 * Math.log(Math.max(random(), 1e-12)));
    const angle = 2 * Math.PI * random();
    spare = radius * Math.sin(angle);
    return radius * Math.cos(angle);
  };
}

async function loadModel() {
  const mujoco = await loadMujoco();
  const xmlPath = path.resolve('browser-check/public/fr3-browser.xml');
  const xml = await fs.readFile(xmlPath, 'utf8');
  const vfs = new mujoco.MjVFS();
  const meshFiles = [...xml.matchAll(/<mesh\b[^>]*\bfile="([^"]+)"/g)].map((match) => match[1]);
  try {
    await Promise.all(meshFiles.map(async (file) => {
      const bytes = await fs.readFile(path.join(path.dirname(xmlPath), 'assets', file));
      vfs.addBuffer(`assets/${file}`, new Uint8Array(bytes));
    }));
    return { mujoco, model: mujoco.MjModel.from_xml_string(xml, vfs) };
  } finally {
    vfs.delete();
  }
}

function rms(values) {
  return Math.sqrt(values.reduce((sum, value) => sum + value * value, 0) / Math.max(values.length, 1));
}

function predictSelectedRow(regressorRow, selectedIndices, parameters) {
  return selectedIndices.reduce((sum, column, index) => sum + regressorRow[column] * parameters[index], 0);
}

export async function identifyFr3BaseParameters({
  torqueNoiseStdNm = 0,
  durationSeconds = 20,
  sampleFrequencyHz = FR3_IDENTIFICATION_SAMPLE_FREQUENCY_HZ,
} = {}) {
  if (!Number.isFinite(torqueNoiseStdNm) || torqueNoiseStdNm < 0) {
    throw new Error('torqueNoiseStdNm must be a finite non-negative number');
  }
  if (!Number.isFinite(durationSeconds) || durationSeconds <= 0) {
    throw new Error('durationSeconds must be a finite positive number');
  }
  const { mujoco, model } = await loadModel();
  const data = new mujoco.MjData(model);
  const joints = Array.from({ length: JOINT_COUNT }, (_, joint) => model.jnt(`fr3_joint${joint + 1}`));
  const actuators = Array.from({ length: JOINT_COUNT }, (_, joint) => model.actuator(`fr3_joint${joint + 1}`));
  const sampleEverySteps = Math.round(1 / (sampleFrequencyHz * model.opt.timestep));
  if (!Number.isFinite(sampleFrequencyHz) || sampleFrequencyHz <= 0
    || sampleEverySteps < 1
    || Math.abs(sampleFrequencyHz * model.opt.timestep * sampleEverySteps - 1) > 1e-9) {
    throw new Error(`Sample frequency ${sampleFrequencyHz} Hz must divide the MuJoCo step ${model.opt.timestep} s`);
  }

  mujoco.mj_resetDataKeyframe(model, data, model.key('home').id);
  actuators.forEach((actuator, joint) => { data.ctrl[actuator.id] = HOME[joint]; });
  const splitTimeSeconds = durationSeconds * 0.7;
  const standardTruth = extractFr3ParameterVector(model);
  const allRows = [];
  const randomNoise = seededGaussian();

  for (let step = 0; step < Math.round(durationSeconds / model.opt.timestep); step += 1) {
    const reference = fr3FourierReferenceAt(data.time, HOME);
    actuators.forEach((actuator, joint) => { data.ctrl[actuator.id] = reference.q[joint]; });
    mujoco.mj_forward(model, data);

    if (step % sampleEverySteps === 0) {
      const { matrix, labels } = computeFr3Regressor(model, data);
      const trueTorque = predictFr3Torque(matrix, standardTruth);
      const sampleRegressor = [];
      const sampleTorque = [];
      const sampleTrueTorque = [];
      for (let joint = 0; joint < JOINT_COUNT; joint += 1) {
        const dof = joints[joint].dofadr;
        if (Math.abs(data.qvel[dof]) < SLIDING_SPEED_THRESHOLD) continue;
        const actuatorTorque = data.qfrc_actuator[dof];
        const noisyTorque = actuatorTorque + torqueNoiseStdNm * randomNoise();
        if (!Number.isFinite(actuatorTorque) || !Number.isFinite(noisyTorque)) {
          throw new Error(`Non-finite actuator torque at t=${data.time.toFixed(3)} s, joint ${joint + 1}, dof ${dof}`);
        }
        sampleRegressor.push(matrix[joint]);
        sampleTorque.push(noisyTorque);
        sampleTrueTorque.push(trueTorque[joint]);
      }
      if (sampleRegressor.length) {
        allRows.push({
          sampleIndex: step,
          timeSeconds: data.time,
          regressor: sampleRegressor,
          labels,
          trueTorque: sampleTrueTorque,
          measuredTorque: sampleTorque,
        });
      }
    }
    mujoco.mj_step(model, data);
  }

  const training = allRows.filter((sample) => sample.timeSeconds < splitTimeSeconds);
  const validation = allRows.filter((sample) => sample.timeSeconds >= splitTimeSeconds);
  const identified = fitFr3BaseParameters(training.map((sample) => ({
    ...sample,
    torque: sample.measuredTorque,
  })), { selectedIndices: baseParameterMap.selectedColumns });
  const reference = fitFr3BaseParameters(training.map((sample) => ({
    ...sample,
    torque: sample.trueTorque,
  })), { selectedIndices: baseParameterMap.selectedColumns });
  if (identified.rank !== reference.rank
    || identified.selectedIndices.some((column, index) => column !== reference.selectedIndices[index])) {
    throw new Error('Noisy and noiseless data selected different base-parameter columns');
  }

  const table = identified.labels.map((label, index) => {
    const noiseFreeBaseCoefficient = reference.selectedParameters[index];
    const estimatedBaseCoefficient = identified.selectedParameters[index];
    const modelBaseCoefficient = baseParameterMap.baseParameters[index].terms.reduce(
      (sum, term) => sum + term.coefficient * standardTruth[term.standardColumn], 0,
    );
    return {
      index: index + 1,
      basisColumnSource: { body: label.bodyName, parameter: label.parameter, kind: label.kind },
      standardParameterCombination: baseParameterMap.baseParameters[index].terms.map((term) => ({
        ...term,
        standardParameter: allRows[0].labels[term.standardColumn],
      })),
      modelBaseCoefficient,
      estimatedBaseCoefficient,
      noiseFreeBaseCoefficient,
      absoluteDifferenceFromNoiseFreeFit: Math.abs(estimatedBaseCoefficient - noiseFreeBaseCoefficient),
    };
  });
  const residualsFor = (samples, parameters, torqueKey) => samples.flatMap((sample) => sample.regressor.map(
    (row, joint) => predictSelectedRow(row, identified.selectedIndices, parameters) - sample[torqueKey][joint],
  ));
  const trainingResiduals = residualsFor(training, identified.selectedParameters, 'measuredTorque');
  const validationResiduals = residualsFor(validation, identified.selectedParameters, 'measuredTorque');
  const cleanValidationResiduals = residualsFor(validation, reference.selectedParameters, 'trueTorque');
  const jointRowCount = (rows) => rows.reduce((total, sample) => total + sample.regressor.length, 0);

  return {
    method: 'ordinary least squares solved by Householder QR after rank-revealing column selection',
    control: 'MuJoCo position servo tracking the optimized Fourier position reference',
    trajectory: { durationSeconds, sampleFrequencyHz, sampleIntervalSeconds: sampleEverySteps * model.opt.timestep },
    data: {
      standardParameterCount: identified.standardParameterCount,
      baseParameterCount: identified.rank,
      trainingJointSamples: jointRowCount(training),
      validationJointSamples: jointRowCount(validation),
      splitTimeSeconds,
      slidingSpeedThresholdRadPerSec: SLIDING_SPEED_THRESHOLD,
      addedTorqueNoiseStdNm: torqueNoiseStdNm,
      torqueNoiseModel: 'independent deterministic Gaussian noise added to measured generalized actuator torque only',
    },
    conditionEstimate: identified.conditionEstimate,
    trainingRmsNm: rms(trainingResiduals),
    validationRmsNm: rms(validationResiduals),
    noiselessReferenceValidationRmsNm: rms(cleanValidationResiduals),
    parameters: table,
  };
}

if (process.argv[1] && import.meta.url === pathToFileURL(path.resolve(process.argv[1])).href) {
  const noiseIndex = process.argv.indexOf('--torque-noise-std-nm');
  const torqueNoiseStdNm = noiseIndex >= 0 ? Number(process.argv[noiseIndex + 1]) : 0;
  const durationIndex = process.argv.indexOf('--duration-seconds');
  const durationSeconds = durationIndex >= 0 ? Number(process.argv[durationIndex + 1]) : 20;
  const frequencyIndex = process.argv.indexOf('--sample-frequency-hz');
  const sampleFrequencyHz = frequencyIndex >= 0 ? Number(process.argv[frequencyIndex + 1]) : FR3_IDENTIFICATION_SAMPLE_FREQUENCY_HZ;
  const result = await identifyFr3BaseParameters({ torqueNoiseStdNm, durationSeconds, sampleFrequencyHz });
  process.stdout.write(`${JSON.stringify(result, null, 2)}\n`);
}
