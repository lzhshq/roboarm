import fs from 'node:fs/promises';
import path from 'node:path';
import { spawnSync } from 'node:child_process';
import { pathToFileURL } from 'node:url';
import loadMujoco from '@mujoco/mujoco';
import baseParameterMap from './fr3-base-parameter-map.json' with { type: 'json' };
import {
  computeFr3Regressor,
  extractFr3ParameterVector,
  fitFr3BaseParameters,
  predictFr3Torque,
} from './fr3-rnea-regressor.mjs';
import {
  FR3_FOURIER_BASE_FREQUENCY_RAD_PER_SEC,
  FR3_FOURIER_COEFFICIENTS,
  fr3FourierReferenceAt,
} from './fr3-fourier-excitation.mjs';
import { FR3_TORQUE_LIMITS_NM, replacePositionActuatorsWithMotors } from './fr3-torque-baseline.mjs';

const FR3_SAFE_POSITION_MIN = [-2.3476, -1.5454, -2.4937, -2.7714, -2.5100, 0.7773, -2.7045];
const FR3_SAFE_POSITION_MAX = [2.3476, 1.5454, 2.4937, -0.4226, 2.5100, 4.2841, 2.7045];
const FR3_SAFE_VELOCITY_MAX = [2, 1, 1.5, 1.25, 3, 1.5, 3];
const FR3_VELOCITY_OFFSET = [0.6599, 0.2517, 0.2, 0.3533, 0.5757, 0.4878, 0.4628];
const FR3_DECELERATION = [6, 2.585, 3.5, 4, 17, 5.5, 17];
const FR3_ACCELERATION_MAX = 10;
const FR3_JERK_MAX = 5000;

function seededRandom(seed = 0x6d2b79f5) {
  let state = seed >>> 0;
  return () => {
    state += 0x6d2b79f5;
    let value = state;
    value = Math.imul(value ^ (value >>> 15), value | 1);
    value ^= value + Math.imul(value ^ (value >>> 7), value | 61);
    return ((value ^ (value >>> 14)) >>> 0) / 4294967296;
  };
}

function gaussian(random) {
  return Math.sqrt(-2 * Math.log(Math.max(random(), 1e-12))) * Math.cos(2 * Math.PI * random());
}

function flattenCoefficients(coefficients) {
  return [
    ...coefficients.a.flat(),
    ...coefficients.b.flat(),
  ];
}

function unflattenCoefficients(values) {
  return {
    a: Array.from({ length: 7 }, (_, joint) => values.slice(joint * 5, joint * 5 + 5)),
    b: Array.from({ length: 7 }, (_, joint) => values.slice(35 + joint * 5, 35 + joint * 5 + 5)),
  };
}

function projectEndpointRest(coefficients) {
  const projected = { a: coefficients.a.map((row) => row.slice()), b: coefficients.b.map((row) => row.slice()) };
  for (let joint = 0; joint < 7; joint += 1) {
    const meanA = projected.a[joint].reduce((sum, value) => sum + value, 0) / 5;
    projected.a[joint] = projected.a[joint].map((value) => value - meanA);
    const weightedB = projected.b[joint].reduce((sum, value, index) => sum + (index + 1) * value, 0);
    const weightNorm = 1 + 4 + 9 + 16 + 25;
    projected.b[joint] = projected.b[joint].map((value, index) => value - weightedB * (index + 1) / weightNorm);
  }
  return projected;
}

function trajectoryAt(timeSeconds, home, baseFrequency, coefficients) {
  const q = new Float64Array(7);
  const qd = new Float64Array(7);
  const qdd = new Float64Array(7);
  const qddd = new Float64Array(7);
  for (let joint = 0; joint < 7; joint += 1) {
    q[joint] = home[joint];
    for (let harmonicIndex = 0; harmonicIndex < 5; harmonicIndex += 1) {
      const harmonic = harmonicIndex + 1;
      const omega = baseFrequency * harmonic;
      const a = coefficients.a[joint][harmonicIndex];
      const b = coefficients.b[joint][harmonicIndex];
      const phase = omega * timeSeconds;
      q[joint] += a / omega * Math.sin(phase) + b / omega * (1 - Math.cos(phase));
      qd[joint] += a * Math.cos(phase) + b * Math.sin(phase);
      qdd[joint] += omega * (b * Math.cos(phase) - a * Math.sin(phase));
      qddd[joint] -= omega * omega * (a * Math.cos(phase) + b * Math.sin(phase));
    }
  }
  return { q, qd, qdd, qddd };
}

function normalizedConditionNumber(rows, selectedIndices) {
  const columnNorms = selectedIndices.map((column) => Math.sqrt(
    rows.reduce((sum, row) => sum + row[column] * row[column], 0),
  ));
  if (columnNorms.some((norm) => !Number.isFinite(norm) || norm < 1e-14)) {
    return Infinity;
  }
  const size = selectedIndices.length;
  const gram = Array.from({ length: size }, () => Array(size).fill(0));
  for (const row of rows) {
    for (let left = 0; left < size; left += 1) {
      const leftValue = row[selectedIndices[left]] / columnNorms[left];
      for (let right = left; right < size; right += 1) {
        gram[left][right] += leftValue * row[selectedIndices[right]] / columnNorms[right];
      }
    }
  }
  for (let left = 0; left < size; left += 1) {
    for (let right = left + 1; right < size; right += 1) gram[right][left] = gram[left][right];
  }
  const result = spawnSync('python3', ['-c', [
    'import json,sys,numpy as np',
    'e=np.linalg.eigvalsh(np.asarray(json.load(sys.stdin),dtype=float))',
    'print(json.dumps([float(e[0]),float(e[-1])]))',
  ].join(';')], { input: JSON.stringify(gram), encoding: 'utf8' });
  if (result.status !== 0) throw new Error(`NumPy eigensolver failed: ${result.stderr}`);
  const [minimumEigenvalue, maximumEigenvalue] = JSON.parse(result.stdout.trim());
  if (minimumEigenvalue <= 1e-15) return Infinity;
  return Math.sqrt(maximumEigenvalue / minimumEigenvalue);
}

async function loadModel() {
  const mujoco = await loadMujoco();
  const xmlPath = path.resolve('browser-check/public/fr3-browser.xml');
  const xml = replacePositionActuatorsWithMotors(await fs.readFile(xmlPath, 'utf8'));
  const vfs = new mujoco.MjVFS();
  const assets = [...xml.matchAll(/<mesh\b[^>]*\bfile="([^"]+)"/g)].map((match) => match[1]);
  await Promise.all(assets.map(async (asset) => {
    const bytes = await fs.readFile(path.join(path.dirname(xmlPath), 'assets', asset));
    vfs.addBuffer(`assets/${asset}`, new Uint8Array(bytes));
  }));
  try {
    return { mujoco, model: mujoco.MjModel.from_xml_string(xml, vfs) };
  } finally {
    vfs.delete();
  }
}

export async function optimizeFr3FourierExcitation({
  frequencies = [FR3_FOURIER_BASE_FREQUENCY_RAD_PER_SEC, 0.2 * Math.PI],
  iterations = 120,
  sampleCount = 101,
} = {}) {
  const { mujoco, model } = await loadModel();
  const data = new mujoco.MjData(model);
  const home = [...model.key('home').qpos];
  const parameters = extractFr3ParameterVector(model);
  const jointIds = Array.from({ length: 7 }, (_, joint) => model.jnt(`fr3_joint${joint + 1}`));
  const actuatorIds = Array.from({ length: 7 }, (_, joint) => model.actuator(`fr3_joint${joint + 1}`));
  const random = seededRandom();

  function evaluate(coefficients, baseFrequency, selectedIndices = null) {
    const durationSeconds = 2 * Math.PI / baseFrequency;
    const samples = [];
    const rows = [];
    const peaks = {
      positionMinRad: Array(7).fill(Infinity),
      positionMaxRad: Array(7).fill(-Infinity),
      velocityAbsRadPerSec: Array(7).fill(0),
      accelerationAbsRadPerSec2: Array(7).fill(0),
      jerkAbsRadPerSec3: Array(7).fill(0),
      torqueAbsNm: Array(7).fill(0),
    };

    for (let sample = 0; sample < sampleCount; sample += 1) {
      const timeSeconds = durationSeconds * sample / (sampleCount - 1);
      const reference = trajectoryAt(timeSeconds, home, baseFrequency, coefficients);
      for (let joint = 0; joint < 7; joint += 1) {
        const q = reference.q[joint];
        const qd = reference.qd[joint];
        const qdd = reference.qdd[joint];
        const qddd = reference.qddd[joint];
        const lowerVelocity = Math.max(
          -FR3_SAFE_VELOCITY_MAX[joint],
          Math.min(0, FR3_VELOCITY_OFFSET[joint]
            - Math.sqrt(Math.max(0, 2 * FR3_DECELERATION[joint] * (q - FR3_SAFE_POSITION_MIN[joint])))),
        );
        const upperVelocity = Math.min(
          FR3_SAFE_VELOCITY_MAX[joint],
          Math.max(0, -FR3_VELOCITY_OFFSET[joint]
            + Math.sqrt(Math.max(0, 2 * FR3_DECELERATION[joint] * (FR3_SAFE_POSITION_MAX[joint] - q)))),
        );
        if (q <= FR3_SAFE_POSITION_MIN[joint] || q >= FR3_SAFE_POSITION_MAX[joint]
          || qd < lowerVelocity || qd > upperVelocity
          || Math.abs(qdd) >= FR3_ACCELERATION_MAX || Math.abs(qddd) >= FR3_JERK_MAX) {
          return { feasible: false, cost: Infinity, reason: `kinematic limit joint ${joint + 1}` };
        }
        peaks.positionMinRad[joint] = Math.min(peaks.positionMinRad[joint], q);
        peaks.positionMaxRad[joint] = Math.max(peaks.positionMaxRad[joint], q);
        peaks.velocityAbsRadPerSec[joint] = Math.max(peaks.velocityAbsRadPerSec[joint], Math.abs(qd));
        peaks.accelerationAbsRadPerSec2[joint] = Math.max(peaks.accelerationAbsRadPerSec2[joint], Math.abs(qdd));
        peaks.jerkAbsRadPerSec3[joint] = Math.max(peaks.jerkAbsRadPerSec3[joint], Math.abs(qddd));
        data.qpos[jointIds[joint].qposadr] = q;
        data.qvel[jointIds[joint].dofadr] = qd;
      }

      mujoco.mj_forward(model, data);
      if (data.ncon > 0) return { feasible: false, cost: Infinity, reason: 'self-contact' };
      for (let joint = 0; joint < 7; joint += 1) data.qacc[jointIds[joint].dofadr] = reference.qdd[joint];
      const { matrix, labels } = computeFr3Regressor(model, data);
      const torque = predictFr3Torque(matrix, parameters);
      for (let joint = 0; joint < 7; joint += 1) {
        const limit = Math.min(FR3_TORQUE_LIMITS_NM[joint], actuatorIds[joint].forcerange[1]);
        if (Math.abs(torque[joint]) > 0.9 * limit) return { feasible: false, cost: Infinity, reason: `torque limit joint ${joint + 1}` };
        peaks.torqueAbsNm[joint] = Math.max(peaks.torqueAbsNm[joint], Math.abs(torque[joint]));
      }
      rows.push(...matrix);
      samples.push({ regressor: matrix, labels, torque });
    }

    const rankSelection = selectedIndices ?? baseParameterMap.selectedColumns;
    const cost = normalizedConditionNumber(rows, rankSelection);
    return {
      feasible: Number.isFinite(cost),
      cost,
      rank: rankSelection.length,
      selectedIndices: rankSelection,
      parameterLabels: samples[0].labels,
      durationSeconds,
      peaks,
    };
  }

  let best = null;
  const seedFailures = [];
  let initializedConditionNumber = null;
  let bestInitial = null;
  for (const frequency of frequencies) {
    for (const scale of [1, 1.5, 2, 2.5, 3, 3.5]) {
      const initial = projectEndpointRest({
        a: FR3_FOURIER_COEFFICIENTS.a.map((row) => row.map((value) => value * scale)),
        b: FR3_FOURIER_COEFFICIENTS.b.map((row) => row.map((value) => value * scale)),
      });
      const result = evaluate(initial, frequency);
      if (result.feasible && (!bestInitial || result.cost < bestInitial.result.cost)) {
        bestInitial = { coefficients: initial, frequency, result };
      }
      if (!result.feasible && seedFailures.length < 8) seedFailures.push(result.reason);
      if (result.feasible && (!best || result.cost < best.result.cost)) {
        best = { coefficients: initial, frequency, result };
      }
    }
  }
  if (!best) throw new Error(`No feasible endpoint-rest seed was found under FR3 limits. First failures: ${seedFailures.join(', ')}`);
  initializedConditionNumber = bestInitial.result.cost;

  let sigma = 0.05;
  let noImprovement = 0;
  for (let iteration = 0; iteration < iterations; iteration += 1) {
    const values = flattenCoefficients(best.coefficients);
    const changed = 5 + Math.floor(random() * 13);
    for (let item = 0; item < changed; item += 1) {
      const index = Math.floor(random() * values.length);
      values[index] += gaussian(random) * sigma;
    }
    const candidate = projectEndpointRest(unflattenCoefficients(values));
    const frequency = random() < 0.16 ? frequencies[Math.floor(random() * frequencies.length)] : best.frequency;
    const result = evaluate(candidate, frequency, best.result.selectedIndices);
    if (result.feasible && result.cost < best.result.cost) {
      best = { coefficients: candidate, frequency, result };
      noImprovement = 0;
    } else {
      noImprovement += 1;
      if (noImprovement % 24 === 0) sigma *= 0.72;
    }
  }

  const endpoint = trajectoryAt(best.result.durationSeconds, home, best.frequency, best.coefficients);
  return {
    method: 'minimize column-normalized 2-norm condition number of the FR3 RNEA base-parameter regressor',
    optimizer: 'deterministic feasibility-filtered stochastic coordinate search',
    iterations,
    sampleCount,
    baseFrequencyRadPerSec: best.frequency,
    durationSeconds: best.result.durationSeconds,
    coefficients: best.coefficients,
    baseParameterCount: best.result.rank,
    selectedParameterLabels: best.result.selectedIndices.map((index) => {
      const label = best.result.parameterLabels[index];
      return `${label.bodyName}.${label.parameter}`;
    }),
    initialFeasibleConditionNumber: initializedConditionNumber,
    normalizedConditionNumber: best.result.cost,
    constraints: {
      positionMinRad: FR3_SAFE_POSITION_MIN,
      positionMaxRad: FR3_SAFE_POSITION_MAX,
      velocityMaxRadPerSec: FR3_SAFE_VELOCITY_MAX,
      accelerationMaxRadPerSec2: FR3_ACCELERATION_MAX,
      jerkMaxRadPerSec3: FR3_JERK_MAX,
      torqueMarginFraction: 0.9,
      peaks: best.result.peaks,
    },
    endpointResiduals: {
      positionMaxAbsRad: Math.max(...endpoint.q.map((value, joint) => Math.abs(value - home[joint]))),
      velocityMaxAbsRadPerSec: Math.max(...endpoint.qd.map(Math.abs)),
      accelerationMaxAbsRadPerSec2: Math.max(...endpoint.qdd.map(Math.abs)),
    },
  };
}

if (process.argv[1] && import.meta.url === pathToFileURL(path.resolve(process.argv[1])).href) {
  const result = await optimizeFr3FourierExcitation();
  process.stdout.write(`${JSON.stringify(result, null, 2)}\n`);
}
