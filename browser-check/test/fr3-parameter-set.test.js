import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import path from 'node:path';
import loadMujoco from '@mujoco/mujoco';
import { FR3_IDENTIFICATION_SAMPLE_FREQUENCY_HZ } from '../../experiments/fr3-excitation-identification.mjs';
import {
  computeFr3Regressor,
  extractFr3ParameterVector,
  FR3_STANDARD_PARAMETER_COUNT,
  fitFr3BaseParameters,
  predictFr3Torque,
} from '../../experiments/fr3-rnea-regressor.mjs';

test('FR3 excitation identification samples at 500 Hz by default', () => {
  assert.equal(FR3_IDENTIFICATION_SAMPLE_FREQUENCY_HZ, 500);
});

test('streaming QR recovers an exactly identifiable base regressor', () => {
  const labels = [
    { bodyName: 'link1', parameter: 'm' },
    { bodyName: 'link2', parameter: 'Ixx' },
    { bodyName: 'link3', parameter: 'Iyy' },
  ];
  const samples = Array.from({ length: 100 }, (_, sampleIndex) => {
    const time = sampleIndex / 100;
    const row = [1, time, 2 * time];
    return {
      sampleIndex,
      labels,
      regressor: [row],
      torque: [2 + 3 * time],
    };
  });
  const result = fitFr3BaseParameters(samples);
  assert.equal(result.rank, 2);
  assert.ok(result.trainingRmsNm < 1e-10, `RMS was ${result.trainingRmsNm}`);
  assert.ok(result.selectedParameters.every(Number.isFinite));
  const fixed = fitFr3BaseParameters(samples, { selectedIndices: [0, 1] });
  assert.deepEqual(fixed.selectedIndices, [0, 1]);
  assert.ok(fixed.trainingRmsNm < 1e-10);
});

async function loadModel() {
  const mujoco = await loadMujoco();
  const xmlPath = path.resolve('browser-check/public/fr3-browser.xml');
  const xml = await fs.readFile(xmlPath, 'utf8');
  const vfs = new mujoco.MjVFS();
  const meshPaths = [...xml.matchAll(/<mesh\b[^>]*\bfile="([^"]+)"/g)]
    .map((match) => match[1]);
  await Promise.all(meshPaths.map(async (meshPath) => {
    const bytes = await fs.readFile(path.join(path.dirname(xmlPath), 'assets', meshPath));
    vfs.addBuffer(`assets/${meshPath}`, new Uint8Array(bytes));
  }));
  try {
    return { mujoco, model: mujoco.MjModel.from_xml_string(xml, vfs) };
  } finally {
    vfs.delete();
  }
}

test('FR3 parameter vector maps seven moving-link inertias and three joint terms per DoF', async () => {
  const { mujoco, model } = await loadModel();
  const data = new mujoco.MjData(model);
  const { labels } = computeFr3Regressor(model, data);
  const parameters = extractFr3ParameterVector(model);
  assert.equal(FR3_STANDARD_PARAMETER_COUNT, 91);
  assert.equal(parameters.length, FR3_STANDARD_PARAMETER_COUNT);
  assert.deepEqual(
    labels.slice(0, 70).filter((_, index) => index % 10 === 0).map((label) => label.bodyName),
    Array.from({ length: 7 }, (_, index) => `fr3_link${index + 1}`),
  );
  assert.deepEqual(
    labels.slice(70).map((label) => label.parameter),
    Array.from({ length: 7 }, () => ['armature', 'viscous', 'coulomb']).flat(),
  );
});

test('FR3 RNEA regressor matches MuJoCo inverse dynamics at independent interior states', async () => {
  const { mujoco, model } = await loadModel();
  const data = new mujoco.MjData(model);
  const home = [...model.key('home').qpos];
  const parameters = extractFr3ParameterVector(model);
  let maxAbsoluteResidualNm = 0;
  let checkedSamples = 0;

  for (let sample = 0; sample < 25; sample += 1) {
    for (let joint = 0; joint < 7; joint += 1) {
      const jointId = model.jnt(`fr3_joint${joint + 1}`);
      const phase = 0.071 * (sample + 1) * (joint + 2);
      data.qpos[jointId.qposadr] = home[joint] + 0.03 * Math.sin(phase);
      const direction = (joint + sample) % 2 === 0 ? -1 : 1;
      data.qvel[jointId.dofadr] = direction * (0.2 + 0.03 * Math.cos(phase));
    }
    mujoco.mj_forward(model, data);
    if (data.ncon > 0) continue;
    for (let joint = 0; joint < 7; joint += 1) {
      const jointId = model.jnt(`fr3_joint${joint + 1}`);
      data.qacc[jointId.dofadr] = 2.4 * Math.cos(0.11 * (sample + 2) * (joint + 1));
    }
    mujoco.mj_inverse(model, data);
    const regressor = computeFr3Regressor(model, data).matrix;
    const predicted = predictFr3Torque(regressor, parameters);
    checkedSamples += 1;
    for (let joint = 0; joint < 7; joint += 1) {
      const dof = model.jnt(`fr3_joint${joint + 1}`).dofadr;
      maxAbsoluteResidualNm = Math.max(maxAbsoluteResidualNm, Math.abs(predicted[joint] - data.qfrc_inverse[dof]));
    }
  }

  assert.ok(checkedSamples >= 20, `only ${checkedSamples} contact-free samples were checked`);
  assert.ok(maxAbsoluteResidualNm < 1e-10, `maximum inverse-dynamics residual was ${maxAbsoluteResidualNm} Nm`);
});

test('fixed FR3 base map reconstructs the standard regressor on held-out states', async () => {
  const map = JSON.parse(await fs.readFile(path.resolve('experiments/fr3-base-parameter-map.json'), 'utf8'));
  const { mujoco, model } = await loadModel();
  const data = new mujoco.MjData(model);
  const joints = Array.from({ length: 7 }, (_, index) => model.jnt(`fr3_joint${index + 1}`));
  assert.equal(map.baseParameterCount, 62);
  assert.equal(map.selectedColumns.length, map.baseParameterCount);
  for (let state = 0; state < 40; state += 1) {
    for (let joint = 0; joint < 7; joint += 1) {
      const id = joints[joint];
      const phase = (state + 1) * (joint + 2) * 0.173;
      const lower = model.jnt_range[id.id * 2];
      const upper = model.jnt_range[id.id * 2 + 1];
      data.qpos[id.qposadr] = lower * 0.35 + upper * 0.65 + 0.12 * Math.sin(phase);
      data.qvel[id.dofadr] = 1.1 * Math.sin(phase * 0.73);
    }
    mujoco.mj_forward(model, data);
    for (let joint = 0; joint < 7; joint += 1) {
      data.qacc[joints[joint].dofadr] = 4.2 * Math.cos((state + 1) * (joint + 1) * 0.091);
    }
    const matrix = computeFr3Regressor(model, data).matrix;
    for (const row of matrix) {
      const baseRow = map.selectedColumns.map((column) => row[column]);
      for (let standard = 0; standard < row.length; standard += 1) {
        const reconstructed = map.baseParameters.reduce((sum, base, index) => {
          const term = base.terms.find((entry) => entry.standardColumn === standard);
          return sum + baseRow[index] * (term?.coefficient ?? 0);
        }, 0);
        assert.ok(Math.abs(reconstructed - row[standard]) < 1e-8 * Math.max(1, Math.abs(row[standard])));
      }
    }
  }
});
