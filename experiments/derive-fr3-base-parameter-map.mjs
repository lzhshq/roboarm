import { createHash } from 'node:crypto';
import fs from 'node:fs/promises';
import path from 'node:path';
import { pathToFileURL } from 'node:url';
import loadMujoco from '@mujoco/mujoco';
import { computeFr3Regressor, fitFr3BaseParameters } from './fr3-rnea-regressor.mjs';

const JOINT_COUNT = 7;
const PROBE_STATE_COUNT = 1500;
const VALIDATION_STATE_COUNT = 300;
const PARAMETER_COUNT = 91;
const RANK_TOLERANCE = 1e-9;

function seededRandom(seed) {
  let state = seed >>> 0;
  return () => ((state = (Math.imul(state, 1664525) + 1013904223) >>> 0) + 1) / 4294967297;
}

async function loadFr3Model() {
  const modelPath = path.resolve('browser-check/public/fr3-browser.xml');
  const xml = await fs.readFile(modelPath, 'utf8');
  const mujoco = await loadMujoco();
  const vfs = new mujoco.MjVFS();
  const meshFiles = [...xml.matchAll(/<mesh\b[^>]*\bfile="([^"]+)"/g)].map((match) => match[1]);
  try {
    await Promise.all(meshFiles.map(async (file) => {
      const bytes = await fs.readFile(path.join(path.dirname(modelPath), 'assets', file));
      vfs.addBuffer(`assets/${file}`, new Uint8Array(bytes));
    }));
    return { mujoco, model: mujoco.MjModel.from_xml_string(xml, vfs), xml };
  } finally {
    vfs.delete();
  }
}

function setRandomState(mujoco, model, data, joints, random) {
  for (const joint of joints) {
    const lower = model.jnt_range[joint.id * 2];
    const upper = model.jnt_range[joint.id * 2 + 1];
    data.qpos[joint.qposadr] = lower + 0.1 * (upper - lower) + 0.8 * (upper - lower) * random();
    data.qvel[joint.dofadr] = (2 * random() - 1) * 1.5;
  }
  mujoco.mj_forward(model, data);
  for (const joint of joints) data.qacc[joint.dofadr] = (2 * random() - 1) * 5;
  return computeFr3Regressor(model, data);
}

function columnGram(rows) {
  const gram = Array.from({ length: PARAMETER_COUNT }, () => new Float64Array(PARAMETER_COUNT));
  for (const row of rows) {
    for (let first = 0; first < PARAMETER_COUNT; first += 1) {
      for (let second = first; second < PARAMETER_COUNT; second += 1) {
        gram[first][second] += row[first] * row[second];
      }
    }
  }
  for (let row = 0; row < PARAMETER_COUNT; row += 1) {
    for (let column = 0; column < row; column += 1) gram[row][column] = gram[column][row];
  }
  return gram;
}

function solveBaseColumnRelations(gram, selectedColumns) {
  const rank = selectedColumns.length;
  const scales = Array.from({ length: PARAMETER_COUNT }, (_, column) => Math.sqrt(gram[column][column]) || 1);
  const augmented = Array.from({ length: rank }, (_, row) => Float64Array.from(
    { length: rank + PARAMETER_COUNT },
    (_, column) => column < rank
      ? gram[selectedColumns[row]][selectedColumns[column]] / (scales[selectedColumns[row]] * scales[selectedColumns[column]])
      : gram[selectedColumns[row]][column - rank] / (scales[selectedColumns[row]] * scales[column - rank]),
  ));

  for (let pivotColumn = 0; pivotColumn < rank; pivotColumn += 1) {
    let pivotRow = pivotColumn;
    for (let row = pivotColumn + 1; row < rank; row += 1) {
      if (Math.abs(augmented[row][pivotColumn]) > Math.abs(augmented[pivotRow][pivotColumn])) pivotRow = row;
    }
    [augmented[pivotColumn], augmented[pivotRow]] = [augmented[pivotRow], augmented[pivotColumn]];
    const diagonal = augmented[pivotColumn][pivotColumn];
    if (Math.abs(diagonal) < 1e-14) throw new Error(`Singular selected-column Gram matrix at pivot ${pivotColumn}`);
    for (let column = pivotColumn; column < rank + PARAMETER_COUNT; column += 1) augmented[pivotColumn][column] /= diagonal;
    for (let row = 0; row < rank; row += 1) {
      if (row === pivotColumn) continue;
      const factor = augmented[row][pivotColumn];
      for (let column = pivotColumn; column < rank + PARAMETER_COUNT; column += 1) {
        augmented[row][column] -= factor * augmented[pivotColumn][column];
      }
    }
  }

  return augmented.map((row, baseIndex) => Array.from({ length: PARAMETER_COUNT }, (_, column) => (
    Number((row[rank + column] * scales[column] / scales[selectedColumns[baseIndex]]).toPrecision(13))
  )));
}

function factorizationError(regressor, selectedColumns, parameterMap) {
  let maximumAbsolute = 0;
  let maximumScaled = 0;
  for (const row of regressor) {
    const baseRow = selectedColumns.map((column) => row[column]);
    for (let standardColumn = 0; standardColumn < PARAMETER_COUNT; standardColumn += 1) {
      let predicted = 0;
      for (let baseIndex = 0; baseIndex < selectedColumns.length; baseIndex += 1) {
        predicted += baseRow[baseIndex] * parameterMap[baseIndex][standardColumn];
      }
      const error = Math.abs(row[standardColumn] - predicted);
      maximumAbsolute = Math.max(maximumAbsolute, error);
      maximumScaled = Math.max(maximumScaled, error / Math.max(1, Math.abs(row[standardColumn])));
    }
  }
  return { maximumAbsolute, maximumScaled };
}

export async function deriveFr3BaseParameterMap() {
  const { mujoco, model, xml } = await loadFr3Model();
  const data = new mujoco.MjData(model);
  const joints = Array.from({ length: JOINT_COUNT }, (_, index) => model.jnt(`fr3_joint${index + 1}`));
  const probeRandom = seededRandom(0x31415926);
  const probeRows = [];
  const probeSamples = [];
  let labels;

  for (let stateIndex = 0; stateIndex < PROBE_STATE_COUNT; stateIndex += 1) {
    const regressor = setRandomState(mujoco, model, data, joints, probeRandom);
    labels = regressor.labels;
    probeRows.push(...regressor.matrix);
    probeSamples.push({
      sampleIndex: stateIndex * 10,
      labels,
      regressor: regressor.matrix,
      torque: Array(JOINT_COUNT).fill(0),
    });
  }

  const rankResult = fitFr3BaseParameters(probeSamples, { rankTolerance: RANK_TOLERANCE });
  const selectedColumns = rankResult.selectedIndices;
  const parameterMap = solveBaseColumnRelations(columnGram(probeRows), selectedColumns);
  const validationRandom = seededRandom(0xabcdef01);
  const validationRows = [];
  for (let stateIndex = 0; stateIndex < VALIDATION_STATE_COUNT; stateIndex += 1) {
    validationRows.push(...setRandomState(mujoco, model, data, joints, validationRandom).matrix);
  }
  const validation = factorizationError(validationRows, selectedColumns, parameterMap);
  const terms = parameterMap.map((row) => row
    .map((coefficient, standardColumn) => ({ standardColumn, coefficient }))
    .filter(({ coefficient }) => Math.abs(coefficient) >= 1e-9));

  return {
    schemaVersion: 1,
    model: 'FR3 7-DoF without gripper',
    modelXmlSha256: createHash('sha256').update(xml).digest('hex'),
    standardParameterCount: PARAMETER_COUNT,
    baseParameterCount: rankResult.rank,
    method: 'Column-scaled rank-revealing modified Gram-Schmidt on 1500 deterministic random states, followed by least-squares relations between all standard columns and the fixed independent-column basis.',
    rankTolerance: RANK_TOLERANCE,
    rankConditionEstimate: rankResult.conditionEstimate,
    selectedColumns,
    standardLabels: labels.map((label) => ({
      body: label.bodyName,
      parameter: label.parameter,
      kind: label.kind,
    })),
    baseParameters: terms.map((baseTerms, index) => ({
      index: index + 1,
      pivotColumn: selectedColumns[index],
      terms: baseTerms,
    })),
    validation: {
      independentRandomStates: VALIDATION_STATE_COUNT,
      maximumAbsoluteRegressorFactorizationError: validation.maximumAbsolute,
      maximumScaledRegressorFactorizationError: validation.maximumScaled,
    },
  };
}

if (process.argv[1] && import.meta.url === pathToFileURL(path.resolve(process.argv[1])).href) {
  const result = await deriveFr3BaseParameterMap();
  const outputPath = path.resolve('experiments/fr3-base-parameter-map.json');
  await fs.writeFile(outputPath, `${JSON.stringify(result, null, 2)}\n`);
  process.stdout.write(`${JSON.stringify({ outputPath, ...result.validation, baseParameterCount: result.baseParameterCount }, null, 2)}\n`);
}
