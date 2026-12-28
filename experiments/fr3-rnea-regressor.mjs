const DOF = 7;
export const FR3_STANDARD_PARAMETER_COUNT = 13 * DOF;
const INERTIAL_LABELS = ['m', 'hx', 'hy', 'hz', 'Ixx', 'Iyy', 'Izz', 'Ixy', 'Ixz', 'Iyz'];

function movingBodyIds(model) {
  if (model.njnt !== DOF || model.nv !== DOF) {
    throw new Error(`Expected a 7-DoF FR3 model, received njnt=${model.njnt}, nv=${model.nv}`);
  }
  return Array.from({ length: DOF }, (_, joint) => model.jnt_bodyid[joint]);
}

const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

function rotate(matrix, vector) {
  return [
    matrix[0] * vector[0] + matrix[1] * vector[1] + matrix[2] * vector[2],
    matrix[3] * vector[0] + matrix[4] * vector[1] + matrix[5] * vector[2],
    matrix[6] * vector[0] + matrix[7] * vector[1] + matrix[8] * vector[2],
  ];
}

function rotateTensor(rotation, tensor) {
  const result = Array.from({ length: 9 }, () => 0);
  for (let row = 0; row < 3; row += 1) {
    for (let column = 0; column < 3; column += 1) {
      for (let a = 0; a < 3; a += 1) {
        for (let b = 0; b < 3; b += 1) {
          result[row * 3 + column] += rotation[row * 3 + a] * tensor[a * 3 + b] * rotation[column * 3 + b];
        }
      }
    }
  }
  return result;
}

function matVec(matrix, vector) {
  return [
    matrix[0] * vector[0] + matrix[1] * vector[1] + matrix[2] * vector[2],
    matrix[3] * vector[0] + matrix[4] * vector[1] + matrix[5] * vector[2],
    matrix[6] * vector[0] + matrix[7] * vector[1] + matrix[8] * vector[2],
  ];
}

function worldState(model, data) {
  const gravity = [...model.opt.gravity];
  const state = Array.from({ length: model.nbody }, () => ({
    omega: [0, 0, 0], alpha: [0, 0, 0], velocity: [0, 0, 0], acceleration: [0, 0, 0],
  }));
  state[0].acceleration = scale(gravity, -1);

  for (let body = 1; body < model.nbody; body += 1) {
    const parent = model.body_parentid[body];
    const pParent = [...data.xpos.slice(parent * 3, parent * 3 + 3)];
    const pBody = [...data.xpos.slice(body * 3, body * 3 + 3)];
    const offset = sub(pBody, pParent);
    const previous = state[parent];
    const joint = model.body_jntnum[body] ? model.body_jntadr[body] : -1;
    if (joint < 0) {
      const omega = previous.omega;
      state[body] = {
        omega,
        alpha: previous.alpha,
        velocity: add(previous.velocity, cross(omega, offset)),
        acceleration: add(add(previous.acceleration, cross(previous.alpha, offset)), cross(omega, cross(omega, offset))),
      };
      continue;
    }

    const dof = model.jnt_dofadr[joint];
    const anchor = [...data.xanchor.slice(joint * 3, joint * 3 + 3)];
    const axis = [...data.xaxis.slice(joint * 3, joint * 3 + 3)];
    const anchorOffset = sub(anchor, pParent);
    const bodyOffset = sub(pBody, anchor);
    const anchorVelocity = add(previous.velocity, cross(previous.omega, anchorOffset));
    const anchorAcceleration = add(
      add(previous.acceleration, cross(previous.alpha, anchorOffset)),
      cross(previous.omega, cross(previous.omega, anchorOffset)),
    );
    const qd = data.qvel[dof];
    const qdd = data.qacc[dof];
    const omega = add(previous.omega, scale(axis, qd));
    const alpha = add(add(previous.alpha, scale(axis, qdd)), scale(cross(previous.omega, axis), qd));
    const velocity = add(anchorVelocity, cross(omega, bodyOffset));
    const acceleration = add(
      add(anchorAcceleration, cross(alpha, bodyOffset)),
      cross(omega, cross(omega, bodyOffset)),
    );
    state[body] = { omega, alpha, velocity, acceleration };
  }
  return state;
}

function unitBodyWrench(parameterIndex, bodyRotation, motion) {
  const inertiaParameter = parameterIndex % 10;
  const m = inertiaParameter === 0 ? 1 : 0;
  const hLocal = [0, 0, 0];
  if (inertiaParameter >= 1 && inertiaParameter <= 3) hLocal[inertiaParameter - 1] = 1;
  const inertiaLocal = Array(9).fill(0);
  const inertiaMap = { 4: [0, 0], 5: [1, 1], 6: [2, 2], 7: [0, 1], 8: [0, 2], 9: [1, 2] };
  if (inertiaMap[inertiaParameter]) {
    const [row, column] = inertiaMap[inertiaParameter];
    inertiaLocal[row * 3 + column] = 1;
    inertiaLocal[column * 3 + row] = 1;
  }
  const h = rotate(bodyRotation, hLocal);
  const inertia = rotateTensor(bodyRotation, inertiaLocal);
  const effectiveAcceleration = motion.acceleration;
  const force = add(
    add(scale(effectiveAcceleration, m), cross(motion.alpha, h)),
    cross(motion.omega, cross(motion.omega, h)),
  );
  const angularMomentumRate = add(matVec(inertia, motion.alpha), cross(motion.omega, matVec(inertia, motion.omega)));
  const moment = add(angularMomentumRate, cross(h, effectiveAcceleration));
  return { force, moment };
}

/** Returns the 7x91 standard-parameter inverse-dynamics regressor at one MuJoCo state. */
export function computeFr3Regressor(model, data) {
  const motions = worldState(model, data);
  const columns = [];
  const labels = [];

  for (const body of movingBodyIds(model)) {
    const rotation = [...data.xmat.slice(body * 9, body * 9 + 9)];
    for (let parameter = 0; parameter < 10; parameter += 1) {
      const wrenches = Array.from({ length: model.nbody }, () => ({ force: [0, 0, 0], moment: [0, 0, 0] }));
      wrenches[body] = unitBodyWrench(parameter, rotation, motions[body]);
      const tau = Array(DOF).fill(0);
      for (let current = model.nbody - 1; current >= 1; current -= 1) {
        const parent = model.body_parentid[current];
        const joint = model.body_jntnum[current] ? model.body_jntadr[current] : -1;
        if (joint >= 0) {
          const axis = [...data.xaxis.slice(joint * 3, joint * 3 + 3)];
          const anchor = [...data.xanchor.slice(joint * 3, joint * 3 + 3)];
          const origin = [...data.xpos.slice(current * 3, current * 3 + 3)];
          const momentAtAnchor = add(wrenches[current].moment, cross(sub(origin, anchor), wrenches[current].force));
          tau[model.jnt_dofadr[joint]] = dot(axis, momentAtAnchor);
        }
        const pCurrent = [...data.xpos.slice(current * 3, current * 3 + 3)];
        const pParent = [...data.xpos.slice(parent * 3, parent * 3 + 3)];
        wrenches[parent].force = add(wrenches[parent].force, wrenches[current].force);
        wrenches[parent].moment = add(wrenches[parent].moment, add(wrenches[current].moment, cross(sub(pCurrent, pParent), wrenches[current].force)));
      }
      columns.push(tau);
      labels.push({ bodyId: body, bodyName: model.body(body).name, parameter: INERTIAL_LABELS[parameter], kind: 'inertia' });
    }
  }

  for (let joint = 0; joint < DOF; joint += 1) {
    const dof = model.jnt_dofadr[joint];
    for (const kind of ['armature', 'viscous', 'coulomb']) {
      const column = Array(DOF).fill(0);
      column[joint] = kind === 'armature'
        ? data.qacc[dof]
        : kind === 'viscous' ? data.qvel[dof] : Math.sign(data.qvel[dof]);
      columns.push(column);
      labels.push({ bodyId: model.dof_bodyid[dof], bodyName: model.body(model.dof_bodyid[dof]).name, parameter: kind, kind });
    }
  }

  return { matrix: Array.from({ length: DOF }, (_, joint) => columns.map((column) => column[joint])), labels };
}

export function extractFr3ParameterVector(model) {
  const parameters = [];
  for (const body of movingBodyIds(model)) {
    const mass = model.body_mass[body];
    const c = [...model.body_ipos.slice(body * 3, body * 3 + 3)];
    const quaternion = [...model.body_iquat.slice(body * 4, body * 4 + 4)];
    const [w, x, y, z] = quaternion;
    const rotation = [
      1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
      2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
      2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y),
    ];
    const principal = [...model.body_inertia.slice(body * 3, body * 3 + 3)];
    const inertiaCom = rotateTensor(rotation, [principal[0], 0, 0, 0, principal[1], 0, 0, 0, principal[2]]);
    const h = scale(c, mass);
    const io = inertiaCom.map((value, index) => {
      const row = Math.floor(index / 3);
      const column = index % 3;
      return value + mass * ((row === column ? dot(c, c) : 0) - c[row] * c[column]);
    });
    parameters.push(mass, ...h, io[0], io[4], io[8], io[1], io[2], io[5]);
  }
  for (let joint = 0; joint < DOF; joint += 1) {
    const dof = model.jnt_dofadr[joint];
    parameters.push(model.dof_armature[dof], model.dof_damping[dof], model.dof_frictionloss[dof]);
  }
  return parameters;
}

export function predictFr3Torque(regressor, parameters) {
  return regressor.map((row) => row.reduce((sum, value, index) => sum + value * parameters[index], 0));
}

function solveLeastSquaresGivens(matrix, target, selectedIndices, scales) {
  const columns = selectedIndices.length;
  const upper = Array.from({ length: columns }, () => new Float64Array(columns));
  const transformedTarget = new Float64Array(columns);

  // Stream rows into a triangular QR factor. This avoids materializing a large
  // dense Householder workspace for the 500 Hz trajectory.
  for (let rowIndex = 0; rowIndex < matrix.length; rowIndex += 1) {
    const row = Float64Array.from(selectedIndices, (index, column) => matrix[rowIndex][index] / scales[column]);
    let value = target[rowIndex];
    for (let column = 0; column < columns; column += 1) {
      const diagonal = upper[column][column];
      const entry = row[column];
      const norm = Math.hypot(diagonal, entry);
      if (norm === 0) continue;
      const cosine = diagonal / norm;
      const sine = entry / norm;
      upper[column][column] = norm;
      for (let next = column + 1; next < columns; next += 1) {
        const top = upper[column][next];
        const bottom = row[next];
        upper[column][next] = cosine * top + sine * bottom;
        row[next] = -sine * top + cosine * bottom;
      }
      const topTarget = transformedTarget[column];
      transformedTarget[column] = cosine * topTarget + sine * value;
      value = -sine * topTarget + cosine * value;
    }
  }

  const result = new Float64Array(columns);
  for (let row = columns - 1; row >= 0; row -= 1) {
    let value = transformedTarget[row];
    for (let column = row + 1; column < columns; column += 1) value -= upper[row][column] * result[column];
    if (Math.abs(upper[row][row]) < 1e-14) throw new Error(`Rank-deficient selected regressor at column ${row}`);
    result[row] = value / upper[row][row];
  }
  return Array.from(result);
}

/** Rank-revealing column-pivoted modified Gram-Schmidt, after column scaling. */
function independentColumns(matrix, relativeTolerance = 1e-9) {
  const rowCount = matrix.length;
  const columnCount = matrix[0].length;
  const rawNorms = Array.from({ length: columnCount }, (_, column) => Math.sqrt(
    matrix.reduce((sum, row) => sum + row[column] ** 2, 0),
  ));
  const absoluteColumnTolerance = 1e-12 * Math.max(1, ...rawNorms);
  const scales = rawNorms.map((norm) => norm > absoluteColumnTolerance ? norm : 1);
  const residuals = Array.from({ length: columnCount }, (_, column) => (
    rawNorms[column] > absoluteColumnTolerance
      ? Float64Array.from(matrix, (row) => row[column] / scales[column])
      : new Float64Array(rowCount)
  ));
  const permutation = Array.from({ length: columnCount }, (_, index) => index);
  const basis = [];
  const diagonal = [];
  const initialMaximum = Math.max(...residuals.map((column) => Math.hypot(...column)));
  for (let step = 0; step < columnCount; step += 1) {
    let pivot = step;
    let pivotNorm = -1;
    for (let column = step; column < columnCount; column += 1) {
      const norm = Math.hypot(...residuals[column]);
      if (norm > pivotNorm) { pivotNorm = norm; pivot = column; }
    }
    if (pivotNorm <= relativeTolerance * initialMaximum) break;
    [residuals[step], residuals[pivot]] = [residuals[pivot], residuals[step]];
    [permutation[step], permutation[pivot]] = [permutation[pivot], permutation[step]];
    const vector = residuals[step];
    const norm = Math.hypot(...vector);
    for (let row = 0; row < rowCount; row += 1) vector[row] /= norm;
    basis.push(vector);
    diagonal.push(norm);
    for (let column = step + 1; column < columnCount; column += 1) {
      for (let pass = 0; pass < 2; pass += 1) {
        let projection = 0;
        for (let row = 0; row < rowCount; row += 1) projection += vector[row] * residuals[column][row];
        for (let row = 0; row < rowCount; row += 1) residuals[column][row] -= projection * vector[row];
      }
    }
  }
  return { indices: permutation.slice(0, basis.length), rank: basis.length, scales, diagonal };
}

/** Fits the selected base columns to stacked [q, qdot, qddot, tau] samples. */
export function fitFr3BaseParameters(samples, { rankTolerance = 1e-9, selectedIndices = null } = {}) {
  if (!samples.length) throw new Error('At least one FR3 sample is required');
  const parameterCount = samples[0].regressor[0].length;
  const matrix = samples.flatMap((sample) => sample.regressor);
  const target = samples.flatMap((sample) => sample.torque);
  const rankSamples = samples.filter((sample, index) => (
    sample.sampleIndex === undefined ? index % 10 === 0 : sample.sampleIndex % 10 === 0
  ));
  const rankMatrix = rankSamples.flatMap((sample) => sample.regressor);
  const detectedSelection = independentColumns(rankMatrix, rankTolerance);
  let selection = detectedSelection;
  if (selectedIndices !== null) {
    if (!Array.isArray(selectedIndices) || selectedIndices.length === 0
      || selectedIndices.some((index) => !Number.isInteger(index) || index < 0 || index >= parameterCount)
      || new Set(selectedIndices).size !== selectedIndices.length) {
      throw new Error('selectedIndices must contain unique valid standard-regressor column indices');
    }
    const fixedSelection = independentColumns(rankMatrix.map((row) => selectedIndices.map((index) => row[index])), rankTolerance);
    if (fixedSelection.rank !== selectedIndices.length) {
      throw new Error(`Fixed FR3 base-parameter columns have rank ${fixedSelection.rank}/${selectedIndices.length} in the supplied samples`);
    }
    selection = { indices: [...selectedIndices], rank: selectedIndices.length, diagonal: fixedSelection.diagonal };
  }
  const selectedScales = selection.indices.map((index) => Math.sqrt(
    matrix.reduce((sum, row) => sum + row[index] ** 2, 0),
  ));
  const invalidRegressorRow = matrix.findIndex((row) => row.some((value) => !Number.isFinite(value)));
  const invalidTorqueRow = target.findIndex((value) => !Number.isFinite(value));
  if (invalidRegressorRow >= 0 || invalidTorqueRow >= 0) {
    const invalidSample = invalidTorqueRow >= 0 ? samples[invalidTorqueRow] : samples[invalidRegressorRow];
    throw new Error(`FR3 identification data contains a non-finite value (regressor row ${invalidRegressorRow}, torque row ${invalidTorqueRow}, sample ${invalidSample?.sampleIndex ?? 'unknown'}, time ${invalidSample?.timeSeconds ?? 'unknown'} s)`);
  }
  if (selectedScales.some((value) => !Number.isFinite(value) || value <= 0)) {
    throw new Error('FR3 selected regressor contains a zero or non-finite column scale');
  }
  const scaledEstimate = solveLeastSquaresGivens(matrix, target, selection.indices, selectedScales);
  if (scaledEstimate.some((value) => !Number.isFinite(value))) {
    throw new Error('FR3 QR solve produced a non-finite scaled parameter');
  }
  const parameters = scaledEstimate
    .map((value, column) => value / selectedScales[column]);
  if (parameters.some((value) => !Number.isFinite(value))) {
    throw new Error('FR3 QR solve produced a non-finite parameter estimate');
  }
  let squaredResidualSum = 0;
  for (let rowIndex = 0; rowIndex < matrix.length; rowIndex += 1) {
    let predicted = 0;
    for (let column = 0; column < selection.indices.length; column += 1) {
      predicted += matrix[rowIndex][selection.indices[column]] * parameters[column];
    }
    const residual = target[rowIndex] - predicted;
    squaredResidualSum += residual * residual;
  }
  const rms = Math.sqrt(squaredResidualSum / target.length);
  const largest = selection.diagonal[0] ?? 0;
  const smallest = selection.diagonal.at(-1) ?? 0;
  return {
    rank: selection.rank,
    standardParameterCount: parameterCount,
    conditionEstimate: smallest > 0 ? largest / smallest : Infinity,
    selectedIndices: selection.indices,
    selectedParameters: parameters,
    selectedScales,
    labels: selection.indices.map((index) => samples[0].labels[index]),
    trainingRmsNm: rms,
  };
}
