import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import path from 'node:path';
import {
  FR3_TORQUE_LIMITS_NM,
  replacePositionActuatorsWithMotors,
  runFr3TorqueBaseline,
} from '../../experiments/fr3-torque-baseline.mjs';

test('converts all seven FR3 position servos into unit-gear torque motors', async () => {
  const xml = await fs.readFile(path.resolve('browser-check/public/fr3-browser.xml'), 'utf8');
  const converted = replacePositionActuatorsWithMotors(xml);
  assert.equal((converted.match(/<motor class="fr3"/g) ?? []).length, 7);
  assert.equal((converted.match(/<position inheritrange="1"\/>/g) ?? []).length, 1);
  for (const limit of FR3_TORQUE_LIMITS_NM) {
    assert.match(converted, new RegExp(`ctrlrange="-${limit} ${limit}"`));
  }
});

test('FR3 direct-torque baseline holds gravity and tracks without saturation or contact', async () => {
  const result = await runFr3TorqueBaseline();
  assert.deepEqual([result.model.njnt, result.model.nu, result.model.nq, result.model.nv], [7, 7, 7, 7]);
  assert.ok(result.staticHold.maxAccelerationRadPerSec2 < 1e-10);
  assert.ok(Math.max(...result.staticHold.torqueNm.map(Math.abs)) < 87);
  assert.equal(result.tracking.saturatedJointSteps, 0);
  assert.equal(result.tracking.contactSteps, 0);
  assert.ok(Math.max(...result.tracking.rmsErrorDegPerJoint) < 0.03);
  assert.ok(result.inverseConsistency.slidingJointSamples > 10000);
  assert.ok(result.inverseConsistency.rmsDifferenceNm < 2e-5);
  assert.ok(result.inverseConsistency.maxAbsDifferenceNm < 2e-5);
  assert.ok(result.torque.actuatorForceToJointForceMaxAbsDifferenceNm < 1e-12);
  assert.equal(result.identification.standardParameterCount, 91);
  assert.ok(result.identification.baseParameterCount > 0);
  assert.ok(result.identification.samples > 1000);
  assert.ok(result.identification.trainingRmsNm < 1e-11);
  assert.ok(result.identification.knownModelRegressionRmsNm < 1e-11);
  assert.deepEqual(result.configuration.coulombFriction, [1.137, 1.137, 1.137, 1.137, 0.763, 0.44, 0.248]);
});
