import test from 'node:test';
import assert from 'node:assert/strict';
import { fr3FourierReferenceAt, FR3_FOURIER_BASE_FREQUENCY_RAD_PER_SEC, FR3_FOURIER_COEFFICIENTS } from '../../experiments/fr3-fourier-excitation.mjs';

const home = [0, 0, 0, -1.57079, 0, 1.57079, -0.7853];

test('five-harmonic Fourier reference starts and closes at the FR3 home pose', () => {
  const start = fr3FourierReferenceAt(0, home);
  const end = fr3FourierReferenceAt(20, home);
  assert.equal(FR3_FOURIER_BASE_FREQUENCY_RAD_PER_SEC, Math.PI * 0.1);
  assert.equal(FR3_FOURIER_COEFFICIENTS.a.length, 7);
  assert.ok(FR3_FOURIER_COEFFICIENTS.a.every((joint) => joint.length === 5));
  for (let joint = 0; joint < 7; joint += 1) {
    assert.ok(Math.abs(start.q[joint] - home[joint]) < 1e-12);
    assert.ok(Math.abs(end.q[joint] - home[joint]) < 1e-12);
    assert.ok(Math.abs(start.qd[joint]) < 1e-12);
    assert.ok(Math.abs(end.qd[joint]) < 1e-12);
    assert.ok(Math.abs(start.qdd[joint]) < 1e-12);
    assert.ok(Math.abs(end.qdd[joint]) < 1e-12);
  }
});

test('Fourier position, velocity, and acceleration are mutually consistent', () => {
  const time = 3.71, step = 1e-5;
  const before = fr3FourierReferenceAt(time - step, home);
  const current = fr3FourierReferenceAt(time, home);
  const after = fr3FourierReferenceAt(time + step, home);
  for (let joint = 0; joint < 7; joint += 1) {
    const qdFiniteDifference = (after.q[joint] - before.q[joint]) / (2 * step);
    const qddFiniteDifference = (after.qd[joint] - before.qd[joint]) / (2 * step);
    assert.ok(Math.abs(qdFiniteDifference - current.qd[joint]) < 1e-8);
    assert.ok(Math.abs(qddFiniteDifference - current.qdd[joint]) < 1e-8);
  }
});
