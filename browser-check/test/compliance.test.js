import test from "node:test";
import assert from "node:assert/strict";
import { readFile, readdir, writeFile, mkdir } from "node:fs/promises";
import load from "@mujoco/mujoco";
import {
  TorqueRuntime,
  loadTorquePlant,
  metrics,
} from "../src/torque-runtime.js";
const mj = await load(),
  xml = await readFile("browser-check/public/fr3-torque.xml", "utf8"),
  profile = JSON.parse(
    await readFile("browser-check/public/fr3-torque-verification.json"),
  );
const create = async (mode = "gravity") =>
  new TorqueRuntime(
    await loadTorquePlant(
      mj,
      xml,
      (n) => readFile("browser-check/public/assets/" + n),
      profile,
    ),
    mode,
  );
const evidence = {};
await mkdir("evidence/柔顺控制/P0", { recursive: true });
await mkdir("evidence/柔顺控制/P1", { recursive: true });
test("A02-A04 gravity, static hold, 90%, delay and clamp", async () => {
  const rt = await create(),
    p = rt.plant,
    home = [...p.data.qpos];
  const offsets = [
    [0, 0, 0, 0, 0, 0, 0],
    [0.2, -0.4, 0.3, -0.3, 0.2, 0.5, -0.3],
    [-0.3, 0.6, -0.2, 0.4, -0.1, -0.4, 0.2],
  ];
  evidence.gravity = [];
  for (let k = 0; k < 3; k++) {
    p.data.qpos.set(home.map((v, i) => v + offsets[k][i]));
    const g = [...p.gravityTorque()];
    assert.ok(
      g.every(
        (v, i) => Math.abs(v - profile.gravity.gravity_torque_nm[k][i]) < 1e-9,
      ),
    );
    p.data.qvel.fill(0.3);
    assert.deepEqual([...p.gravityTorque()], g);
    p.data.qvel.fill(0);
    evidence.gravity.push(g);
  }
  rt.reset();
  for (let k = 0; k < 5000; k++) rt.step();
  evidence.drift = Math.max(
    ...p.data.qpos.map((v, i) => Math.abs(v - home[i])),
  );
  assert.ok(evidence.drift < 1e-7);
  evidence.modes = [];
  for (const alpha of [0, 0.9, 1]) {
    rt.alpha = alpha;
    rt.reset();
    const r = rt.step();
    r.requested.forEach((v, i) =>
      assert.ok(Math.abs(v - alpha * r.gravity[i]) < 1e-12),
    );
    for (let k = 1; k < 200; k++) rt.step();
    evidence.modes.push({
      alpha,
      displacement: p.data.qpos.map((v, i) => v - home[i]),
    });
  }
  assert.ok(Math.abs(evidence.modes[0].displacement[1]) > 1e-3);
  rt.alpha = 1;
  rt.reset();
  const g = [...p.gravityTorque()];
  for (let k = 0; k < 4; k++) {
    const cmd = g.map((v, i) => v + (i === 0 ? 5 : 0));
    p.step(cmd);
    assert.deepEqual([...p.data.qfrc_actuator], k < 3 ? g : cmd);
  }
  p.reset();
  for (let k = 0; k < 4; k++) p.step([0, 0, 0, 0, 0, 0, 50]);
  assert.equal(p.data.qfrc_actuator[6], 12);
});
test("A05 point wrench is immediate, signed and never accumulates", async () => {
  const rt = await create(),
    p = rt.plant,
    d = p.data,
    m = p.model;
  evidence.pointErrors = [];
  const site = m.site("attachment_site"),
    siteBody = Number(site.bodyid);
  const R = d.xmat.slice(siteBody * 9, siteBody * 9 + 9),
    pos = d.site_xpos.slice(site.id * 3, site.id * 3 + 3),
    origin = d.xpos.slice(siteBody * 3, siteBody * 3 + 3),
    offset = pos.map((v, i) => v - origin[i]);
  const flange = [0, 1, 2].map(
    (i) => R[i] * offset[0] + R[i + 3] * offset[1] + R[i + 6] * offset[2],
  );
  for (const [body, local, count] of [
    [m.body("fr3_link5").id, [0.02, 0.03, 0.04], 5],
    [siteBody, flange, 7],
  ])
    for (let axis = 0; axis < 3; axis++)
      for (const sign of [-1, 1]) {
        const F = [0, 0, 0];
        F[axis] = sign * 10;
        const { torque, point } = rt.pointTorque(body, local, F),
          expected = Array(7).fill(0);
        for (let i = 0; i < count; i++) {
          const j = m.jnt(`fr3_joint${i + 1}`).id,
            a = d.xaxis.slice(j * 3, j * 3 + 3),
            o = d.xanchor.slice(j * 3, j * 3 + 3),
            r = point.map((v, k) => v - o[k]),
            cross = [
              r[1] * F[2] - r[2] * F[1],
              r[2] * F[0] - r[0] * F[2],
              r[0] * F[1] - r[1] * F[0],
            ];
          expected[i] = a.reduce((s, v, k) => s + v * cross[k], 0);
        }
        const err = Math.max(
          ...torque.map((v, i) => Math.abs(v - expected[i])),
        );
        evidence.pointErrors.push(err);
        assert.ok(err < 1e-8);
        assert.deepEqual(
          rt.pointTorque(body, local, F).torque,
          torque,
          "no accumulation",
        );
      }
  // Force line through J1 anchor, parallel to its world axis: zero torque about J1.
  const body = m.body("fr3_link1").id,
    F = [0, 0, 10];
  assert.ok(Math.abs(rt.pointTorque(body, [0, 0, 0], F).torque[0]) < 1e-10);
});

test("A06 quantized world point force uses exactly 500 active steps", async () => {
  const rt = await create();
  rt.startQuantized();
  for (let k = 0; k < 500; k++) {
    const r = rt.step();
    assert.equal(r.F[0], 10);
    assert.equal(r.source, "quantized");
  }
  const r = rt.step();
  assert.ok(r.external.every((v) => v === 0));
  assert.equal(rt.rows.filter((r) => r.F[0] === 10).length, 500);
});
test("B01-B04 seven-axis step, disturbance and page script timing", async () => {
  const rt = await create("impedance"),
    home = [...rt.target];
  rt.setTarget(1, Math.PI / 18);
  const r = rt.step();
  assert.ok(
    Math.abs(r.requested[1] - r.gravity[1] - (120 * Math.PI) / 18) < 1e-10,
  );
  assert.equal(r.motor[1], r.gravity[1]);
  rt.reset();
  const offsets = [14, 10, -8, 13, 8, -10, 12];
  rt.target = home.map((v, i) => v + (offsets[i] * Math.PI) / 180);
  for (let k = 0; k < 2500; k++) rt.step();
  evidence.step = {
    error: rt.plant.data.qpos.map(
      (v, i) => ((v - rt.target[i]) * 180) / Math.PI,
    ),
    velocity: [...rt.plant.data.qvel],
  };
  assert.ok(evidence.step.error.every((v) => Math.abs(v) < 0.6));
  assert.ok(evidence.step.velocity.every((v) => Math.abs(v) < 1e-5));
  evidence.disturbance = [];
  for (const K of [60, 240]) {
    rt.reset();
    rt.K.fill(K);
    rt.D.fill(12);
    rt.force = null;
    let peak = 0;
    for (let k = 0; k < 3000; k++) {
      // direct joint disturbance bypasses motor delay
      const g = [...rt.plant.gravityTorque()];
      const cmd = g.map(
        (v, i) =>
          v +
          K * (home[i] - rt.plant.data.qpos[i]) -
          12 * rt.plant.data.qvel[i],
      );
      const ext = Array(7).fill(0);
      if (k < 1000) ext[1] = 8;
      rt.plant.step(cmd, { externalTorque: ext });
      if (k < 1000)
        peak = Math.max(peak, Math.abs(rt.plant.data.qpos[1] - home[1]));
    }
    evidence.disturbance.push({
      K,
      peak,
      error: rt.plant.data.qpos[1] - home[1],
    });
    assert.ok(
      (Math.abs(evidence.disturbance.at(-1).error) * 180) / Math.PI < 0.6,
    );
  }
  assert.ok(evidence.disturbance[1].peak < evidence.disturbance[0].peak / 2);
  rt.K.fill(120);
  rt.startStep();
  for (let k = 0; k < 3000; k++) rt.step();
  assert.equal(rt.script, null);
  assert.equal(rt.rows[499].target[1], home[1]);
  assert.ok(rt.rows[500].target[1] > home[1]);
  evidence.pageStep = rt.result;
});
test("B05 metric stability edge cases", () => {
  const rows = Array.from({ length: 1000 }, (_, k) => ({
    q: [k < 500 ? 1 : 0],
    target: [0],
    state_time_s: (k + 1) * 0.001,
    command_time_s: k * 0.001,
    saturated: [false],
  }));
  const a = metrics(rows, 0, { release: 0, event: 0 });
  assert.equal(a.recovery_s, 0.501);
  assert.equal(
    metrics(rows.slice(0, 600), 0, { release: 0, event: 0 }).recovery_s,
    null,
  );
  assert.equal(
    metrics(rows, 0, { kind: "step", amplitude: 0 }).overshoot_percent,
    null,
  );
});
test.after(async () => {
  await writeFile(
    "evidence/柔顺控制/P0/numerical.json",
    JSON.stringify(evidence, null, 2),
  );
});
