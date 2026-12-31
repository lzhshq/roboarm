import { readFile, writeFile } from "node:fs/promises";
import { execFileSync } from "node:child_process";
import assert from "node:assert/strict";
import load from "@mujoco/mujoco";
import { createPlant } from "../simulator/plant.js";
import { TorqueRuntime } from "../browser-check/src/torque-runtime.js";
import { replayCommand, replaySteps } from "../simulator/replay.js";
const mj = await load(),
  xml = await readFile("browser-check/public/fr3-torque.xml", "utf8"),
  profile = JSON.parse(
    await readFile("browser-check/public/fr3-torque-verification.json"),
  );
const p = await createPlant(
  mj,
  xml,
  (n) => readFile("browser-check/public/assets/" + n),
  profile,
);
const commands = Array.from({ length: replaySteps }, (_, i) =>
  Array.from(replayCommand(i, p.gravityHold)),
);
const native = JSON.parse(
  execFileSync("python3", ["-B", "simulator/reference_replay.py"], {
    input: JSON.stringify(commands),
    maxBuffer: 8e6,
  }),
);
const diff = Array(50).fill(0);
commands.forEach((cmd, i) => {
  p.step(cmd);
  p.sample(cmd).forEach(
    (v, c) => (diff[c] = Math.max(diff[c], Math.abs(v - native[i][c]))),
  );
});
const spans = [
  [0, 1],
  [1, 8],
  [8, 15],
  [15, 22],
  [22, 29],
  [29, 36],
  [36, 43],
  [43, 50],
];
const maxima = spans.map(([a, b]) => Math.max(...diff.slice(a, b))),
  tolerances = [1e-12, 0, 0, 1e-7, 1e-6, 1e-4, 1e-5, 0];
maxima.forEach((v, i) => assert.ok(v <= tolerances[i]));
const rt = new TorqueRuntime(p, "gravity");
const gravityChecks = [];
const home = [...p.data.qpos];
for (const off of [
  [0, 0, 0, 0, 0, 0, 0],
  [0.2, -0.4, 0.3, -0.3, 0.2, 0.5, -0.3],
  [-0.3, 0.6, -0.2, 0.4, -0.1, -0.4, 0.2],
]) {
  p.data.qpos.set(home.map((v, i) => v + off[i]));
  mj.mj_forward(p.model, p.data);
  const expected = Array(7).fill(0);
  for (let body = 1; body < p.model.nbody; body++) {
    let ancestor = body;
    const point = Array.from(p.data.xipos.slice(body * 3, body * 3 + 3)),
      F = Array.from(p.model.opt.gravity, (v) => -v * p.model.body_mass[body]);
    while (ancestor > 0) {
      const b = p.model.body(ancestor);
      for (let k = 0; k < b.jntnum; k++) {
        const j = b.jntadr + k,
          a = p.data.xaxis.slice(j * 3, j * 3 + 3),
          o = p.data.xanchor.slice(j * 3, j * 3 + 3),
          r = point.map((v, i) => v - o[i]),
          c = [
            r[1] * F[2] - r[2] * F[1],
            r[2] * F[0] - r[0] * F[2],
            r[0] * F[1] - r[1] * F[0],
          ];
        expected[p.model.jnt_dofadr[j]] += a.reduce(
          (s, v, i) => s + v * c[i],
          0,
        );
      }
      ancestor = p.model.body_parentid[ancestor];
    }
  }
  const error = Math.max(
    ...p.gravityTorque().map((v, i) => Math.abs(v - expected[i])),
  );
  assert.ok(error < 1e-10);
  gravityChecks.push(error);
}
// Range exploration: all axes, low/high K and D, 10 degree target steps, 3 s.
rt.mode = "impedance";
const boundaries = [];
for (let j = 0; j < 7; j++)
  for (const [K, D] of [
    [20, 2],
    [20, 30],
    [240, 2],
    [240, 30],
    [60, 12],
    [120, 12],
    [240, 12],
  ]) {
    rt.reset();
    rt.K.fill(120);
    rt.D.fill(12);
    rt.K[j] = K;
    rt.D[j] = D;
    rt.target[j] += (10 * Math.PI) / 180;
    let fault = null;
    try {
      for (let k = 0; k < 3000; k++) rt.step();
    } catch (e) {
      fault = e.message;
    }
    const residual = ((p.data.qpos[j] - rt.target[j]) * 180) / Math.PI,
      speed = p.data.qvel[j],
      saturated = rt.rows.some((r) => r.saturated.some(Boolean));
    boundaries.push({
      joint: j + 1,
      K,
      D,
      fault,
      residual_deg: residual,
      speed_rad_s: speed,
      saturated,
      meets_3s_tracking_criterion:
        !fault && Math.abs(residual) < 0.6 && Math.abs(speed) < 0.02,
      peak_speed_rad_s: Math.max(...rt.rows.map((r) => Math.abs(r.v[j]))),
      late_velocity_span_rad_s:
        Math.max(...rt.rows.slice(-200).map((r) => r.v[j])) -
        Math.min(...rt.rows.slice(-200).map((r) => r.v[j])),
    });
  }
await writeFile(
  "evidence/柔顺控制/P0/native-replay.json",
  JSON.stringify(
    {
      steps: 1200,
      fields: [
        "time",
        "command",
        "motor",
        "q",
        "v",
        "qacc",
        "dry",
        "frictionMode",
      ],
      maxima,
      tolerances,
      gravity_independent_errors_nm: gravityChecks,
    },
    null,
    2,
  ),
);
await writeFile(
  "evidence/柔顺控制/P1/gain-boundaries.json",
  JSON.stringify(boundaries, null, 2),
);
console.log(
  JSON.stringify(
    {
      maxima,
      gravityChecks,
      outside_tracking_criterion: boundaries.filter(
        (r) => !r.meets_3s_tracking_criterion,
      ),
    },
    null,
    2,
  ),
);
