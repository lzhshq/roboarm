import { readFile, writeFile } from "node:fs/promises";
import assert from "node:assert/strict";
import load from "@mujoco/mujoco";
import {
  loadTorquePlant,
  TorqueRuntime,
} from "../browser-check/src/torque-runtime.js";
import { replayRecord } from "../simulator/replay-compliance.js";
const mj = await load(),
  xml = await readFile("browser-check/public/fr3-torque.xml", "utf8"),
  profile = JSON.parse(
    await readFile("browser-check/public/fr3-torque-verification.json"),
  );
const p = await loadTorquePlant(
  mj,
  xml,
  (n) => readFile("browser-check/public/assets/" + n),
  profile,
);
const results = {};
const rt = new TorqueRuntime(p, "gravity");
rt.force = {
  body: p.model.body("fr3_link5").id,
  local: [0.02, 0.03, 0.04],
  F: [8, -5, 4],
  source: "drag",
};
for (let k = 0; k < 600; k++) rt.step();
rt.clearForce();
for (let k = 0; k < 300; k++) rt.step();
let record = rt.exportData();
results.synthetic_material_point = replayRecord(rt, record);
assert.equal(results.synthetic_material_point.firstDivergentTick, null);
try {
  record = JSON.parse(await readFile("evidence/柔顺控制/P0/drag-record.json"));
  results.browser_drag = replayRecord(rt, record);
  assert.equal(results.browser_drag.firstDivergentTick, null);
} catch (e) {
  if (e.code !== "ENOENT") throw e;
  results.browser_drag = "not yet recorded";
}
rt.mode = "impedance";
const pair = JSON.parse(await readFile("evidence/柔顺控制/P1/ab-record.json"));
for (const name of ["A", "B"]) {
  results[name] = replayRecord(rt, pair[name]);
  assert.equal(results[name].firstDivergentTick, null);
}
rt.K.fill(120);
rt.D.fill(12);
rt.startStep();
for (let k = 0; k < 3000; k++) rt.step();
const step = rt.exportData();
await writeFile("evidence/柔顺控制/P1/step-record.json", JSON.stringify(step));
await writeFile("evidence/柔顺控制/P1/step-record.csv", step.csv);
const audits = {};
for (const [name, record] of Object.entries({ ...pair, step })) {
  if (!["A", "B", "step"].includes(name)) continue;
  const rows = record.rows,
    j = 1,
    event = 0.5,
    release = name === "step" ? 0.5 : 1.5,
    band = (0.6 * Math.PI) / 180;
  let lastBad = -1;
  for (let i = 0; i < rows.length; i++)
    if (
      rows[i].command_time_s >= release - 1e-10 &&
      Math.abs(rows[i].q[j] - rows[i].target[j]) > band
    )
      lastBad = i;
  let start = rows.findIndex((r) => r.command_time_s >= release - 1e-10);
  start = Math.max(start, lastBad + 1);
  const recovery =
    rows.length - start >= 200 ? rows[start].state_time_s - release : null;
  const residual =
    rows.slice(-200).reduce((sum, r) => sum + r.q[j] - r.target[j], 0) / 200;
  let peak = 0,
    over = 0;
  for (const r of rows) {
    if (r.command_time_s >= event - 1e-10 && r.command_time_s < 1.5 - 1e-10)
      peak = Math.max(peak, Math.abs(r.q[j] - r.target[j]));
    if (name === "step" && r.command_time_s >= event - 1e-10)
      over = Math.max(over, r.q[j] - r.target[j]);
  }
  const actual = record.result ?? record.config.metrics;
  assert.equal(recovery, actual.recovery_s);
  assert.ok(Math.abs(residual - actual.residual_rad) < 1e-12);
  assert.ok(Math.abs(peak - actual.peak_rad) < 1e-12);
  if (name === "step")
    assert.ok(
      Math.abs((100 * over) / (Math.PI / 18) - actual.overshoot_percent) <
        1e-10,
    );
  audits[name] = {
    recovery_s: recovery,
    residual_rad: residual,
    peak_rad: peak,
    overshoot_percent: name === "step" ? (100 * over) / (Math.PI / 18) : null,
    matched: true,
  };
}
await writeFile(
  "evidence/柔顺控制/P1/metrics-independent.json",
  JSON.stringify(audits, null, 2),
);
await writeFile(
  "evidence/柔顺控制/P1/replay-results.json",
  JSON.stringify(results, null, 2),
);
console.log(results);
