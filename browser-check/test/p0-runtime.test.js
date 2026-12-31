import test from "node:test";
import assert from "node:assert/strict";
import { readFile, readdir } from "node:fs/promises";
import load from "@mujoco/mujoco";
import { JointRuntime, MODEL_SHA256 } from "../src/p0-runtime.js";
import { createHash } from "node:crypto";
const mj = await load(),
  vfs = new mj.MjVFS(),
  prefix = "browser-check/public/";
const xml = await readFile(prefix + "fr3-browser.xml", "utf8");
for (const f of await readdir(prefix + "assets"))
  vfs.addBuffer("assets/" + f, await readFile(prefix + "assets/" + f));
const model = mj.MjModel.from_xml_string(xml, vfs);
vfs.delete();
const runtime = new JointRuntime(mj, model);
const close = (a, b, e = 1e-10) =>
  assert.ok(Math.abs(a - b) < e, `${a} != ${b}`);
test("P0 exact position-servo model, strict steps, aligned flange, and replay", () => {
  assert.equal(createHash("sha256").update(xml).digest("hex"), MODEL_SHA256);
  assert.equal(runtime.dt, 0.002);
  const before = runtime.state();
  assert.ok(!runtime.setTarget(3, 0));
  assert.ok(!runtime.setTarget(5, 0));
  assert.ok(!runtime.setTarget(0, NaN));
  runtime.setTarget(1, 0.1);
  assert.deepEqual(runtime.state().q, before.q);
  assert.equal(runtime.state().time, 0);
  runtime.reset();
  for (let i = 0; i < 50; i++) {
    runtime.step();
    close(runtime.state().time, (i + 1) * 0.002);
  }
  close((runtime.state().q[1] * 180) / Math.PI, 0.201214, 1e-6);
  runtime.setTarget(1, Math.PI / 18);
  runtime.step();
  close((runtime.state().q[1] * 180) / Math.PI, 0.216824, 1e-6);
  for (let i = 51; i < 500; i++) runtime.step();
  close((runtime.state().q[1] * 180) / Math.PI, 10.395651, 1e-6);
  close(runtime.state().xyz[0] * 1000, 597.289, 0.001);
  const exported = runtime.exportData(),
    replay = new JointRuntime(mj, model);
  for (const row of runtime.rows) {
    row.target.forEach((q, i) => replay.setTarget(i, q));
    const actual = replay.step();
    assert.deepEqual(actual.q, row.q);
    assert.deepEqual(actual.xyz, row.xyz);
    close(row.state_time_s - row.command_time_s, 0.002);
  }
  assert.equal(exported.csv.trim().split("\n").length, 501);
  runtime.reset();
  assert.equal(runtime.state().time, 0);
  assert.equal(runtime.archived.config.retained_steps, 500);
  assert.deepEqual(runtime.state().q, before.q);
  replay.data.delete();
});
test("P0 more than 60 simulation seconds are bounded and checkpoint-replayable", () => {
  runtime.reset();
  for (let i = 0; i < 30010; i++) runtime.step();
  assert.equal(runtime.rows.length, 30000);
  assert.ok(runtime.truncated);
  close(runtime.state().time, 60.02, 1e-8);
  const exp = runtime.exportData(),
    cp = exp.config.replay_start.checkpoint,
    replay = new JointRuntime(mj, model);
  replay.joints.forEach((j, i) => {
    replay.data.qpos[j.q] = cp.q[i];
    replay.data.qvel[j.v] = cp.v[i];
  });
  replay.data.time = cp.time;
  replay.tick = cp.tick;
  mj.mj_forward(model, replay.data);
  const row = runtime.rows[0];
  row.target.forEach((q, i) => replay.setTarget(i, q));
  const actual = replay.step();
  actual.q.forEach((q, i) => close(q, row.q[i], 1e-10));
  replay.data.delete();
});
test("P0 non-finite state faults and restores last valid state", () => {
  runtime.reset();
  runtime.step();
  const last = runtime.state();
  runtime.data.qpos[0] = NaN;
  assert.throws(() => runtime.step(), /非有限/);
  assert.deepEqual(runtime.state().q, last.q);
  assert.equal(runtime.rows.length, 1);
});
