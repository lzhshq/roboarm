// Replay a downloaded CSV and companion JSON against the unchanged position model.
import { readFile, readdir } from "node:fs/promises";
import { createHash } from "node:crypto";
import assert from "node:assert/strict";
import load from "@mujoco/mujoco";
import { JointRuntime } from "../browser-check/src/p0-runtime.js";
const [csvPath, configPath] = process.argv.slice(2);
if (!csvPath || !configPath)
  throw Error("Usage: node experiments/replay-p0.mjs run.csv run.json");
const config = JSON.parse(await readFile(configPath, "utf8"));
const xml = await readFile("browser-check/public/fr3-browser.xml", "utf8");
assert.equal(
  createHash("sha256").update(xml).digest("hex"),
  config.model_sha256,
);
const mj = await load(),
  vfs = new mj.MjVFS();
for (const name of await readdir("browser-check/public/assets")) {
  vfs.addBuffer(
    "assets/" + name,
    await readFile("browser-check/public/assets/" + name),
  );
}
const model = mj.MjModel.from_xml_string(xml, vfs);
vfs.delete();
const rt = new JointRuntime(mj, model);
assert.equal(rt.dt, config.dt_s);
const rows = (await readFile(csvPath, "utf8"))
  .trim()
  .split("\n")
  .slice(1)
  .filter(Boolean)
  .map((line) => line.split(",").map(Number));
let maxJointErrorRad = 0,
  maxFlangeErrorM = 0;
try {
  if (rows.length) {
    const cp = config.replay_start.checkpoint;
    rt.joints.forEach((j, i) => {
      rt.data.qpos[j.q] = cp.q[i];
      rt.data.qvel[j.v] = cp.v[i];
    });
    rt.data.time = cp.time;
    rt.tick = cp.tick;
    mj.mj_forward(model, rt.data);
  }
  for (const r of rows) {
    assert.ok(r.every(Number.isFinite));
    assert.equal(r[0], config.run_id);
    assert.equal(r[1], rt.tick + 1);
    assert.ok(Math.abs(r[2] - rt.data.time) < 1e-9);
    assert.ok(Math.abs(r[3] - r[2] - rt.dt) < 1e-9);
    for (let i = 0; i < 7; i++) assert.ok(rt.setTarget(i, r[4 + i], "replay"));
    const actual = rt.step();
    for (let i = 0; i < 7; i++)
      maxJointErrorRad = Math.max(
        maxJointErrorRad,
        Math.abs(actual.q[i] - r[11 + i]),
      );
    for (let i = 0; i < 3; i++)
      maxFlangeErrorM = Math.max(
        maxFlangeErrorM,
        Math.abs(actual.xyz[i] - r[25 + i]),
      );
  }
  assert.ok(maxJointErrorRad < 1e-9 && maxFlangeErrorM < 1e-9);
  console.log(
    JSON.stringify(
      {
        samples: rows.length,
        maxJointErrorRad,
        maxFlangeErrorM,
        truncated: config.truncated,
      },
      null,
      2,
    ),
  );
} finally {
  rt.data.delete();
  model.delete();
}
