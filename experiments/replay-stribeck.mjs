import { readFile, writeFile } from "node:fs/promises";
import { createHash } from "node:crypto";
import assert from "node:assert/strict";
import load from "@mujoco/mujoco";
import {
  loadTorquePlant,
  TorqueRuntime,
} from "../browser-check/src/stribeck-runtime.js";
import { replayRecord } from "../simulator/replay-stribeck.js";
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
rt.modelHash = createHash("sha256").update(xml).digest("hex");
if (process.argv[2]) {
  const record = JSON.parse(await readFile(process.argv[2], "utf8"));
  const mode = record.config?.experiment;
  assert.ok(["gravity", "impedance"].includes(mode), "仅支持新版重力补偿或关节阻抗的导出 JSON");
  rt.mode = mode;
  const checks = replayRecord(rt, record);
  console.log(JSON.stringify(checks, null, 2));
  assert.equal(checks.firstDivergentTick, null);
  process.exit(0);
}
const link = p.model.body("fr3_link5");
const body = link.id;
link.delete();
rt.force = {
  body,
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
assert.throws(()=>replayRecord(rt,{...record,config:{...record.config,friction_rule:'legacy-static-dynamic'}}),/摩擦版本不一致/);
await writeFile('evidence/统一平台/drag-record.json',JSON.stringify(record));
rt.mode='impedance';
for(const [name,K] of [['A',60],['B',240]]){
 rt.K.fill(K);rt.D.fill(12);rt.startDisturbance(8);for(let i=0;i<3500;i++)rt.step();
 const r=rt.exportData();await writeFile('evidence/统一平台/'+name+'-record.json',JSON.stringify(r));
 results[name]=replayRecord(rt,r);assert.equal(results[name].firstDivergentTick,null);
}
await writeFile('evidence/统一平台/replay.json',JSON.stringify(results,null,2));
console.log(results);
