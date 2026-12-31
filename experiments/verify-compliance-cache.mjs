import load from "@mujoco/mujoco";
import { readFile, writeFile } from "node:fs/promises";
import assert from "node:assert/strict";
import {
  TorqueRuntime,
  loadTorquePlant,
} from "../browser-check/src/torque-runtime.js";
import { replayRecord } from "../simulator/replay-compliance.js";
const mj = await load(),
  xml = await readFile("browser-check/public/fr3-torque.xml", "utf8"),
  profile = JSON.parse(
    await readFile("browser-check/public/fr3-torque-verification.json"),
  );
const rt = new TorqueRuntime(
  await loadTorquePlant(
    mj,
    xml,
    (n) => readFile("browser-check/public/assets/" + n),
    profile,
  ),
  "impedance",
);
for (let i = 0; i < 60010; i++) {
  if (i === 59900) rt.target[1] += 0.1;
  rt.step();
}
assert.equal(rt.rows.length, 60000);
assert.equal(rt.truncated, true);
assert.equal(rt.rows[0].tick, 11);
const record = rt.exportData();
assert.ok(record.config.checkpoint);
const shortened = {
  config: { ...record.config, checkpoint: rt.rows[59950].checkpoint },
  rows: rt.rows.slice(59950),
};
const replay = replayRecord(rt, shortened, { tolerance: 1e-8 });
assert.equal(replay.firstDivergentTick, null);
await writeFile(
  "evidence/柔顺控制/P0/cache-60s.json",
  JSON.stringify(
    {
      physical_steps: 60010,
      retained_steps: record.rows.length,
      truncated: record.config.truncated,
      first_retained_tick: record.rows[0].tick,
      checkpoint_tick: record.config.checkpoint.tick,
      moving_tail_replay: replay,
    },
    null,
    2,
  ),
);
console.log("60010 steps bounded; moving tail checkpoint replay", replay);
