import {updateFriction} from './friction.js';
// Replay actual tick inputs, never screen coordinates or a camera gesture.
export function replayRecord(runtime, record, { tolerance = 1e-9 } = {}) {
  if(record.config?.friction_rule !== 'fr3-stribeck-v1')throw Error('摩擦版本不一致：仅支持 fr3-stribeck-v1，旧记录请用历史入口');
  const rows = record.rows;
  if (!rows?.length) throw Error("记录为空");
  if (record.config.experiment !== runtime.mode) throw Error("实验类型不一致");
  if (
    runtime.modelHash &&
    record.config.model_sha256 &&
    runtime.modelHash !== record.config.model_sha256
  )
    throw Error("模型摘要不一致");
  runtime.reset();
  const cp = record.config.checkpoint ?? rows[0].checkpoint;
  if (!cp) throw Error("缺少重放检查点");
  const p = runtime.plant;
  p.data.qpos.set(cp.q);
  p.data.qvel.set(cp.v);
  p.data.time = cp.time;
  p.tick = cp.tick;
  runtime.tick = cp.tick;
  cp.delay.forEach((v, i) => p.delay[i].set(v));
  p.bound.set(updateFriction(p.model,p.data.qvel));
  p.mujoco.mj_forward(p.model, p.data);
  if (cp.warmstart) p.data.qacc_warmstart.set(cp.warmstart);
  runtime.lastValid = runtime.state();
  const maxima = {
    q: Array(7).fill(0),
    v: Array(7).fill(0),
    qacc: Array(7).fill(0),
    external: Array(7).fill(0),
    requested: Array(7).fill(0),
    delayed: Array(7).fill(0),
    gravity: Array(7).fill(0),
    dry: Array(7).fill(0),
    friction_bound: Array(7).fill(0),
    viscous: Array(7).fill(0),
    saturated: Array(7).fill(0),
    motor: Array(7).fill(0),
  };
  let firstDivergentTick = null;
  for (const row of rows) {
    runtime.K = [...row.K];
    runtime.D = [...row.D];
    if (runtime.mode === "impedance") runtime.target = [...row.target];
    runtime.alpha = row.alpha;
    runtime.B = row.B;
    runtime.replayRow = row;
    const actual = runtime.step();
    for (const field in maxima)
      for (let j = 0; j < 7; j++) {
        const e = Math.abs(actual[field][j] - row[field][j]);
        maxima[field][j] = Math.max(maxima[field][j], e);
        if (e > tolerance && firstDivergentTick === null)
          firstDivergentTick = row.tick;
      }
  }
  return { steps: rows.length, firstDivergentTick, tolerance, maxima };
}
