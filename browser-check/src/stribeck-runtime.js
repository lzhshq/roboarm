import { createPlant } from "../../simulator/stribeck-plant.js";
export const defaultStiffness = 120,
  defaultDamping = 12;
export async function loadTorquePlant(mj, xml, readMesh, profile) {
  return createPlant(mj, xml, readMesh, profile);
}
const copy = (v) => Array.from(v),
  zero = () => Array(7).fill(0);
export function metrics(
  rows,
  j,
  {
    kind = "disturbance",
    event = 0.5,
    release = 1.5,
    amplitude = (10 * Math.PI) / 180,
  } = {},
) {
  if (!rows.length) return { complete: false };
  const dt = 0.001,
    band = (0.6 * Math.PI) / 180;
  const errors = rows.map((r) => r.q[j] - r.target[j]);
  const start = kind === "step" ? event : release;
  let lastOut = -1;
  for (let k = 0; k < rows.length; k++)
    if (rows[k].state_time_s > start + 1e-10 && Math.abs(errors[k]) > band)
      lastOut = k;
  const eligible = rows.findIndex((r) => r.state_time_s > start + 1e-10);
  const first = eligible < 0 ? -1 : Math.max(lastOut + 1, eligible);
  const recovery =
    first >= 0 && rows.length - first >= 200
      ? rows[first].state_time_s - start
      : null;
  const active = rows.filter(
    (r) =>
      r.command_time_s >= event - 1e-10 && r.command_time_s < release - 1e-10,
  );
  const peak = Math.max(
    0,
    ...active.map((r) => Math.abs(r.q[j] - r.target[j])),
  );
  const post = rows.filter((r) => r.command_time_s >= event - 1e-10);
  return {
    complete: true,
    joint_index: j,
    peak_rad: peak,
    recovery_s: recovery,
    residual_rad:
      errors.slice(-200).reduce((a, b) => a + b, 0) /
      Math.min(200, rows.length),
    overshoot_percent:
      kind === "step" && amplitude !== 0
        ? (100 *
            Math.max(
              0,
              ...post.map((r) => Math.sign(amplitude) * (r.q[j] - r.target[j])),
            )) /
          Math.abs(amplitude)
        : null,
    saturated: rows.some((r) => r.saturated.some(Boolean)),
    version: "1.0",
  };
}
export class TorqueRuntime {
  constructor(plant, mode = "gravity") {
    this.plant = plant;
    this.jointRanges=Array.from({length:7},(_,i)=>{const j=plant.model.jnt(`fr3_joint${i+1}`);try{return Array.from(j.range);}finally{j.delete();}});
    this.mode = mode;
    this.dt = plant.dt;
    this.alpha = 1;
    this.B = 0;
    this.K = Array(7).fill(120);
    this.D = Array(7).fill(12);
    this.selected = 1;
    this.run = 0;
    this.archived = null;
    this.pair = null;
    this.force = null;
    this.events = [];
    this.reset();
  }
  get damping() {
    return this.mode === "gravity" ? this.B : this.D[this.selected];
  }
  set damping(v) {
    if (this.mode === "gravity") this.B = v;
    else this.D[this.selected] = v;
  }
  get stiffness() {
    return this.K[this.selected];
  }
  set stiffness(v) {
    this.K[this.selected] = v;
  }
  state() {
    const d = this.plant.data;
    return {
      run_id: this.run,
      tick: this.tick,
      time: d.time,
      q: copy(d.qpos),
      v: copy(d.qvel),
      target: copy(this.target),
      gravity: copy(this.plant.gravityTorque()),
      motor: copy(d.qfrc_actuator),
      external: copy(d.qfrc_applied),
    };
  }
  reset() {
    if (this.run && this.rows.length) this.archived = this.exportData();
    this.plant.reset();
    this.target = copy(this.plant.data.qpos);
    this.tick = 0;
    this.run++;
    this.rows = [];
    this.events = [];
    this.force = null;
    this.script = null;
    this.pair = null;
    this.truncated = false;
    this.ended = "free";
    this.result = null;
    this.fault = null;
    const g = this.plant.gravityTorque();
    for (const slot of this.plant.delay)
      slot.set(g.map((v) => (this.mode === "gravity" ? v * this.alpha : v)));
    this.lastValid = this.state();
  }
  setTarget(i, v) {
    const range = this.jointRanges[i];
    if (!Number.isFinite(v) || v < range[0] || v > range[1]) return false;
    this.target[i] = v;
    this.events.push({
      tick: this.tick,
      kind: "target",
      joint: i + 1,
      value: v,
    });
    return true;
  }
  worldPoint(body, local) {
    const d = this.plant.data,
      R = d.xmat.slice(body * 9, body * 9 + 9),
      p = d.xpos.slice(body * 3, body * 3 + 3);
    return p.map(
      (v, i) =>
        v +
        R[i * 3] * local[0] +
        R[i * 3 + 1] * local[1] +
        R[i * 3 + 2] * local[2],
    );
  }
  pointTorque(body, local, F) {
    const { model, data, mujoco: mj } = this.plant;
    const point = this.worldPoint(body, local);
    const out = data.qfrc_applied;
    out.fill(0);
    mj.mj_applyFT(
      model,
      data,
      Float64Array.from(F),
      new Float64Array(3),
      point,
      body,
      out,
    );
    return { torque: copy(out), point: copy(point) };
  }
  start(kind, settings = {}) {
    this.reset();
    const joint = settings.joint ?? this.selected;
    this.selected = joint;
    this.script = {
      kind,
      joint,
      elapsed: 0,
      total:
        kind === "step"
          ? 3000
          : kind === "push"
            ? Math.round((settings.duration ?? 0.5) / this.dt)
            : 3500,
      ...settings,
    };
    if (kind === "step") {
      const v =
        this.target[joint] + ((settings.amplitude ?? 10) * Math.PI) / 180;
      if (!this.setTarget(joint, v)) {
        this.script = null;
        throw Error("阶跃目标超出模型范围");
      }
      this.script.finalTarget = v;
      this.target = copy(this.plant.data.qpos);
    }
    this.ended = "running";
  }
  startQuantized(force = 10, duration = 0.5, axis = 0) {
    this.start("push", { force, duration, axis });
  }
  startStep(offsetDeg = 10) {
    this.start("step", { amplitude: offsetDeg });
  }
  startDisturbance(torque = 8) {
    this.start("disturbance", { torque });
  }
  clearForce() {
    this.force = null;
    this.plant.data.qfrc_applied.fill(0);
  }
  stop() {
    this.clearForce();
    if (this.script) {
      this.script = null;
      this.ended = "aborted";
    }
  }
  step() {
    const { data, model, mujoco: mj } = this.plant;
    const before = this.state(),
      checkpoint = {
        q: before.q,
        v: before.v,
        time: before.time,
        tick: this.tick,
        delay: this.plant.delay.map(copy),
        warmstart: copy(data.qacc_warmstart),
      };
    try {
      if (
        ![
          ...before.q,
          ...before.v,
          ...this.target,
          ...this.K,
          ...this.D,
          this.alpha,
          this.B,
        ].every(Number.isFinite)
      )
        throw Error("非有限状态或控制参数");
      mj.mj_fwdPosition(model, data);
      const gravity = copy(this.plant.gravityTorque());
      let ext = zero(),
        F = [0, 0, 0],
        body = -1,
        local = [0, 0, 0],
        point = [0, 0, 0],
        source = "none";
      const script = this.script;
      if (script?.kind === "step" && this.tick >= 500)
        this.target[script.joint] = script.finalTarget;
      if (
        script?.kind === "disturbance" &&
        this.tick >= 500 &&
        this.tick < 1500
      ) {
        ext[script.joint] = script.torque ?? 8;
        source = "joint-disturbance";
      }
      const replay = this.replayRow;
      if (replay && replay.source === "joint-disturbance") {
        ext = copy(replay.external);
        source = replay.source;
      }
      let force =
        replay && replay.body >= 0
          ? {
              body: replay.body,
              local: replay.local,
              F: replay.F,
              source: replay.source,
            }
          : this.force;
      if (script?.kind === "push") {
        const site = model.site("attachment_site");
        body = Number(site.bodyid);
        const pos = copy(data.site_xpos.slice(site.id * 3, site.id * 3 + 3));
        const p = copy(data.xpos.slice(body * 3, body * 3 + 3)),
          R = data.xmat.slice(body * 9, body * 9 + 9),
          v = pos.map((x, i) => x - p[i]);
        local = [0, 1, 2].map(
          (i) => R[i] * v[0] + R[3 + i] * v[1] + R[6 + i] * v[2],
        );
        if (script.point) {
          body = script.point.body;
          local = copy(script.point.local);
        }
        F[script.axis] = script.force;
        force = { body, local, F, source: "quantized" };
      }
      if (force) {
        body = force.body;
        local = copy(force.local);
        point = copy(this.worldPoint(body, local));
        F = force.compute ? force.compute(point) : copy(force.F);
        if (!F.every(Number.isFinite)) throw Error("非有限外力");
        const result = this.pointTorque(body, local, F);
        ext = result.torque;
        point = result.point;
        source = force.source ?? "drag";
      }
      const requested = gravity.map((g, i) =>
        this.mode === "gravity"
          ? this.alpha * g - this.B * data.qvel[i]
          : g +
            this.K[i] * (this.target[i] - data.qpos[i]) -
            this.D[i] * data.qvel[i],
      );
      const delayed = copy(this.plant.delay[this.tick % 3]);
      this.plant.step(requested, { externalTorque: ext });
      const qacc = copy(data.qacc),
        motor = copy(data.qfrc_actuator),
        dry = copy(this.plant.dry),
        friction_bound = copy(this.plant.bound);
      this.tick++;
      if (data.ncon) throw Error("异常接触");
      for (let i = 0; i < 7; i++) {
        const range = this.jointRanges[i];
        if (data.qpos[i] < range[0] - 1e-7 || data.qpos[i] > range[1] + 1e-7)
          throw Error(`J${i + 1} 关节越界`);
      }
      const row = {
        run_id: this.run,
        tick: this.tick,
        command_time_s: before.time,
        state_time_s: data.time,
        q: copy(data.qpos),
        v: copy(data.qvel),
        qacc,
        target: copy(this.target),
        K: copy(this.K),
        D: copy(this.D),
        B: this.B,
        alpha: this.alpha,
        gravity,
        requested,
        delayed,
        motor,
        external: ext,
        dry,
        friction_bound,
        viscous: before.v.map((v,i)=>-model.dof_damping[i]*v),
        saturated: delayed.map(
          (v, i) => v < this.plant.limits[i][0] || v > this.plant.limits[i][1],
        ),
        source,
        body,
        local,
        point,
        F,
        checkpoint,
      };
      this.rows.push(row);
      if (this.rows.length > 60000) {
        this.rows.shift();
        this.truncated = true;
      }
      mj.mj_forward(model, data);
      this.lastValid = this.state();
      if (script) {
        script.elapsed++;
        if (script.elapsed >= script.total) {
          this.result =
            this.mode === "gravity"
              ? null
              : metrics(this.rows, script.joint, {
                  kind: script.kind,
                  amplitude: ((script.amplitude ?? 10) * Math.PI) / 180,
                });
          this.script = null;
          this.ended = "complete";
          this.clearForce();
        }
      }
      this.replayRow = null;
      return row;
    } catch (e) {
      this.clearForce();
      this.replayRow = null;
      this.script = null;
      this.ended = "fault";
      this.fault = {
        tick: checkpoint.tick,
        time_s: checkpoint.time,
        reason: e.message,
      };
      data.qpos.set(this.lastValid.q);
      data.qvel.set(this.lastValid.v);
      data.time = this.lastValid.time;
      for (let i = 0; i < this.plant.delay.length; i++)
        this.plant.delay[i].set(checkpoint.delay[i]);
      this.plant.tick = this.lastValid.tick;
      this.tick = this.lastValid.tick;
      mj.mj_forward(model, data);
      throw e;
    }
  }
  exportData() {
    const groups = [
      "q",
      "v",
      "qacc",
      "target",
      "K",
      "D",
      "gravity",
      "requested",
      "delayed",
      "motor",
      "external",
      "dry",
      "friction_bound",
      "viscous",
      "saturated",
    ];
    const columns = [
      "run_id",
      "tick",
      "command_time_s",
      "state_time_s",
      ...groups.flatMap((g) =>
        Array.from({ length: 7 }, (_, i) => `J${i + 1}_${g}`),
      ),
      "alpha",
      "B",
      "source",
      "body",
      ...["local", "point", "F"].flatMap((g) =>
        ["x", "y", "z"].map((a) => g + "_" + a),
      ),
    ];
    return {
      csv:
        [
          columns.join(","),
          ...this.rows.map((r) =>
            [
              r.run_id,
              r.tick,
              r.command_time_s,
              r.state_time_s,
              ...groups.flatMap((g) =>
                g === "target" && this.mode === "gravity"
                  ? Array(7).fill("")
                  : r[g].map((v) => (typeof v === "boolean" ? Number(v) : v)),
              ),
              r.alpha,
              r.B,
              r.source,
              r.body,
              ...r.local,
              ...r.point,
              ...r.F,
            ].join(","),
          ),
        ].join("\n") + "\n",
      rows:
        this.mode === "gravity"
          ? this.rows.map((r) => ({ ...r, target: Array(7).fill(null) }))
          : this.rows,
      config: {
        schema_version: "2.0",
        fault: this.fault,
        target_semantics:
          this.mode === "gravity"
            ? "none; CSV columns empty and JSON null"
            : "absolute radians",
        replay:
          "node experiments/replay-stribeck.mjs; checkpoint includes all delay slots",
        model_sha256: this.modelHash ?? null,
        run_id: this.run,
        controller: {
          K: copy(this.K),
          D: copy(this.D),
          alpha: this.alpha,
          B: this.B,
        },
        retained_steps: this.rows.length,
        experiment: this.mode,
        model: "fr3-torque.xml",
        dt_s: this.dt,
        initial_q_rad: copy(this.plant.model.key("home").qpos),
        delay_steps: 3,
        friction_rule: "fr3-stribeck-v1",
        friction_config: this.plant.frictionConfig,
        units: "rad,s,m,N,Nm",
        events: this.events,
        ended: this.ended,
        metrics: this.result,
        truncated: this.truncated,
        checkpoint: this.rows[0]?.checkpoint,
      },
    };
  }
}
