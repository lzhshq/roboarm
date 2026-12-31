// Simulation owns rad/s/m state. UI never writes qpos or rounded home angles.
export const MODEL_SHA256 =
  "8a2d8fdc9dd73b1226ca34de5517e7c7eb08b850b68c3d36d9e93b1b183b9b86";
export class JointRuntime {
  constructor(mj, model) {
    this.mj = mj;
    this.model = model;
    this.data = new mj.MjData(model);
    this.joints = Array.from({ length: 7 }, (_, i) => {
      const name = `fr3_joint${i + 1}`,
        j = model.jnt(name),
        a = model.actuator(name);
      return {
        name,
        id: j.id,
        q: Number(j.qposadr),
        v: Number(j.dofadr),
        act: a.id,
        body: Number(j.bodyid),
        min: Math.max(j.range[0], a.ctrlrange[0]),
        max: Math.min(j.range[1], a.ctrlrange[1]),
      };
    });
    this.site = model.site("attachment_site").id;
    this.dt = model.opt.timestep;
    this.capacity = Math.ceil(60 / this.dt);
    this.events = [];
    this.rows = [];
    this.archived = null;
    this.run = 0;
    this.reset();
  }
  state() {
    const d = this.data;
    return {
      run_id: this.run,
      tick: this.tick,
      time: d.time,
      target: [...this.target],
      q: this.joints.map((j) => d.qpos[j.q]),
      v: this.joints.map((j) => d.qvel[j.v]),
      xyz: Array.from(d.site_xpos.slice(this.site * 3, this.site * 3 + 3)),
    };
  }
  reset() {
    if (this.run) this.archived = this.exportData();
    this.mj.mj_resetDataKeyframe(
      this.model,
      this.data,
      this.model.key("home").id,
    );
    this.target = Float64Array.from(this.joints, (j) => this.data.qpos[j.q]);
    this.initial = [...this.target];
    this.tick = 0;
    this.run++;
    this.rows = [];
    this.events = [];
    this.truncated = false;
    this.mj.mj_forward(this.model, this.data);
    this.lastValid = this.state();
  }
  setTarget(i, rad, source = "input") {
    const j = this.joints[i];
    if (!Number.isFinite(rad) || rad < j.min || rad > j.max) return false;
    this.target[i] = rad;
    this.events.push({
      tick: this.tick,
      time: this.data.time,
      joint: i + 1,
      target_rad: rad,
      source,
    });
    // Bound event history too; per-step targets remain sufficient to replay the retained window.
    if (this.events.length > 30000) this.events.shift();
    return true;
  }
  step() {
    const before = this.state(),
      command = [...this.target];
    try {
      if (![...before.q, ...before.v, ...command].every(Number.isFinite))
        throw Error("步前状态或目标非有限");
      this.joints.forEach((j, i) => (this.data.ctrl[j.act] = command[i]));
      this.mj.mj_step(this.model, this.data);
      if (Math.abs(this.data.time - before.time - this.dt) > 1e-9)
        throw Error("仿真时钟异常");
      this.mj.mj_forward(this.model, this.data);
      const after = this.state();
      if (![...after.q, ...after.v, ...after.xyz].every(Number.isFinite))
        throw Error("步后状态非有限");
      this.tick++;
      after.tick = this.tick;
      const row = {
        ...after,
        target: command,
        command_time_s: before.time,
        state_time_s: after.time,
        checkpoint: {
          q: before.q,
          v: before.v,
          time: before.time,
          tick: before.tick,
        },
      };
      this.rows.push(row);
      if (this.rows.length > this.capacity) {
        this.rows.splice(0, this.rows.length - this.capacity);
        this.truncated = true;
      }
      this.lastValid = this.state();
      return row;
    } catch (e) {
      this.joints.forEach((j, i) => {
        this.data.qpos[j.q] = this.lastValid.q[i];
        this.data.qvel[j.v] = this.lastValid.v[i];
      });
      this.data.time = this.lastValid.time;
      this.mj.mj_forward(this.model, this.data);
      throw e;
    }
  }
  exportData() {
    const header = [
      "run_id",
      "tick",
      "command_time_s",
      "state_time_s",
      ...["target_rad", "actual_rad", "velocity_rad_s"].flatMap((n) =>
        this.joints.map((_, i) => `J${i + 1}_${n}`),
      ),
      "flange_x_m",
      "flange_y_m",
      "flange_z_m",
    ];
    return {
      csv:
        [
          header.join(","),
          ...this.rows.map((r) =>
            [
              r.run_id,
              r.tick,
              r.command_time_s,
              r.state_time_s,
              ...r.target,
              ...r.q,
              ...r.v,
              ...r.xyz,
            ].join(","),
          ),
        ].join("\n") + "\n",
      config: {
        model: "fr3-browser.xml",
        model_sha256: MODEL_SHA256,
        mujoco_js: "4.2.0",
        dt_s: this.dt,
        run_id: this.run,
        initial_q_rad: this.initial,
        initial_velocity_rad_s: Array(7).fill(0),
        initial_time_s: 0,
        joint_order: this.joints.map((j) => j.name),
        gravity: [...this.model.opt.gravity],
        events: this.events,
        truncated: this.truncated,
        retained_steps: this.rows.length,
        window_s: this.rows.length
          ? [this.rows[0].command_time_s, this.rows.at(-1).state_time_s]
          : [0, 0],
        replay_start: this.rows.length
          ? {
              q: this.rows[0].tick === 1 ? this.initial : null,
              note: "For truncated data use checkpoint.",
              checkpoint: this.rows[0].checkpoint,
            }
          : null,
      },
    };
  }
}
