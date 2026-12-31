export const jointNames = Array.from({ length: 7 }, (_, i) => `fr3_joint${i + 1}`);

export async function createPlant(mujoco, xml, readMesh, profile) {
  const vfs = new mujoco.MjVFS();
  let model;
  try {
    const names = [...new Set([...xml.matchAll(/<mesh\b[^>]*\bfile="([^"]+)"/g)].map((match) => match[1]))];
    const assets = await Promise.all(names.map(async (name) => [name, await readMesh(name)]));
    for (const [name, bytes] of assets) vfs.addBuffer(`assets/${name}`, bytes);
    model = mujoco.MjModel.from_xml_string(xml.replace(/\bmeshdir="[^"]+"/, 'meshdir="assets"'), vfs);
  } finally {
    vfs.delete();
  }
  return new TorquePlant(mujoco, model, profile);
}

class TorquePlant {
  constructor(mujoco, model, profile) {
    this.mujoco = mujoco;
    this.model = model;
    this.data = new mujoco.MjData(model);
    this.gravityData = new mujoco.MjData(model);
    this.home = model.key('home').id;
    this.dt = profile.timestep_s;
    this.static = profile.static_friction_nm;
    this.dynamic = profile.dynamic_friction_nm;
    this.delay = Array.from({ length: profile.command_delay.first_nonzero_output_step_zero_based }, () => new Float64Array(7));
    this.limits = jointNames.map((name, index) => {
      const joint = model.jnt(name);
      const actuator = model.actuator(name);
      if (joint.qposadr !== index || joint.dofadr !== index || actuator.id !== index) {
        throw new Error(`Unexpected coordinate order for ${name}`);
      }
      return Array.from(actuator.ctrlrange);
    });
    if (model.nq !== 7 || model.nv !== 7 || model.nu !== 7 || model.opt.timestep !== this.dt
        || !this.delay.length) throw new Error('Unexpected FR3 dynamics profile');
    this.staticMode = new Uint8Array(7);
    this.dry = new Float64Array(7);
    this.frictionType = mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF.value;
    this.reset();
  }

  reset() {
    const { mujoco, model, data } = this;
    mujoco.mj_resetDataKeyframe(model, data, this.home);
    this.tick = 0;
    for (const buffer of this.delay) buffer.fill(0);
    this.staticMode.fill(1);
    this.dry.fill(0);
    model.dof_frictionloss.set(this.dynamic);
    mujoco.mj_forward(model, data);
    this.gravityHold = Float64Array.from(data.qfrc_bias);
  }

  readDryTorque() {
    const { data, dry, frictionType } = this;
    const { efc_type: type, efc_id: id, efc_force: force } = data;
    dry.fill(0);
    for (let i = 0; i < data.nefc; i++) {
      if (type[i] === frictionType) dry[id[i]] += force[i];
    }
  }

  gravityTorque() {
    const { mujoco, model, gravityData } = this;
    gravityData.qpos.set(this.data.qpos);
    mujoco.mj_fwdPosition(model, gravityData);
    mujoco.mj_fwdVelocity(model, gravityData);
    return gravityData.qfrc_bias;
  }

  step(command, { compensateGravity = false, externalTorque } = {}) {
    if (command.length !== 7 || !command.every(Number.isFinite)) throw new Error('力矩指令必须包含七个有限数值');
    if (externalTorque && (externalTorque.length !== 7 || !externalTorque.every(Number.isFinite))) {
      throw new Error('外加力矩必须包含七个有限数值');
    }
    const { mujoco, model, data, staticMode, dry } = this;
    let requested = command;
    if (compensateGravity) {
      const gravity = this.gravityTorque();
      if (this.tick === 0) {
        // Start from a settled gravity hold while keeping new commands delayed.
        for (const buffer of this.delay) buffer.set(gravity);
      }
      requested = Float64Array.from(gravity, (torque, joint) => torque + command[joint]);
    }
    const slot = this.delay[this.tick % this.delay.length];
    data.ctrl.set(slot);
    slot.set(requested);
    if (externalTorque) data.qfrc_applied.set(externalTorque);
    else data.qfrc_applied.fill(0);
    this.staticMode.fill(1);
    const limits = model.dof_frictionloss;
    // As in the native runner, release a joint when the static solve saturates.
    for (let pass = 0; pass <= 7; pass++) {
      for (let joint = 0; joint < 7; joint++) {
        limits[joint] = staticMode[joint] ? this.static[joint] : this.dynamic[joint];
      }
      mujoco.mj_forward(model, data);
      this.readDryTorque();
      let released = false;
      for (let joint = 0; joint < 7; joint++) {
        if (staticMode[joint] && Math.abs(dry[joint]) >= this.static[joint] - 1e-6) {
          staticMode[joint] = 0;
          released = true;
        }
      }
      if (!released) break;
    }
    mujoco.mj_step(model, data);
    this.readDryTorque();
    this.tick++;
    if (!data.qpos.every(Number.isFinite) || !data.qvel.every(Number.isFinite)
        || Math.abs(data.time - this.tick * this.dt) > 1e-6) {
      throw new Error('仿真出现数值异常，请复位后重试');
    }
    return requested;
  }

  sample(command) {
    const { data } = this;
    return [data.time, ...command, ...data.qfrc_actuator, ...data.qpos, ...data.qvel, ...data.qacc,
      ...this.dry, ...this.staticMode];
  }
}
