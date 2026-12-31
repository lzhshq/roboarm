export const defaultStiffness = 120;
export const defaultDamping = 12;
export const degreesPerRadian = 180 / Math.PI;

export function impedanceTorque({ qpos, qvel }, target, stiffness, damping) {
  return target.map((position, joint) =>
    stiffness * (position - qpos[joint]) - damping * qvel[joint]);
}
