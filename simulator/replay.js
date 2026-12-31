export const replaySteps = 1200;

// Hold, apply a small load, then drive J1–J4 in both directions.
export function replayCommand(step, hold) {
  const pulse = step >= 160 && step < 320 ? 0.3 : 0;
  const sine = step >= 360 && step < 1060 ? Math.sin(2 * Math.PI * (step - 360) / 350) : 0;
  return Float64Array.from(hold, (torque, joint) => torque + (joint < 4 ? pulse + 4.8 * sine : 0));
}
