/** The settings the trigger motor's torque is worked out from (see HAPTICS in config.ts). */
export interface TorqueRange {
  freeVolts: number;
  maxVolts: number;
  deadband: number;
}

const clamp01 = (v: number) => Math.min(1, Math.max(0, v));

/**
 * Maximum torque (motor volts) for a claw squeeze of 0..1: the free level while the claw holds
 * nothing, rising in a straight line to the maximum at the hardest squeeze.
 */
export function torqueFor(squeeze: number, c: TorqueRange): number {
  const s = Number.isNaN(squeeze) ? 0 : clamp01(squeeze);
  const held = clamp01((s - c.deadband) / (1 - c.deadband));
  return c.freeVolts + (c.maxVolts - c.freeVolts) * held;
}

/** One step of a simple low-pass: `prev` moves towards `x` with time constant `tau` (s). */
export function smooth(prev: number, x: number, dt: number, tau: number): number {
  if (!(tau > 0) || !(dt > 0)) return x;
  return prev + (x - prev) * (1 - Math.exp(-dt / tau));
}
