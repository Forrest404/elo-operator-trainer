/** The settings the trigger motor's torque is worked out from (see HAPTICS in config.ts). */
export interface TorqueRange {
  freeVolts: number;
  maxVolts: number;
  curve: number;
}

const clamp01 = (v: number) => Math.min(1, Math.max(0, v));

/**
 * Maximum torque (motor volts) for a claw squeeze of 0..1: the free level while the claw holds
 * nothing, the maximum at a full press, and in between it follows squeeze to the power `curve`
 * (1 = a straight line, below 1 = more of the torque arrives early in the press).
 */
export function torqueFor(squeeze: number, c: TorqueRange): number {
  const s = Number.isNaN(squeeze) ? 0 : clamp01(squeeze);
  const held = c.curve > 0 && c.curve !== 1 ? Math.pow(s, c.curve) : s;
  return c.freeVolts + (c.maxVolts - c.freeVolts) * held;
}

/** A value being eased towards a target: where it is and how fast it is moving. */
export interface Eased {
  value: number;
  rate: number;
}

/**
 * One step of a critically damped follower: `st.value` moves towards `target`, starting and stopping
 * gently (no sudden change of speed), never overshooting, and landing exactly on the target.
 * `time` (s) is roughly how long it lags a steady ramp; most of a step is done in twice that.
 */
export function ease(st: Eased, target: number, dt: number, time: number): number {
  if (!(time > 0) || !(dt > 0)) {
    st.value = target;
    st.rate = 0;
    return target;
  }
  const w = 2 / time;
  const x = w * dt;
  const decay = 1 / (1 + x + 0.48 * x * x + 0.235 * x * x * x);
  const gap = st.value - target;
  const temp = (st.rate + w * gap) * dt;
  st.rate = (st.rate - w * temp) * decay;
  let v = target + (gap + temp) * decay;
  // never past the target, and stop on it once close enough not to matter
  if ((gap > 0) !== (v - target > 0) || Math.abs(v - target) < 0.002) {
    v = target;
    st.rate = 0;
  }
  st.value = v;
  return v;
}
