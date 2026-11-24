/**
 * One motor axis: moves toward a target with a speed limit and an acceleration limit, and brakes
 * in time to stop exactly at the target (trapezoidal profile). It can never jump, flick or snap:
 * position changes by at most vmax*dt per step and speed by at most amax*dt.
 */
export interface Axis {
  pos: number;
  vel: number;
}

export interface MotorLimits {
  vmax: number;
  amax: number;
}

export function stepAxis(a: Axis, target: number, lim: MotorLimits, dt: number) {
  const err = target - a.pos;
  const e = Math.abs(err);
  // fastest speed from which a fixed-step brake at amax still stops at the target:
  // v*dt + v^2/(2a) <= e  ->  v = a*(-dt + sqrt(dt^2 + 2e/a))
  const vBrake = lim.amax * (-dt + Math.sqrt(dt * dt + (2 * e) / lim.amax));
  const vWant = Math.sign(err) * Math.min(lim.vmax, vBrake);
  const dv = Math.max(-lim.amax * dt, Math.min(lim.amax * dt, vWant - a.vel));
  const v = Math.max(-lim.vmax, Math.min(lim.vmax, a.vel + dv));
  const p = a.pos + v * dt;
  if (err !== 0 && (target - p) * err <= 0 && Math.abs(v) <= lim.amax * dt + 1e-12) {
    // final step lands exactly on the target and stops
    a.pos = target;
    a.vel = 0;
  } else {
    a.pos = p;
    a.vel = v;
  }
  return a;
}

/** Stop an axis as a motor would when it stalls against an obstacle. */
export function stall(a: Axis) {
  a.vel = 0;
}
