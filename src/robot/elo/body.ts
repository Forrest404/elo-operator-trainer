import { BODY, SERVO } from '../../config';
import type { MjWorld } from '../../physics/mujoco/MjWorld';
import { stepAxis, type Axis, type MotorLimits } from '../MotorProfile';
import { ELO, joint } from './model';
import { LIFT_ACTUATOR, LIFT_JOINTS, LIFT_LEAD, motorOf, motorSlots } from './motors';

/**
 * The robot's body between the base and the arms: the lifting column, the hip that leans the
 * torso, and the neck. Each is told where to be through a set-point that moves the way its motor
 * does (a top speed, a gentle start and stop) and never runs far ahead of the joint itself, so a
 * motor stopped by something presses instead of winding up.
 *
 * `lift` is how far the column is extended (m, both stages together). `lean` is how far the torso
 * leans forward (rad): the hip joint turns the other way round (positive leans back), which is
 * the only place that matters. `pan` is positive to the left, `tilt` positive up.
 */
export interface BodyPose {
  lift: number;
  lean: number;
  pan: number;
  tilt: number;
}
export type BodyAxis = keyof BodyPose;
export const BODY_AXES: BodyAxis[] = ['lift', 'lean', 'pan', 'tilt'];

const range = (name: string): [number, number] => {
  const r = joint(name).range;
  if (!r) throw new Error(`${name} has no range`);
  return [r[0], r[1]];
};

/** How far each can go. */
export const BODY_RANGE: Record<BodyAxis, [number, number]> = {
  lift: [0, +LIFT_JOINTS.reduce((sum, name) => sum + range(name)[1] - range(name)[0], 0).toFixed(6)],
  // the hip could fold much further, and backwards; the operator only ever leans it forward
  lean: [0, Math.min(BODY.lean.max, -range('hip')[0])],
  pan: range('pan'),
  tilt: range('tilt'),
};

/** The fastest each set-point moves: the controller's setting, and never more than the motor does with a load on it. */
export const BODY_SPEED: Record<BodyAxis, number> = {
  lift: ELO.lift.speed,
  lean: Math.min(BODY.lean.speed, SERVO.speedShare * motorOf('hip').no_load),
  pan: Math.min(BODY.head.speed, SERVO.speedShare * motorOf('pan').no_load),
  tilt: Math.min(BODY.head.speed, SERVO.speedShare * motorOf('tilt').no_load),
};

const LIMITS: Record<BodyAxis, MotorLimits> = {
  lift: { vmax: BODY_SPEED.lift, amax: BODY.lift.accel },
  lean: { vmax: BODY_SPEED.lean, amax: BODY.lean.accel },
  pan: { vmax: BODY_SPEED.pan, amax: BODY.head.accel },
  tilt: { vmax: BODY_SPEED.tilt, amax: BODY.head.accel },
};

/** Where the body stands before the operator takes over. */
export const BODY_REST: BodyPose = { lift: BODY.lift.rest, lean: 0, pan: 0, tilt: 0 };

const clamp = (v: number, lo: number, hi: number) => Math.max(lo, Math.min(hi, v));

/**
 * Where a set-point that was at `from` and is asked to go to `to` may really go, with its joint
 * at `at`: going on, no further ahead of the joint than `lead`; and it gives way when the joint is
 * forced further than `hold` from it.
 */
export function heldBack(from: number, to: number, at: number, lead: number, hold = lead): number {
  if (to > from) to = Math.min(to, Math.max(from, at + lead));
  else if (to < from) to = Math.max(to, Math.min(from, at - lead));
  return clamp(to, at - hold, at + hold);
}

/**
 * Move a set-point towards a target like a motor would, but never further than `lead` ahead of
 * where the joint really is: a motor that cannot get there presses with what that much lead is
 * worth, and no more. Returns true while it is being held back.
 *
 * `hold` is how far the joint can be forced away from a set-point before the set-point gives way
 * and goes with it. For a servo that is the same distance as `lead`. For a screw it is more: it
 * holds harder standing still than it can push.
 */
export function follow(sp: Axis, target: number, at: number, lim: MotorLimits, lead: number, dt: number, hold = lead): boolean {
  const from = sp.pos;
  stepAxis(sp, target, lim, dt);
  const to = heldBack(from, sp.pos, at, lead, hold);
  if (to === sp.pos) return false;
  sp.pos = to;
  sp.vel = 0;
  return true;
}

/** A set-point counts as held back for this long (s) after the last time it was: one that is creeping is stopped every few steps. */
const HELD_FOR = 0.1;

export class BodyDrive {
  private readonly axis: Record<BodyAxis, Axis> = { lift: { pos: 0, vel: 0 }, lean: { pos: 0, vel: 0 }, pan: { pos: 0, vel: 0 }, tilt: { pos: 0, vel: 0 } };
  /** which set-points are being held back by their joint (the motor has stalled, or is pressing on something) */
  readonly held: Record<BodyAxis, boolean> = { lift: false, lean: false, pan: false, tilt: false };
  private readonly free: Record<BodyAxis, number> = { lift: Infinity, lean: Infinity, pan: Infinity, tilt: Infinity };
  private readonly qadr: Record<'hip' | 'pan' | 'tilt', number>;
  private readonly dadr: Record<'hip' | 'pan' | 'tilt', number>;
  private readonly slot: Record<'hip' | 'pan' | 'tilt', number>;
  private readonly liftQ: number[];
  private readonly liftD: number[];
  private readonly liftSlot: number;
  private readonly at: BodyPose = { lift: 0, lean: 0, pan: 0, tilt: 0 };

  constructor(private readonly w: MjWorld) {
    const names = ['hip', 'pan', 'tilt'] as const;
    this.qadr = Object.fromEntries(names.map((n) => [n, w.jointQposAdr(w.jointId(n))])) as BodyDrive['qadr'];
    this.dadr = Object.fromEntries(names.map((n) => [n, w.jointDofAdr(w.jointId(n))])) as BodyDrive['dadr'];
    this.slot = Object.fromEntries(names.map((n) => [n, motorSlots(w, n).adr])) as BodyDrive['slot'];
    this.liftQ = LIFT_JOINTS.map((n) => w.jointQposAdr(w.jointId(n)));
    this.liftD = LIFT_JOINTS.map((n) => w.jointDofAdr(w.jointId(n)));
    this.liftSlot = w.model.actuator_ctrladr[w.actuatorId(LIFT_ACTUATOR)];
    this.place(this.read());
  }

  /** Where the servos are being told to be. */
  get set(): BodyPose {
    const a = this.axis;
    return { lift: a.lift.pos, lean: a.lean.pos, pan: a.pan.pos, tilt: a.tilt.pos };
  }

  /** Where the body really is. */
  read(out: BodyPose = { lift: 0, lean: 0, pan: 0, tilt: 0 }): BodyPose {
    const q = this.w.qpos;
    out.lift = this.liftQ.reduce((sum, adr) => sum + q[adr], 0);
    out.lean = -q[this.qadr.hip];
    out.pan = q[this.qadr.pan];
    out.tilt = q[this.qadr.tilt];
    return out;
  }

  /**
   * One control step: move each set-point towards where it is wanted and tell the motors.
   * `touching` says the torso or head is resting on something, which makes the hip gentle: it
   * keeps a light touch instead of shoving with all it has.
   */
  step(want: BodyPose, dt: number, touching = false) {
    const at = this.read(this.at);
    const L = BODY.lead;
    for (const k of BODY_AXES) {
      const lead = k === 'lift' ? LIFT_LEAD.drive : k === 'lean' ? (touching ? BODY.touchLead.lean : L.lean) : L.head;
      const hold = k === 'lift' ? LIFT_LEAD.hold : lead;
      const stopped = follow(this.axis[k], clamp(want[k], BODY_RANGE[k][0], BODY_RANGE[k][1]), at[k], LIMITS[k], lead, dt, hold);
      this.free[k] = stopped ? 0 : this.free[k] + dt;
      this.held[k] = this.free[k] < HELD_FOR;
    }
    this.write();
  }

  private write() {
    const c = this.w.ctrl;
    const a = this.axis;
    c[this.liftSlot] = a.lift.pos;
    c[this.slot.hip] = -a.lean.pos;
    c[this.slot.hip + 1] = -a.lean.vel;
    c[this.slot.pan] = a.pan.pos;
    c[this.slot.pan + 1] = a.pan.vel;
    c[this.slot.tilt] = a.tilt.pos;
    c[this.slot.tilt + 1] = a.tilt.vel;
  }

  /** Put the joints and their set-points at a pose, at rest (the start, a reset, tests). Call the world's forward() afterwards if positions are read before the next step. */
  place(pose: BodyPose) {
    const q = this.w.qpos;
    const v = this.w.qvel;
    const p: BodyPose = { ...pose };
    for (const k of BODY_AXES) p[k] = clamp(pose[k], BODY_RANGE[k][0], BODY_RANGE[k][1]);
    for (const adr of this.liftQ) q[adr] = p.lift / this.liftQ.length;
    for (const adr of this.liftD) v[adr] = 0;
    q[this.qadr.hip] = -p.lean;
    q[this.qadr.pan] = p.pan;
    q[this.qadr.tilt] = p.tilt;
    for (const n of ['hip', 'pan', 'tilt'] as const) v[this.dadr[n]] = 0;
    for (const k of BODY_AXES) {
      this.axis[k].pos = p[k];
      this.axis[k].vel = 0;
      this.held[k] = false;
      this.free[k] = Infinity;
    }
    this.write();
  }
}
