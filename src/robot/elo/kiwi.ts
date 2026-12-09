import { BASE, SERVO } from '../../config';
import type { MjWorld } from '../../physics/mujoco/MjWorld';
import { ELO, WHEELS, joint } from './model';
import { motorOf, motorSlots } from './motors';

/**
 * The base: three omni wheels 120 degrees apart ("kiwi drive"). Each wheel is driven about its
 * axle by its own motor and rolls freely across it on its rollers, so the base can go any way and
 * turn at once. In the physics each wheel is a ball on a ball joint: its motor, rotor inertia and
 * gear friction act about the axle only, and the other two directions are the rollers.
 */

/** How the base moves, in its own frame: metres a second ahead and to the right, radians a second turning left. */
export interface Twist {
  forward: number;
  right: number;
  turn: number;
}

const R = ELO.wheels.radius;

/** One row per wheel: wheel speed (rad/s about its axle) = row . [forward, right, turn]. */
const ROWS: number[][] = WHEELS.map((name) => {
  const j = joint(name);
  const [ax, , az] = j.axis;
  const [px, , pz] = j.pos;
  // a wheel turning forwards about its axle rolls along axle x up
  const tx = -az;
  const tz = ax;
  // forward is -z; turning left about up carries a point at (px, pz) along (pz, -px)
  return [-tz / R, tx / R, (tx * pz - tz * px) / R];
});

function inverse3(m: number[][]): number[][] {
  const [[a, b, c], [d, e, f], [g, h, i]] = m;
  const A = e * i - f * h;
  const B = -(d * i - f * g);
  const C = d * h - e * g;
  const det = a * A + b * B + c * C;
  return [
    [A / det, -(b * i - c * h) / det, (b * f - c * e) / det],
    [B / det, (a * i - c * g) / det, -(a * f - c * d) / det],
    [C / det, -(a * h - b * g) / det, (a * e - b * d) / det],
  ];
}
const BACK = inverse3(ROWS);

/** The speed each wheel must turn at (rad/s; front, right, left) for the base to move this way. */
export function wheelSpeeds(t: Twist): number[] {
  return ROWS.map((r) => r[0] * t.forward + r[1] * t.right + r[2] * t.turn);
}

/** How the base moves when its wheels turn at these speeds without slipping. */
export function twistOf(speeds: number[]): Twist {
  const [forward, right, turn] = BACK.map((r) => r[0] * speeds[0] + r[1] * speeds[1] + r[2] * speeds[2]);
  return { forward, right, turn };
}

/**
 * The fastest a wheel is ever asked to turn (rad/s): what its motor reaches on the supply voltage
 * against its own gear friction, less a margin, so that a wheel that falls a little behind can
 * still catch up and the base does not veer.
 */
export const WHEEL_TOP = (() => {
  const m = motorOf(WHEELS[0]);
  return m.no_load * (1 - m.friction / m.stall) * (1 - SERVO.wheelMargin);
})();

/** Top speed straight ahead and sideways (m/s) and turning on the spot (rad/s). */
export const TOP = {
  forward: WHEEL_TOP / Math.max(...ROWS.map((r) => Math.abs(r[0]))),
  sideways: WHEEL_TOP / Math.max(...ROWS.map((r) => Math.abs(r[1]))),
  turn: WHEEL_TOP / Math.max(...ROWS.map((r) => Math.abs(r[2]))),
};

/** The same motion, slowed down as a whole if any wheel would have to turn faster than it can. */
export function limitTwist(t: Twist): Twist {
  const fastest = Math.max(...wheelSpeeds(t).map(Math.abs));
  if (fastest <= WHEEL_TOP) return t;
  const k = WHEEL_TOP / fastest;
  return { forward: t.forward * k, right: t.right * k, turn: t.turn * k };
}

/** The three wheels of a robot in a physics world. */
export class KiwiDrive {
  /** how far each wheel has turned about its axle (rad; front, right, left), for drawing the wheels */
  readonly angle = [0, 0, 0];
  private readonly qadr: number[] = [];
  private readonly dof: number[] = [];
  private readonly slot: number[] = [];
  /** the motion being asked of the wheels right now: it moves towards what the operator wants at the allowed acceleration */
  private readonly ref: Twist = { forward: 0, right: 0, turn: 0 };
  /** standing still: the wheel angles being held */
  private hold: number[] | null = null;

  constructor(private readonly w: MjWorld) {
    for (const name of WHEELS) {
      const j = w.jointId(name);
      const dof = w.jointDofAdr(j);
      this.qadr.push(w.jointQposAdr(j));
      this.dof.push(dof);
      this.slot.push(motorSlots(w, name).adr);
      // A ball joint turns three ways, about the wheel's own axes, and x is the axle. The motor's
      // rotor and gears belong to the axle alone; the other two ways are the rollers, which have
      // neither.
      for (const k of [1, 2]) {
        w.model.dof_armature[dof + k] = 0;
        w.model.dof_frictionloss[dof + k] = 0;
      }
    }
    w.beforeStep(() => this.settle());
  }

  /**
   * Call every step with the motion wanted. The base picks up and loses speed at the allowed
   * acceleration (a jerk would tip the robot or spin its wheels), and a motion no wheel can keep
   * up with is slowed as a whole, so it still goes the way it was pointed.
   */
  drive(want: Twist, dt: number) {
    const to = limitTwist(want);
    const r = this.ref;
    const ef = to.forward - r.forward;
    const er = to.right - r.right;
    const e = Math.hypot(ef, er);
    const k = e > BASE.accel * dt ? (BASE.accel * dt) / e : 1;
    r.forward += ef * k;
    r.right += er * k;
    const et = to.turn - r.turn;
    r.turn += Math.max(-BASE.turnAccel * dt, Math.min(BASE.turnAccel * dt, et));
    const s = wheelSpeeds(r);
    if (r.forward === 0 && r.right === 0 && r.turn === 0) {
      // Standing still, each wheel holds the angle it stopped at, as a servo does: a push turns
      // the wheels a little and they turn back, up to what the motors and the grip can give.
      this.settle();
      this.hold ??= [...this.angle];
      for (let i = 0; i < s.length; i++) s[i] = Math.max(-WHEEL_TOP, Math.min(WHEEL_TOP, SERVO.wheelHold * (this.hold[i] - this.angle[i])));
    } else this.hold = null;
    for (let i = 0; i < s.length; i++) this.w.ctrl[this.slot[i]] = s[i];
  }

  /** Stand still at once, asking for nothing: for putting the robot back at its start. */
  stop() {
    this.settle();
    this.ref.forward = this.ref.right = this.ref.turn = 0;
    this.hold = null;
    for (let i = 0; i < this.dof.length; i++) {
      for (let k = 0; k < 3; k++) this.w.qvel[this.dof[i] + k] = 0;
      this.w.ctrl[this.slot[i]] = 0;
    }
  }

  /** The motion being asked of the wheels right now. */
  asked(): Twist {
    return { ...this.ref };
  }

  /** How fast each wheel is turning about its axle right now (rad/s). */
  speeds(): number[] {
    return this.dof.map((d) => this.w.qvel[d]);
  }

  /** How the base is moving, going by its wheels (right as long as they are not slipping). */
  twist(): Twist {
    return twistOf(this.speeds());
  }

  /**
   * Before every step, stand each wheel back up on its axle. The ball that stands in for a wheel
   * tips over as it rolls across its axle, but a real omni wheel does not: only its rollers turn.
   * So the ball's turn is taken out again (it is round: nothing is seen to move), its spin is
   * kept, and the part of the turn that was about the axle is added to the wheel's count. This
   * keeps the wheel's own x axis on the axle, where its motor's inertia and friction act.
   */
  private settle() {
    const { qpos, qvel } = this.w;
    for (let i = 0; i < this.qadr.length; i++) {
      const a = this.qadr[i];
      const qw = qpos[a], qx = qpos[a + 1], qy = qpos[a + 2], qz = qpos[a + 3];
      if (qx === 0 && qy === 0 && qz === 0) continue;
      this.angle[i] += 2 * Math.atan2(qx, qw);
      // the spin, from the tipped ball's axes to the axes it is mounted in: v + 2 q x (q x v + w v)
      const d = this.dof[i];
      const vx = qvel[d], vy = qvel[d + 1], vz = qvel[d + 2];
      const cx = qy * vz - qz * vy + qw * vx;
      const cy = qz * vx - qx * vz + qw * vy;
      const cz = qx * vy - qy * vx + qw * vz;
      qvel[d] = vx + 2 * (qy * cz - qz * cy);
      qvel[d + 1] = vy + 2 * (qz * cx - qx * cz);
      qvel[d + 2] = vz + 2 * (qx * cy - qy * cx);
      qpos[a] = 1;
      qpos[a + 1] = 0;
      qpos[a + 2] = 0;
      qpos[a + 3] = 0;
    }
  }
}
