import * as THREE from 'three';
import { ARM, SERVO } from '../../config';
import { ELO, SIDES, joint, type Side } from './model';
import { motorOf } from './motors';

/**
 * Where each arm puts its wrist, and which joint angles put it where it is wanted.
 *
 * Everything here is in the torso's frame: the robot's own frame in the CAD pose (X right, Y up,
 * forward along -Z, origin on the floor under the base), which the torso carries with it when the
 * lift rises or the hip leans. The "wrist" is the last link (the gripper's body): its origin is on
 * joint 7 and in the CAD pose its axes are the robot's, with the gripper pointing along -Y.
 *
 * An arm has seven joints and a wrist pose needs six numbers, so one motion is spare: the elbow can
 * swing round the line from shoulder to wrist without moving the hand. The solver spends it on
 * keeping the arm near its rest posture.
 */
export interface Pose {
  pos: THREE.Vector3;
  quat: THREE.Quaternion;
}

const N = 7;

/** Rotation vector (axis x angle, rad) of a rotation matrix (row-major 3x3). */
function rotationVector(E: ArrayLike<number>, out: Float64Array, at: number) {
  // to a quaternion with w >= 0 (the short way round), then to axis x angle
  const tr = E[0] + E[4] + E[8];
  let w: number, x: number, y: number, z: number;
  if (tr > 0) {
    const s = 2 * Math.sqrt(tr + 1);
    w = s / 4; x = (E[7] - E[5]) / s; y = (E[2] - E[6]) / s; z = (E[3] - E[1]) / s;
  } else if (E[0] > E[4] && E[0] > E[8]) {
    const s = 2 * Math.sqrt(1 + E[0] - E[4] - E[8]);
    w = (E[7] - E[5]) / s; x = s / 4; y = (E[1] + E[3]) / s; z = (E[2] + E[6]) / s;
  } else if (E[4] > E[8]) {
    const s = 2 * Math.sqrt(1 + E[4] - E[0] - E[8]);
    w = (E[2] - E[6]) / s; x = (E[1] + E[3]) / s; y = s / 4; z = (E[5] + E[7]) / s;
  } else {
    const s = 2 * Math.sqrt(1 + E[8] - E[0] - E[4]);
    w = (E[3] - E[1]) / s; x = (E[2] + E[6]) / s; y = (E[5] + E[7]) / s; z = s / 4;
  }
  if (w < 0) { w = -w; x = -x; y = -y; z = -z; }
  const v = Math.hypot(x, y, z);
  const k = v < 1e-12 ? 2 : (2 * Math.atan2(v, w)) / v;
  out[at] = x * k;
  out[at + 1] = y * k;
  out[at + 2] = z * k;
}

/** Solve the 6x6 system A y = b in place (A symmetric, positive definite). Returns the smallest pivot met. */
function solve6(A: Float64Array, b: Float64Array): number {
  let least = Infinity;
  // Cholesky: A = L L'
  for (let j = 0; j < 6; j++) {
    let d = A[j * 6 + j];
    for (let k = 0; k < j; k++) d -= A[j * 6 + k] * A[j * 6 + k];
    d = Math.sqrt(Math.max(d, 1e-300));
    least = Math.min(least, d);
    A[j * 6 + j] = d;
    for (let i = j + 1; i < 6; i++) {
      let s = A[i * 6 + j];
      for (let k = 0; k < j; k++) s -= A[i * 6 + k] * A[j * 6 + k];
      A[i * 6 + j] = s / d;
    }
  }
  for (let i = 0; i < 6; i++) {
    let s = b[i];
    for (let k = 0; k < i; k++) s -= A[i * 6 + k] * b[k];
    b[i] = s / A[i * 6 + i];
  }
  for (let i = 5; i >= 0; i--) {
    let s = b[i];
    for (let k = i + 1; k < 6; k++) s -= A[k * 6 + i] * b[k];
    b[i] = s / A[i * 6 + i];
  }
  return least;
}

export class ArmKinematics {
  /** the seven joints, shoulder first, with their limits (rad) and the fastest each is asked to turn (rad/s) */
  readonly joints: string[];
  readonly lower: number[];
  readonly upper: number[];
  readonly speed: number[];
  /** the posture the arm rests in, and leans towards with its spare motion */
  rest: number[] = [0, 0, 0, 0, 0, 0, 0];

  // each joint's line in the CAD pose: a point on it and its direction
  private readonly p0 = new Float64Array(N * 3);
  private readonly a0 = new Float64Array(N * 3);
  // ...and as the joints before it have moved it; R, t carry a point of the wrist from the CAD pose to where it is now
  private readonly pt = new Float64Array(N * 3);
  private readonly ax = new Float64Array(N * 3);
  private readonly R = new Float64Array(9);
  private readonly t = new Float64Array(3);
  private readonly wrist = new Float64Array(3);
  private readonly J = new Float64Array(6 * N);
  // scratch for the solver
  private readonly Js = new Float64Array(6 * N);
  private readonly A = new Float64Array(36);
  private readonly A0 = new Float64Array(36);
  private readonly y = new Float64Array(6);
  private readonly e = new Float64Array(6);
  private readonly rem = new Float64Array(6);
  private readonly z = new Float64Array(N);
  private readonly d = new Float64Array(N);
  private readonly fixed = new Float64Array(N);
  private readonly free: boolean[] = new Array(N).fill(true);
  private readonly Rt = new Float64Array(9);
  private readonly E = new Float64Array(9);
  private readonly m4 = new THREE.Matrix4();

  constructor(readonly side: Side) {
    this.joints = [...ELO.arms[side].joints];
    if (this.joints.length !== N) throw new Error(`the ${side} arm should have ${N} joints`);
    this.lower = [];
    this.upper = [];
    this.speed = [];
    this.joints.forEach((name, i) => {
      const j = joint(name);
      if (!j.range) throw new Error(`${name} has no limits`);
      this.lower.push(j.range[0]);
      this.upper.push(j.range[1]);
      this.speed.push(SERVO.speedShare * motorOf(name).no_load);
      const n = Math.hypot(...j.axis);
      for (let k = 0; k < 3; k++) {
        this.p0[i * 3 + k] = j.pos[k];
        this.a0[i * 3 + k] = j.axis[k] / n;
      }
    });
  }

  /** Work out where every joint line and the wrist are for these joint angles. */
  private kin(q: ArrayLike<number>) {
    const { R, t, p0, a0, pt, ax } = this;
    R.fill(0);
    R[0] = R[4] = R[8] = 1;
    t.fill(0);
    for (let i = 0; i < N; i++) {
      const o = i * 3;
      // this joint's line, carried along by the joints before it
      const ux = R[0] * a0[o] + R[1] * a0[o + 1] + R[2] * a0[o + 2];
      const uy = R[3] * a0[o] + R[4] * a0[o + 1] + R[5] * a0[o + 2];
      const uz = R[6] * a0[o] + R[7] * a0[o + 1] + R[8] * a0[o + 2];
      const px = R[0] * p0[o] + R[1] * p0[o + 1] + R[2] * p0[o + 2] + t[0];
      const py = R[3] * p0[o] + R[4] * p0[o + 1] + R[5] * p0[o + 2] + t[1];
      const pz = R[6] * p0[o] + R[7] * p0[o + 1] + R[8] * p0[o + 2] + t[2];
      ax[o] = ux; ax[o + 1] = uy; ax[o + 2] = uz;
      pt[o] = px; pt[o + 1] = py; pt[o + 2] = pz;
      // turn everything beyond it by q about that line: R <- Q R, t <- Q (t - p) + p
      const c = Math.cos(q[i]), s = Math.sin(q[i]), v = 1 - c;
      const q00 = c + ux * ux * v, q01 = ux * uy * v - uz * s, q02 = ux * uz * v + uy * s;
      const q10 = uy * ux * v + uz * s, q11 = c + uy * uy * v, q12 = uy * uz * v - ux * s;
      const q20 = uz * ux * v - uy * s, q21 = uz * uy * v + ux * s, q22 = c + uz * uz * v;
      for (let k = 0; k < 3; k++) {
        const r0 = R[k], r1 = R[3 + k], r2 = R[6 + k];
        R[k] = q00 * r0 + q01 * r1 + q02 * r2;
        R[3 + k] = q10 * r0 + q11 * r1 + q12 * r2;
        R[6 + k] = q20 * r0 + q21 * r1 + q22 * r2;
      }
      const dx = t[0] - px, dy = t[1] - py, dz = t[2] - pz;
      t[0] = q00 * dx + q01 * dy + q02 * dz + px;
      t[1] = q10 * dx + q11 * dy + q12 * dz + py;
      t[2] = q20 * dx + q21 * dy + q22 * dz + pz;
    }
    // the wrist is on joint 7's line, which its own turning does not move
    const w = (N - 1) * 3;
    this.wrist[0] = pt[w];
    this.wrist[1] = pt[w + 1];
    this.wrist[2] = pt[w + 2];
  }

  /** The wrist's pose for these joint angles. */
  fk(q: ArrayLike<number>, out: Pose = { pos: new THREE.Vector3(), quat: new THREE.Quaternion() }): Pose {
    this.kin(q);
    const R = this.R;
    out.pos.set(this.wrist[0], this.wrist[1], this.wrist[2]);
    out.quat.setFromRotationMatrix(this.m4.set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1));
    return out;
  }

  /** Where the elbow (joint 4) is for these joint angles. */
  elbow(q: ArrayLike<number>, out = new THREE.Vector3()) {
    this.kin(q);
    return out.set(this.pt[9], this.pt[10], this.pt[11]);
  }

  /**
   * How the wrist moves per radian of each joint: six rows (x, y, z of its position, then of its
   * turning), seven columns, row by row. Valid until the next call.
   */
  jacobian(q: ArrayLike<number>): Float64Array {
    this.kin(q);
    this.fillJacobian();
    return this.J;
  }

  private fillJacobian() {
    const { J, ax, pt, wrist } = this;
    for (let i = 0; i < N; i++) {
      const o = i * 3;
      const rx = wrist[0] - pt[o], ry = wrist[1] - pt[o + 1], rz = wrist[2] - pt[o + 2];
      J[i] = ax[o + 1] * rz - ax[o + 2] * ry;
      J[N + i] = ax[o + 2] * rx - ax[o] * rz;
      J[2 * N + i] = ax[o] * ry - ax[o + 1] * rx;
      J[3 * N + i] = ax[o];
      J[4 * N + i] = ax[o + 1];
      J[5 * N + i] = ax[o + 2];
    }
  }

  /** How far the wrist is from a pose: this.e = [metres x3, radians x3]. kin(q) must be current. */
  private errorTo(target: Pose) {
    const { e, R, Rt, E, wrist } = this;
    e[0] = target.pos.x - wrist[0];
    e[1] = target.pos.y - wrist[1];
    e[2] = target.pos.z - wrist[2];
    // the turn that takes the wrist's attitude to the one wanted: E = Rt R'
    const { x, y, z, w } = target.quat;
    Rt[0] = 1 - 2 * (y * y + z * z); Rt[1] = 2 * (x * y - z * w); Rt[2] = 2 * (x * z + y * w);
    Rt[3] = 2 * (x * y + z * w); Rt[4] = 1 - 2 * (x * x + z * z); Rt[5] = 2 * (y * z - x * w);
    Rt[6] = 2 * (x * z - y * w); Rt[7] = 2 * (y * z + x * w); Rt[8] = 1 - 2 * (x * x + y * y);
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) E[r * 3 + c] = Rt[r * 3] * R[c * 3] + Rt[r * 3 + 1] * R[c * 3 + 1] + Rt[r * 3 + 2] * R[c * 3 + 2];
    }
    rotationVector(E, e, 3);
  }

  /**
   * Joint steps (this.d) that move the wrist by `err`, using only the joints marked free, plus as
   * much of the spare motion `z` as does not disturb the wrist. Damped near poses where the arm
   * loses a direction (stretched out straight), so the answer never blows up.
   */
  private least(err: Float64Array) {
    const { J, Js, A, A0, y, z, d, free } = this;
    const L = ARM.turnWeight;
    for (let r = 0; r < 6; r++) {
      const k = r < 3 ? 1 : L;
      for (let i = 0; i < N; i++) Js[r * N + i] = free[i] ? J[r * N + i] * k : 0;
    }
    for (let r = 0; r < 6; r++) {
      for (let c = r; c < 6; c++) {
        let s = 0;
        for (let i = 0; i < N; i++) s += Js[r * N + i] * Js[c * N + i];
        A0[r * 6 + c] = A0[c * 6 + r] = s;
      }
    }
    const solveWith = (damping: number, rhs: (r: number) => number) => {
      A.set(A0);
      for (let r = 0; r < 6; r++) {
        A[r * 7] += damping * damping;
        y[r] = rhs(r);
      }
      return solve6(A, y);
    };
    const task = (r: number) => err[r] * (r < 3 ? 1 : L);
    // The further there still is to go, the more the answer is damped. A long step worked out from
    // where the arm is now overshoots where the arm bends back on itself (an elbow asked to
    // straighten further than straight comes out the other side), and it would hunt there for ever.
    let far = 0;
    for (let r = 0; r < 6; r++) far += task(r) * task(r);
    const base = Math.sqrt(ARM.farDamping * Math.sqrt(far));
    let damping = Math.hypot(ARM.damping[0], base);
    const least = solveWith(damping, task);
    if (least < ARM.nearSingular) {
      const f = 1 - least / ARM.nearSingular;
      damping = Math.hypot(ARM.damping[0] + (ARM.damping[1] - ARM.damping[0]) * f * f, base);
      solveWith(damping, task);
    }
    for (let i = 0; i < N; i++) {
      let s = 0;
      for (let r = 0; r < 6; r++) s += Js[r * N + i] * y[r];
      d[i] = s;
    }
    // the spare motion, with the part that would move the wrist taken out
    solveWith(damping, (r) => {
      let s = 0;
      for (let i = 0; i < N; i++) s += Js[r * N + i] * z[i];
      return s;
    });
    for (let i = 0; i < N; i++) {
      if (!free[i]) continue;
      let s = 0;
      for (let r = 0; r < 6; r++) s += Js[r * N + i] * y[r];
      d[i] += z[i] - s;
    }
  }

  /**
   * Joint steps (this.d) that move the wrist by this.e without leaving the joint limits: a joint
   * that would pass its limit goes only as far as the limit, and the others make up for it.
   */
  private within(q: ArrayLike<number>) {
    const { J, e, rem, d, fixed, free, lower, upper } = this;
    free.fill(true);
    fixed.fill(0);
    rem.set(e);
    for (let pass = 0; pass < N; pass++) {
      this.least(rem);
      let worst = -1;
      let most = 1e-12;
      for (let i = 0; i < N; i++) {
        if (!free[i]) continue;
        const to = q[i] + d[i];
        const over = Math.max(to - upper[i], lower[i] - to);
        if (over > most) {
          most = over;
          worst = i;
        }
      }
      if (worst < 0) break;
      const go = Math.max(lower[worst], Math.min(upper[worst], q[worst] + d[worst])) - q[worst];
      fixed[worst] = go;
      free[worst] = false;
      this.z[worst] = 0;
      for (let r = 0; r < 6; r++) rem[r] -= J[r * N + worst] * go;
    }
    for (let i = 0; i < N; i++) if (!free[i]) d[i] = fixed[i];
  }

  /** Shorten this.e so that no bite is bigger than the straight-line picture of the arm is good for. */
  private bite(pos: number, turn: number) {
    const e = this.e;
    const f = Math.min(1, pos / Math.max(1e-12, Math.hypot(e[0], e[1], e[2])), turn / Math.max(1e-12, Math.hypot(e[3], e[4], e[5])));
    if (f < 1) for (let r = 0; r < 6; r++) e[r] *= f;
  }

  /**
   * One step of following a target: the joint angles to ask for next, given the ones asked for now.
   * The wrist heads straight for the target; no joint is asked to turn faster than its motor does
   * (when one would be, all slow down together, so the wrist stays on its line), and none leaves
   * its limits.
   */
  step(q: ArrayLike<number>, target: Pose, dt: number, out: number[] = new Array(N)): number[] {
    this.kin(q);
    this.fillJacobian();
    this.errorTo(target);
    this.bite(ARM.bite.pos, ARM.bite.turn);
    for (let i = 0; i < N; i++) this.z[i] = ARM.spare * dt * (this.rest[i] - q[i]);
    this.within(q);
    let slow = 1;
    for (let i = 0; i < N; i++) {
      const a = Math.abs(this.d[i]);
      const most = this.speed[i] * dt;
      if (a > most) slow = Math.min(slow, most / a);
    }
    for (let i = 0; i < N; i++) out[i] = Math.max(this.lower[i], Math.min(this.upper[i], q[i] + slow * this.d[i]));
    return out;
  }

  /**
   * Joint angles that put the wrist at a pose, searching from `from`. `ok` says whether it got
   * there (to a millimetre and half a degree): a pose out of reach, or one the search cannot get to
   * past a joint limit, comes back as close as it got.
   */
  solve(target: Pose, from: ArrayLike<number>, iterations = 300): { q: number[]; ok: boolean; posErr: number; angErr: number } {
    const q = Array.from(from, (v, i) => Math.max(this.lower[i], Math.min(this.upper[i], v)));
    let posErr = Infinity;
    let angErr = Infinity;
    let best = Infinity;
    let stale = 0;
    for (let it = 0; it < iterations; it++) {
      this.kin(q);
      this.errorTo(target);
      posErr = Math.hypot(this.e[0], this.e[1], this.e[2]);
      angErr = Math.hypot(this.e[3], this.e[4], this.e[5]);
      if (posErr < 1e-6 && angErr < 1e-5) break;
      const score = posErr + ARM.turnWeight * angErr;
      if (score < best - 1e-7) {
        best = score;
        stale = 0;
      } else if (++stale > 25) break;
      this.fillJacobian();
      this.bite(0.08, 0.4);
      for (let i = 0; i < N; i++) this.z[i] = 0.05 * (this.rest[i] - q[i]);
      this.within(q);
      for (let i = 0; i < N; i++) q[i] = Math.max(this.lower[i], Math.min(this.upper[i], q[i] + this.d[i]));
    }
    return { q, ok: posErr < 1e-3 && angErr < 0.5 * (Math.PI / 180), posErr, angErr };
  }
}

export const ARMS: Record<Side, ArmKinematics> = { L: new ArmKinematics('L'), R: new ArmKinematics('R') };

/**
 * A right-arm posture as the left arm's joint angles: the left arm is the right arm's mirror
 * image, and a joint's angle changes sign where its axis is the mirror image of the right one's
 * (it stays where the CAD drew the axis the other way round).
 */
export function mirrored(right: ArrayLike<number>): number[] {
  return Array.from(right, (v, i) => {
    const [rx, ry, rz] = joint(ARMS.R.joints[i]).axis;
    const [lx, ly, lz] = joint(ARMS.L.joints[i]).axis;
    return -rx * lx + ry * ly + rz * lz > 0 ? -v : v;
  });
}

// The rest posture: forearm out in front, gripper level and pointing ahead, wrist at ARM.rest.
// Worked out once from that pose, starting near it, each arm from its own CAD measurements.
{
  const level = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2);
  for (const S of SIDES) {
    const arm = ARMS[S];
    arm.rest = S === 'R' ? [...ARM.restNear] : mirrored(ARM.restNear);
    const [x, y, z] = ARM.rest;
    const r = arm.solve({ pos: new THREE.Vector3(S === 'R' ? x : -x, y, z), quat: level }, arm.rest);
    if (!r.ok) throw new Error(`the ${S} arm cannot reach its rest pose (ARM.rest in config.ts)`);
    arm.rest = r.q;
  }
}
