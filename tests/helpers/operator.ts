import * as THREE from 'three';
import { BODY } from '../../src/config';
import { zeroCommand } from '../../src/app/Controls';
import type { MjWorld } from '../../src/physics/mujoco/MjWorld';
import type { MjPart } from '../../src/physics/mujoco/mjParts';
import type { MjRobot } from '../../src/robot/MjRobot';
import type { SceneMeta, ShapeDef } from '../../src/physics/sceneMeta';
import { BODY_RANGE } from '../../src/robot/elo/body';
import { BASE_RADIUS, clawQuat, reaches, type Claw } from '../../src/robot/elo/reach';
import type { Side } from '../../src/robot/elo/model';
import { TOP } from '../../src/robot/elo/kiwi';
import { ARMS, type Pose } from '../../src/robot/elo/kinematics';

/**
 * A scripted operator: it works the simulated robot through the same inputs a person has (the two
 * sticks, the lift, the lean, where each hand is and how it is turned, the triggers), so a test can
 * have the robot itself open a door or carry a mug. Nothing here reaches into the physics: an
 * object moves only if the claw moves it.
 */

/** how far to the side of the robot's centre line each claw works (m) */
export const SHOULDER = 0.19;
/** where a hand held back out of the way is: the point between its fingertips in the robot's frame (lift down), for the right hand */
export const TUCK = new THREE.Vector3(0.2, 0.67, -(BASE_RADIUS + 0.03));

const clamp = (v: number, lo: number, hi: number) => Math.max(lo, Math.min(hi, v));
const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));

export interface Posture {
  lift: number;
  lean: number;
  /** how far past the front of the base the claw is held while it works (m): the middle of where it can be */
  ahead: number;
  /** how far it can be from there, nearer or further, and still be reached (m) */
  play: number;
}

const postures = new Map<string, Posture | null>();
/**
 * How high to set the lift and how far to lean so the claw can work at this height (m above the
 * floor), with the most room to move nearer and further. It leans only when standing upright
 * leaves it little room.
 */
export function postureFor(height: number, claw: Claw): Posture | null {
  const key = `${Math.round(height * 500)}|${claw}`;
  const known = postures.get(key);
  if (known !== undefined) return known;
  const at = new THREE.Vector3();
  const STEP = 0.02;
  let found: Posture | null = null;
  for (const lean of [0, 0.5, 1].map((k) => k * BODY.lean.max)) {
    let best: Posture | null = null;
    for (let lift = BODY_RANGE.lift[0]; lift <= BODY_RANGE.lift[1] + 1e-6; lift += 0.1) {
      // the longest unbroken stretch in front of the base that the claw reaches
      let start = -1;
      for (let i = 0; i <= 28; i++) {
        const ok = i < 28 && reaches('R', at.set(SHOULDER, height, -(BASE_RADIUS + 0.04 + i * STEP)), claw, lift, lean);
        if (ok && start < 0) start = i;
        if (!ok && start >= 0) {
          const play = ((i - 1 - start) * STEP) / 2;
          if (!best || play > best.play + 1e-9) best = { lift, lean, ahead: 0.04 + ((start + i - 1) * STEP) / 2, play };
          start = -1;
        }
      }
    }
    if (best && (!found || best.play > found.play + 0.03)) found = best;
    if (found && found.play >= 0.1) break;
  }
  postures.set(key, found);
  return found;
}

/** A fixed shape's footprint on the floor: [x0, x1, z0, z1], if any of it is between these heights. */
function footprint(s: ShapeDef, pos: THREE.Vector3, quat: THREE.Quaternion, low: number, high: number) {
  const v = s.kind === 'box' ? s.hy : s.kind === 'cyl' ? s.hh : s.r;
  if (pos.y + v < low || pos.y - v > high) return null;
  const hx = s.kind === 'box' ? s.hx : s.r;
  const hz = s.kind === 'box' ? s.hz : s.r;
  const c = [new THREE.Vector3(hx, 0, hz), new THREE.Vector3(-hx, 0, hz)].map((k) => k.applyQuaternion(quat));
  const ex = Math.max(Math.abs(c[0].x), Math.abs(c[1].x));
  const ez = Math.max(Math.abs(c[0].z), Math.abs(c[1].z));
  return [pos.x - ex, pos.x + ex, pos.z - ez, pos.z + ez];
}
/** How far (m) a point on the floor is from the nearest cupboard, wall or door that the robot's body (not its low base) would meet. */
export function roomAt(meta: SceneMeta, x: number, z: number, except?: string) {
  let best = Infinity;
  const see = (s: ShapeDef, pos: THREE.Vector3, quat: THREE.Quaternion) => {
    const f = footprint(s, pos, quat, 0.2, 1.3);
    if (!f) return;
    const dx = Math.max(f[0] - x, 0, x - f[1]);
    const dz = Math.max(f[2] - z, 0, z - f[3]);
    best = Math.min(best, Math.hypot(dx, dz));
  };
  for (const s of meta.statics) see(s, s.pos, s.quat);
  for (const part of meta.parts) {
    if (part.name === except) continue;
    for (const s of part.shapes) see(s, s.pos.clone().applyQuaternion(part.quat).add(part.pos), part.quat.clone().multiply(s.quat));
  }
  return best;
}

export class Operator {
  readonly cmd = zeroCommand();
  /** where the base is asked to stand, and which way to face */
  stand: { x: number; z: number; yaw: number } | null = null;
  /** where each claw (the point between its fingertips) is asked to be, in the room, and how the wrist is turned in the robot's frame */
  readonly hand: Record<Side, { point: THREE.Vector3; quat: THREE.Quaternion } | null> = { L: null, R: null };
  /**
   * where a claw not sent to a place in the room is held: the point between its fingertips in the
   * robot's own frame (it moves with the base and the lift), and how the wrist is turned
   */
  readonly hold: Record<Side, { pos: THREE.Vector3; quat: THREE.Quaternion } | null> = { L: null, R: null };
  private readonly tcpInWrist: Record<Side, THREE.Vector3>;
  private readonly m = new THREE.Matrix4();
  private stoodAt: { x: number; z: number; yaw: number } | null = null;
  time = 0;
  /** called round every step of the simulation (to watch for knocks and breakages, say) */
  beforeStep: (() => void) | null = null;
  afterStep: (() => void) | null = null;

  constructor(readonly w: MjWorld, readonly robot: MjRobot) {
    const inv = robot.carriageMatrix().invert();
    const of = (side: Side) => {
      const wrist = robot.wristInCarriage(side);
      return robot.tcp(side).applyMatrix4(inv).sub(wrist.pos).applyQuaternion(wrist.quat.clone().invert());
    };
    this.tcpInWrist = { L: of('L'), R: of('R') };
  }

  /** One step of the simulation, with the sticks and hands doing what was asked. */
  tick() {
    const { robot, cmd, w } = this;
    if (this.stand) {
      const b = robot.base.translation();
      const yaw = robot.yaw;
      // towards where it should be, plus the speed that place is itself moving at (so it keeps up with a door it is drawing open)
      const was = this.stoodAt ?? this.stand;
      const jump = Math.hypot(this.stand.x - was.x, this.stand.z - was.z) > 0.01;
      const vx = jump ? 0 : (this.stand.x - was.x) / w.timestep;
      const vz = jump ? 0 : (this.stand.z - was.z) / w.timestep;
      const ex = 3 * (this.stand.x - b.x) + vx;
      const ez = 3 * (this.stand.z - b.z) + vz;
      cmd.forward = clamp((-Math.sin(yaw) * ex - Math.cos(yaw) * ez) / TOP.forward, -1, 1);
      cmd.strafe = clamp((Math.cos(yaw) * ex - Math.sin(yaw) * ez) / TOP.sideways, -1, 1);
      cmd.turn = clamp((4 * wrap(this.stand.yaw - yaw)) / TOP.turn, -1, 1);
      this.stoodAt = { ...this.stand };
    } else {
      this.stoodAt = null;
      cmd.forward = cmd.strafe = cmd.turn = 0;
    }
    robot.carriageMatrix(this.m).invert();
    for (const side of ['L', 'R'] as const) {
      const h = this.hand[side];
      const held = this.hold[side];
      if (!h && !held) continue;
      const quat = h ? h.quat : held!.quat;
      const p = (robot.targets.wristPos[side] ??= new THREE.Vector3());
      if (h) p.copy(h.point).applyMatrix4(this.m);
      else p.copy(held!.pos);
      p.sub(_v.copy(this.tcpInWrist[side]).applyQuaternion(quat));
      (robot.targets.wristQuat[side] ??= new THREE.Quaternion()).copy(quat);
    }
    robot.grip = { L: cmd.gripL, R: cmd.gripR };
    this.beforeStep?.();
    robot.preStep(cmd, w.timestep);
    w.step();
    robot.postStep();
    this.afterStep?.();
    this.time += w.timestep;
  }

  run(seconds: number, each?: (share: number) => void) {
    const n = Math.round(seconds / this.w.timestep);
    for (let i = 1; i <= n; i++) {
      each?.(i / n);
      this.tick();
    }
  }

  /** Carry on until this is so, or for this long at most. Was it so? */
  until(done: () => boolean, atMost: number) {
    const n = Math.round(atMost / this.w.timestep);
    for (let i = 0; i < n; i++) {
      if (done()) return true;
      this.tick();
    }
    return done();
  }

  /** Set the lift and the lean, and wait for them. */
  posture(p: Posture, atMost = 6) {
    this.robot.targets.lift = p.lift;
    this.robot.targets.lean = p.lean;
    return this.until(() => Math.abs(this.robot.state.lift - p.lift) < 0.01 && Math.abs(this.robot.state.lean - p.lean) < 0.03, atMost);
  }

  /** Move a claw in a straight line to a point in the room, turned this way, taking this long. Did it get there? */
  clawTo(side: Side, to: THREE.Vector3, claw: Claw | THREE.Quaternion, seconds: number, within = 0.012) {
    const quat = claw instanceof THREE.Quaternion ? claw : clawQuat(claw);
    const from = this.hand[side]?.point.clone() ?? this.robot.tcp(side);
    const h = (this.hand[side] ??= { point: from.clone(), quat: quat.clone() });
    h.quat.copy(quat);
    this.run(seconds, (k) => h.point.lerpVectors(from, to, k));
    return this.until(() => this.robot.tcp(side).distanceTo(to) < within, 1.0);
  }

  /** Bring a hand back against the body, where it is out of the way of cupboards and worktops. */
  tuck(side: Side) {
    this.holdAt(side, new THREE.Vector3(side === 'R' ? TUCK.x : -TUCK.x, TUCK.y, TUCK.z), 'forward');
  }

  /** Where a claw is now, in the robot's own frame. */
  clawInRobot(side: Side, out = new THREE.Vector3()) {
    return this.robot.tcp(side, out).applyMatrix4(this.robot.carriageMatrix(this.m).invert());
  }

  /** Hold a claw at a point in the robot's own frame, turned this way: it goes there in a straight line. */
  holdAt(side: Side, pos: THREE.Vector3, claw: Claw | THREE.Quaternion) {
    this.hand[side] = null;
    this.hold[side] = { pos: pos.clone(), quat: claw instanceof THREE.Quaternion ? claw.clone() : clawQuat(claw) };
  }

  /** Move a held claw to another point in the robot's own frame over this long, then wait for it. Did it get there? */
  moveHold(side: Side, to: THREE.Vector3, seconds: number, within = 0.015) {
    const h = this.hold[side]!;
    const from = h.pos.clone();
    this.run(seconds, (k) => h.pos.lerpVectors(from, to, k));
    return this.until(() => this.clawInRobot(side, _v2).distanceTo(to) < within, 1.5);
  }

  /**
   * Take a claw to a point in the robot's own frame, turned this way, with the arm's joints going
   * straight from where they are to where they have to be. A person finds such a way by feel; a
   * straight line through the air does not always give one, because the arm can run onto the end
   * of a joint's travel on the way and stop there. Did it get there?
   */
  reach(side: Side, to: THREE.Vector3, claw: Claw | THREE.Quaternion, seconds = 1.5, within = 0.015) {
    const robot = this.robot;
    const frames = robot as unknown as { carriageToTorso(p: Pose): Pose; torsoToCarriage(p: Pose): Pose };
    const arm = ARMS[side];
    const quat = claw instanceof THREE.Quaternion ? claw.clone() : clawQuat(claw);
    const tcp = this.tcpInWrist[side];
    const goal = frames.carriageToTorso({ pos: to.clone().sub(tcp.clone().applyQuaternion(quat)), quat: quat.clone() });
    const now = robot.arm(side);
    const raised = arm.rest.map((v, i) => v + [-1.6, 0, 0, -0.6, 0, 0, 0][i]);
    let end: number[] | null = null;
    for (const from of [now, arm.rest, raised]) {
      const r = arm.solve(goal, from);
      if (r.ok) {
        end = r.q;
        break;
      }
    }
    this.holdAt(side, this.clawInRobot(side), robot.wristInCarriage(side).quat);
    if (!end) return this.moveHold(side, to, seconds, within); // out of reach, or no way found: as near as a straight line gets
    const h = this.hold[side]!;
    const turn = Math.max(...end.map((v, i) => Math.abs(v - now[i])));
    const q = new Array<number>(7);
    const pose: Pose = { pos: new THREE.Vector3(), quat: new THREE.Quaternion() };
    this.run(Math.max(seconds, turn / 1.2), (k) => {
      const e = k * k * (3 - 2 * k);
      for (let i = 0; i < 7; i++) q[i] = now[i] + (end![i] - now[i]) * e;
      frames.torsoToCarriage(arm.fk(q, pose));
      h.quat.copy(pose.quat);
      h.pos.copy(tcp).applyQuaternion(pose.quat).add(pose.pos);
    });
    h.pos.copy(to);
    h.quat.copy(quat);
    return this.until(() => this.holdReached(side, within), 1.5);
  }

  /** Bring a hand back against the body by way of its joints (see `reach`), and wait for it. */
  stow(side: Side, seconds = 1.5) {
    return this.reach(side, new THREE.Vector3(side === 'R' ? TUCK.x : -TUCK.x, TUCK.y, TUCK.z), 'forward', seconds, 0.03);
  }

  /** Has a held claw got to where it is held? */
  holdReached(side: Side, within = 0.015) {
    return this.clawInRobot(side, _v2).distanceTo(this.hold[side]!.pos) < within;
  }

  /**
   * Drive along a way across the floor (its corners, the end last), turning to face `yaw` on the
   * way, no faster than `speed` and gently off and to a stop. Did it get there?
   */
  driveAlong(way: { x: number; z: number }[], yaw: number, speed = 0.3) {
    const b = this.robot.base.translation();
    const pts = [{ x: b.x, z: b.z }, ...way];
    const lens = pts.slice(1).map((p, i) => Math.hypot(p.x - pts[i].x, p.z - pts[i].z));
    const total = lens.reduce((a, c) => a + c, 0);
    const yaw0 = this.robot.yaw;
    const turn = wrap(yaw - yaw0);
    const seconds = Math.max(0.6, (1.5 * total) / speed, Math.abs(turn) / 0.8);
    this.run(seconds, (k) => {
      const e = k * k * (3 - 2 * k);
      let s = e * total;
      let i = 0;
      while (i < lens.length - 1 && s > lens[i]) s -= lens[i++];
      const f = lens[i] > 1e-9 ? Math.min(1, s / lens[i]) : 1;
      this.stand = { x: pts[i].x + (pts[i + 1].x - pts[i].x) * f, z: pts[i].z + (pts[i + 1].z - pts[i].z) * f, yaw: yaw0 + turn * e };
    });
    const end = pts[pts.length - 1];
    this.stand = { x: end.x, z: end.z, yaw };
    return this.until(() => this.offStand < 0.015, 2.5);
  }

  /** How far the base is from where it was asked to stand (m). */
  get offStand() {
    const b = this.robot.base.translation();
    return this.stand ? Math.hypot(b.x - this.stand.x, b.z - this.stand.z) : 0;
  }

  grip(side: Side, amount: number) {
    if (side === 'L') this.cmd.gripL = amount;
    else this.cmd.gripR = amount;
  }

  /** Is the base upright and on the floor? */
  get upright() {
    const r = this.robot.base.rotation();
    const up = _v.set(0, 1, 0).applyQuaternion(_q.set(r.x, r.y, r.z, r.w));
    return up.y > Math.cos((8 * Math.PI) / 180);
  }
}

/** Where a part's handle is at each opening, from shut to fully open (worked out without moving anything for good). */
export function handlePath(w: MjWorld, part: MjPart, steps = 48) {
  const was = part.q;
  const pts: THREE.Vector3[] = [];
  for (let k = 0; k <= steps; k++) {
    part.set((part.range[1] * k) / steps);
    w.forward();
    pts.push(part.handleWorld(new THREE.Vector3()));
  }
  part.set(was);
  w.forward();
  return (q: number, out = new THREE.Vector3()) => {
    const f = clamp(q / part.range[1], 0, 1) * steps;
    const i = Math.min(steps - 1, Math.floor(f));
    return out.lerpVectors(pts[i], pts[i + 1], f - i);
  };
}

export interface Station {
  side: Side;
  claw: Claw;
  x: number;
  z: number;
  yaw: number;
  posture: Posture;
}

/**
 * Where the robot stands to work a handle: square on to the cupboard, the claw in the middle of its
 * reach in front of the base, using whichever arm leaves its body more room.
 */
export function stationFor(meta: SceneMeta, part: MjPart): Station {
  const def = meta.parts.find((p) => p.name === part.name)!;
  const bar = def.shapes.find((s) => s.name.endsWith('_Bar'))!;
  const claw: Claw = bar.hy > bar.hx ? 'forward' : 'flat';
  const h = part.handleWorld(new THREE.Vector3());
  const out = part.outward(new THREE.Vector3());
  const yaw = Math.atan2(out.x, out.z); // facing the cupboard
  const right = new THREE.Vector3(Math.cos(yaw), 0, -Math.sin(yaw));
  const posture = postureFor(h.y, claw);
  if (!posture) throw new Error(`${part.name}: its handle at ${h.y.toFixed(2)} m is out of the claw's reach`);
  const at = (side: Side) => h.clone().addScaledVector(out, BASE_RADIUS + posture.ahead).addScaledVector(right, side === 'R' ? -SHOULDER : SHOULDER);
  const r = at('R');
  const l = at('L');
  const side: Side = roomAt(meta, l.x, l.z, part.name) > roomAt(meta, r.x, r.z, part.name) + 0.05 ? 'L' : 'R';
  const c = side === 'R' ? r : l;
  return { side, claw, x: c.x, z: c.z, yaw, posture };
}

const _v = new THREE.Vector3();
const _v2 = new THREE.Vector3();
const _q = new THREE.Quaternion();
