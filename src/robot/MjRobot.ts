import * as THREE from 'three';
import { ARM, BASE, CART, CLUTCH, SERVO } from '../config';
import { zeroCommand, type RobotCommand } from '../app/Controls';
import type { MjBodyHandle, MjWorld } from '../physics/mujoco/MjWorld';
import type { RobotXml } from '../physics/mujoco/buildWorldXml';
import { stepAxis, type Axis, type MotorLimits } from './MotorProfile';
import { Robot, restJoints, type ProbeGroup } from './Robot';
import { BODY_AXES, BODY_RANGE, BODY_REST, BODY_SPEED, BodyDrive, heldBack, type BodyPose } from './elo/body';
import { buildEloXml } from './elo/buildXml';
import { GRIPPERS, squeezeOf } from './elo/gripper';
import { ARMS, type Pose } from './elo/kinematics';
import { KiwiDrive, TOP } from './elo/kiwi';
import { ELO, JOINT_INDEX, SIDES, WHEELS, bodyName, type Side } from './elo/model';
import { LIFT_LEAD, eloDrive, motorOf, motorSlots } from './elo/motors';

const clamp = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v));
/** the sticks asking for nothing */
const STOP = zeroCommand();
/** every part of a command is a number */
const sound = (c: RobotCommand) => Number.isFinite(c.forward + c.strafe + c.turn + c.shaft + c.gripL + c.gripR);
const PARTS: ProbeGroup[] = ['base', 'column', 'torso', 'head', 'L', 'R'];
/** how the gripper's set-point (its cam angle) is moved: no faster than its servo turns with a load on it */
const GRIP_LIMITS: Record<Side, MotorLimits> = Object.fromEntries(
  SIDES.map((s) => {
    const vmax = SERVO.speedShare * motorOf(ELO.arms[s].grip).no_load;
    return [s, { vmax, amax: vmax / SERVO.gripRamp }];
  }),
) as Record<Side, MotorLimits>;

/** +1 where a larger angle of the gripper's motor closes the claw, -1 where it opens it */
const GRIP_CLOSES: Record<Side, number> = { L: Math.sign(GRIPPERS.L.closed - GRIPPERS.L.open), R: Math.sign(GRIPPERS.R.closed - GRIPPERS.R.open) };

/**
 * The ELO robot as a real machine in MuJoCo, built from its description (the CAD and the motors'
 * datasheets): three driven omni wheels, the lifting column, the hip, the neck, two seven-joint
 * arms and their grippers. Every joint is turned by its own motor, so an arm sags under a load,
 * stalls against what it cannot move, and is pushed back by what it touches.
 *
 * What the operator asks for becomes set-points for those motors:
 *  - sticks -> a motion of the base -> a speed for each wheel (elo/kiwi.ts);
 *  - lift button, lean and gaze -> set-points moved the way those motors move (elo/body.ts);
 *  - each hand -> a point that goes straight towards the operator's hand, never far ahead of the
 *    robot's own -> joint angles for it (elo/kinematics.ts) -> set-points that never run far ahead
 *    of their joints;
 *  - each trigger -> the claw's opening (elo/gripper.ts).
 * The physics decides where the joints really end up. `q` is what was measured, and that is what
 * is drawn.
 */
export class MjRobot extends Robot {
  declare base: MjBodyHandle;
  private w!: MjWorld;
  private kiwi!: KiwiDrive;
  private body!: BodyDrive;
  /** where each joint's value sits in the physics state (-1 for a wheel: the drive counts its turns) */
  private qadr: number[] = [];
  private dadr: number[] = [];
  private readonly armSlot: Record<Side, number[]> = { L: [], R: [] };
  private readonly gripSlot: Record<Side, number> = { L: 0, R: 0 };
  private readonly gripAt: Record<Side, number> = { L: JOINT_INDEX[ELO.arms.L.grip], R: JOINT_INDEX[ELO.arms.R.grip] };
  /** where each arm's servos are being told to be (rad, shoulder first) */
  readonly set: Record<Side, number[]> = { L: [...ARMS.L.rest], R: [...ARMS.R.rest] };
  private readonly next: number[] = new Array(7).fill(0);
  /** the point each hand is being sent to (carriage frame): it moves in a straight line towards the operator's hand */
  private readonly hand: Record<Side, Pose | null> = { L: null, R: null };
  /** where each gripper's cam is being told to be */
  private readonly gripSet: Record<Side, Axis> = { L: { pos: GRIPPERS.L.open, vel: 0 }, R: { pos: GRIPPERS.R.open, vel: 0 } };
  private readonly camFor: Record<Side, { trigger: number; cam: number }> = { L: { trigger: NaN, cam: 0 }, R: { trigger: NaN, cam: 0 } };
  private readonly geomGroup = new Map<number, ProbeGroup>();
  private readonly wheelGeoms = new Set<number>();
  private readonly padGeoms: Record<Side, number[]> = { L: [], R: [] };
  private readonly home = { pos: new THREE.Vector3(), quat: new THREE.Quaternion() };
  // pausing a stuck arm (CLUTCH)
  private readonly blockedTime: Record<Side, number> = { L: 0, R: 0 };
  private readonly bestErr: Record<Side, number> = { L: Infinity, R: Infinity };
  private readonly lastTarget: Record<Side, THREE.Vector3> = { L: new THREE.Vector3(1e9, 0, 0), R: new THREE.Vector3(1e9, 0, 0) };
  // telling whether a hand is following: where it was at the start of the stretch of time being judged
  private readonly since: Record<Side, { pose: Pose; t: number; ok: boolean } | null> = { L: null, R: null };
  /** how long ago (s) each part last touched something fixed (the base: its shell, against anything but the floor) */
  private readonly touchAge = new Map<ProbeGroup, number>(PARTS.map((g) => [g, Infinity]));
  private readonly touching = new Set<ProbeGroup>();
  /** the base's speed along the floor and its turning, smoothed (m/s, rad/s) */
  private readonly going = { x: 0, z: 0, turn: 0 };

  // ---------------------------------------------------------------- MuJoCo model
  /** The robot for a MuJoCo world, standing at `at` and facing `yaw` (rad; 0 = along -Z, positive turns left). */
  buildXml(at: { x: number; z: number }, yaw = 0): RobotXml {
    this.spawn.pos.set(at.x, 0, at.z);
    this.spawn.yaw = yaw;
    return buildEloXml({ ...eloDrive(), pos: { x: at.x, z: at.z }, yaw });
  }

  /** Connect to the compiled world (call once after MjWorld.create). */
  attach(w: MjWorld) {
    this.w = w;
    const m = w.model;
    this.base = w.freeBody(bodyName('base'));
    const p = this.base.translation();
    const r = this.base.rotation();
    this.home.pos.set(p.x, p.y, p.z);
    this.home.quat.set(r.x, r.y, r.z, r.w);
    this.kiwi = new KiwiDrive(w);
    this.body = new BodyDrive(w);
    ELO.joints.forEach((j, i) => {
      const id = w.jointId(j.name);
      this.qadr[i] = j.type === 'ball' ? -1 : w.jointQposAdr(id);
      this.dadr[i] = w.jointDofAdr(id);
    });
    for (const s of SIDES) {
      this.armSlot[s] = ARMS[s].joints.map((n) => motorSlots(w, n).adr);
      this.gripSlot[s] = motorSlots(w, ELO.arms[s].grip).adr;
    }
    for (let g = 0; g < m.ngeom; g++) {
      const name = this.geomName(g);
      if (name.startsWith('rw_')) {
        this.wheelGeoms.add(g);
        this.geomGroup.set(g, 'base');
        continue;
      }
      const part = /^rg_(base|column|torso|head|L|R)_/.exec(name)?.[1] as ProbeGroup | undefined;
      if (part) this.geomGroup.set(g, part);
      const pad = /^rg_([LR])_pad_/.exec(name);
      if (pad) this.padGeoms[pad[1] as Side].push(g);
    }
    this.reset();
  }

  private geomName(g: number): string {
    const m = this.w.model;
    const names: Uint8Array = m.names;
    let s = '';
    for (let i = m.name_geomadr[g]; i < names.length && names[i] !== 0; i++) s += String.fromCharCode(names[i]);
    return s;
  }

  // ---------------------------------------------------------------- state
  /** Put the robot back where it started, in its rest pose (props are reset separately). */
  override reset() {
    const { qpos, qvel, ctrl } = this.w;
    this.base.setTranslation(this.home.pos);
    this.base.setRotation(this.home.quat);
    this.base.setLinvel({ x: 0, y: 0, z: 0 });
    this.base.setAngvel({ x: 0, y: 0, z: 0 });
    const rest = restJoints();
    for (let i = 0; i < rest.length; i++) {
      if (this.qadr[i] < 0) continue;
      qpos[this.qadr[i]] = rest[i];
      qvel[this.dadr[i]] = 0;
    }
    this.kiwi.stop();
    this.going.x = this.going.z = this.going.turn = 0;
    for (const g of PARTS) this.touchAge.set(g, Infinity);
    this.touching.clear();
    this.body.place(BODY_REST);
    for (const s of SIDES) {
      this.placeArm(s, ARMS[s].rest);
      Object.assign(this.gripSet[s], { pos: GRIPPERS[s].open, vel: 0 });
      ctrl[this.gripSlot[s]] = GRIPPERS[s].open;
      ctrl[this.gripSlot[s] + 1] = 0;
      this.blockedTime[s] = 0;
      this.bestErr[s] = Infinity;
      this.lastTarget[s].set(1e9, 0, 0);
    }
    super.reset();
    this.w.forward();
    this.postStep();
  }

  /** One arm's joints, set-points and motors all put at these angles, at rest. */
  private placeArm(side: Side, a: ArrayLike<number>) {
    const { qpos, qvel, ctrl } = this.w;
    ARMS[side].joints.forEach((n, k) => {
      const i = JOINT_INDEX[n];
      const v = clamp(a[k], ARMS[side].lower[k], ARMS[side].upper[k]);
      qpos[this.qadr[i]] = v;
      qvel[this.dadr[i]] = 0;
      this.set[side][k] = v;
      ctrl[this.armSlot[side][k]] = v;
      ctrl[this.armSlot[side][k] + 1] = 0;
    });
    this.hand[side] = null;
    this.since[side] = null;
  }

  /** Start from a given arm posture (tests, scripted set-ups): seven joint angles, shoulder first. */
  setArmPose(side: Side, a: ArrayLike<number>) {
    this.placeArm(side, a);
    this.w.forward();
    this.postStep();
  }

  /** Start from a given lift, lean and gaze (tests, scripted set-ups). */
  setBodyPose(pose: BodyPose) {
    this.body.place(pose);
    Object.assign(this.targets, this.body.set);
    this.w.forward();
    this.postStep();
  }

  /** Read the joints MuJoCo actually reached. */
  override postStep() {
    const qpos = this.w.qpos;
    for (let i = 0; i < this.qadr.length; i++) if (this.qadr[i] >= 0) this.q[i] = qpos[this.qadr[i]];
    WHEELS.forEach((n, k) => (this.q[JOINT_INDEX[n]] = this.kiwi.angle[k]));
  }

  // ---------------------------------------------------------------- control
  override preStep(cmd: RobotCommand, dt: number) {
    const s = this.state;
    const T = this.targets;
    const ctrl = this.w.ctrl;
    const touching = this.touchingStatic(dt);
    // A number that is not a number (a tracker that lost its place, a damaged message) goes no
    // further than here: one of them in a motor command makes MuJoCo drop every command, and the
    // robot would fold up. The sticks then ask for nothing, and each target stays where it last was.
    if (!sound(cmd)) cmd = STOP;
    for (const k of BODY_AXES) if (!Number.isFinite(T[k])) T[k] = this.body.set[k];

    // --- lift, hip, head
    T.lift = clamp(T.lift + cmd.shaft * BODY_SPEED.lift * dt, BODY_RANGE.lift[0], BODY_RANGE.lift[1]);
    const bodyTouch = touching.has('torso') || touching.has('head');
    this.body.step(T, dt, bodyTouch);
    // a lift that is stopped by something is not asked to go further and further: letting go of the button stops it there
    if (this.body.held.lift) T.lift = clamp(T.lift, s.lift - LIFT_LEAD.drive, s.lift + LIFT_LEAD.drive);
    // the lean is blocked when the hip is short of where the operator leans and the torso or head is
    // pressing on something (or the hip motor has stalled outright)
    this.blocked.lean = T.lean > s.lean + 0.02 && (this.body.held.lean || bodyTouch);
    this.blocked.body = this.body.held.lift || this.blocked.lean;

    // --- arms: hand -> a point on its way there -> joint angles -> set-points
    for (const side of SIDES) {
      const p0 = T.wristPos[side];
      const q0 = T.wristQuat[side];
      const posed = !!p0 && !!q0 && Number.isFinite(p0.x + p0.y + p0.z + q0.x + q0.y + q0.z + q0.w);
      const p = posed ? p0 : null;
      const q = posed ? q0 : null;
      const set = this.set[side];
      const slot = this.armSlot[side];
      const arm = ARMS[side];
      const wNow = this.wristInCarriage(side);
      // "put it back": pause when stuck or when the operator's hand is far from the robot's
      if (p && q) {
        const err = wNow.pos.distanceTo(p);
        const angErr = wNow.quat.angleTo(q);
        const lastT = this.lastTarget[side];
        // "stuck" = cannot get any closer to where the operator is reaching now: a new reach, or getting closer, starts the clock again
        if (lastT.distanceTo(p) > 0.01 || err < this.bestErr[side] - 0.002) {
          this.blockedTime[side] = 0;
          this.bestErr[side] = err;
          lastT.copy(p);
        }
        const stuck = this.blockedTime[side] > CLUTCH.stuckTime && err > CLUTCH.blockedDist;
        if (CLUTCH.enabled && this.engaged[side] && (stuck || err > CLUTCH.maxDist)) {
          this.engaged[side] = false;
          // hold exactly where it is now (not where it was being pushed to)
          arm.joints.forEach((n, k) => (set[k] = this.q[JOINT_INDEX[n]]));
          this.onArmPaused(side, stuck ? 'stuck' : 'too far');
        } else if (!this.engaged[side] && (!CLUTCH.enabled || (err < CLUTCH.resumeDist && angErr < CLUTCH.resumeAngle))) {
          this.engaged[side] = true;
          this.onArmResumed(side);
        }
      }

      let stalled = false;
      if (p && q && this.engaged[side]) {
        // the point the hand is sent to moves in a straight line towards the operator's hand, never far ahead of the real hand
        const c = (this.hand[side] ??= { pos: wNow.pos.clone(), quat: wNow.quat.clone() });
        const step = _v.copy(p).sub(c.pos);
        const len = step.length();
        const most = CART.speed * dt;
        if (len > most) step.multiplyScalar(most / len);
        c.pos.add(step);
        const lead = _v2.copy(c.pos).sub(wNow.pos);
        if (lead.length() > CART.maxLead) c.pos.copy(wNow.pos).add(lead.setLength(CART.maxLead));
        const ang = c.quat.angleTo(q);
        if (ang > 1e-6) c.quat.slerp(q, Math.min(1, (CART.turnRate * dt) / ang));
        // joint angles for that point, as the leaning torso sees it, one small step on from the set-points
        _pose.pos.copy(c.pos);
        _pose.quat.copy(c.quat);
        arm.step(set, this.carriageToTorso(_pose), dt, this.next);
        // pressing on something, the arm keeps only a light touch
        const jointLead = touching.has(side) ? ARM.touchLead : ARM.lead;
        for (let k = 0; k < 7; k++) {
          const at = this.q[JOINT_INDEX[arm.joints[k]]];
          const to = heldBack(set[k], this.next[k], at, jointLead);
          if (to !== this.next[k]) stalled = true;
          ctrl[slot[k]] = to;
          ctrl[slot[k] + 1] = (to - set[k]) / dt;
          set[k] = to;
        }
      } else {
        // paused, or nothing asked: the servos hold where they were last told to be
        this.hand[side] = null;
        for (let k = 0; k < 7; k++) {
          ctrl[slot[k]] = set[k];
          ctrl[slot[k] + 1] = 0;
        }
      }
      this.blocked[side] = stalled || touching.has(side);
      this.blockedTime[side] = this.blocked[side] ? this.blockedTime[side] + dt : 0;
      this.reached[side] = !p || !q || !this.engaged[side] ? this.notFollowing(side) : this.following(side, wNow, p, q, dt);

      // --- claw: the trigger sets the opening
      const cam = this.camFor[side];
      const trigger = Number.isFinite(this.grip[side]) ? this.grip[side] : Number.isFinite(cam.trigger) ? cam.trigger : 0;
      if (cam.trigger !== trigger) {
        cam.trigger = trigger;
        cam.cam = GRIPPERS[side].camFor(cam.trigger);
      }
      // A servo squeezing something pushes as hard as it may however far past the fingers its
      // set-point has gone. When the trigger eases, the set-point comes straight back to where
      // that stops being so: easing takes effect at once, and letting go lets go at once.
      const claw = this.gripSet[side];
      const closes = GRIP_CLOSES[side];
      const edge = this.q[this.gripAt[side]] + closes * ARM.lead;
      if ((claw.pos - edge) * closes > 0 && (cam.cam - claw.pos) * closes < 0) {
        claw.pos = (cam.cam - edge) * closes > 0 ? cam.cam : edge;
        claw.vel = 0;
      }
      const g = stepAxis(claw, cam.cam, GRIP_LIMITS[side], dt);
      ctrl[this.gripSlot[side]] = g.pos;
      ctrl[this.gripSlot[side] + 1] = g.vel;
    }

    this.drive(cmd, dt, touching);
  }

  /**
   * Is this hand with the operator's hand, or on its way there? It is judged over a stretch of time
   * (ARM.awayTime), not step by step: a hand pressed on something trembles.
   */
  private following(side: Side, now: Pose, p: THREE.Vector3, q: THREE.Quaternion, dt: number) {
    const off = (at: Pose) => at.pos.distanceTo(p) + ARM.turnWeight * at.quat.angleTo(q);
    const s = (this.since[side] ??= { pose: { pos: now.pos.clone(), quat: now.quat.clone() }, t: 0, ok: true });
    const here = off(now);
    s.t += dt;
    if (here < ARM.there) s.ok = true;
    else if (s.t >= ARM.awayTime) s.ok = off(s.pose) - here >= ARM.coming * s.t;
    if (here < ARM.there || s.t >= ARM.awayTime) {
      s.pose.pos.copy(now.pos);
      s.pose.quat.copy(now.quat);
      s.t = 0;
    }
    return s.ok;
  }
  /** A hand that is asked for nothing, or is paused, is not marked. */
  private notFollowing(side: Side) {
    this.since[side] = null;
    return true;
  }

  /** The base: the sticks ask for a share of its top speed each way, and the three wheel motors do what they can. */
  private drive(cmd: RobotCommand, dt: number, touching: Set<ProbeGroup>) {
    this.kiwi.drive({ forward: cmd.forward * TOP.forward, right: cmd.strafe * TOP.sideways, turn: cmd.turn * TOP.turn }, dt);
    const asked = this.kiwi.asked();
    const lv = this.base.linvel();
    const av = this.base.angvel();
    const g = this.going;
    const k = Math.min(1, dt / BASE.blockedOver);
    g.x += (lv.x - g.x) * k;
    g.z += (lv.z - g.z) * k;
    g.turn += (av.y - g.turn) * k;
    const commanding = Math.hypot(cmd.forward, cmd.strafe) > 0.05 || Math.abs(cmd.turn) > 0.05;
    const slow = Math.hypot(g.x, g.z) < BASE.blockedShare * Math.hypot(asked.forward, asked.right) || Math.abs(g.turn) < BASE.blockedShare * Math.abs(asked.turn);
    this.blocked.base = commanding && slow && touching.size > 0;
  }

  // ---------------------------------------------------------------- contact queries
  private isStatic(g: number) {
    return this.w.geomBody(g) === 0;
  }

  /**
   * Which parts of the robot are touching the kitchen's fixed surfaces: now, or a moment ago
   * (ARM.touchHold). The wheels do not count, nor does the base standing on the floor.
   */
  private touchingStatic(dt: number) {
    const age = this.touchAge;
    for (const g of PARTS) age.set(g, age.get(g)! + dt);
    for (const c of this.w.contacts()) {
      if (c.depth < 0) continue;
      for (const [mine, other] of [[c.geom1, c.geom2], [c.geom2, c.geom1]]) {
        const part = this.geomGroup.get(mine);
        if (!part || this.wheelGeoms.has(mine) || !this.isStatic(other)) continue;
        if (part === 'base' && c.pos.y <= 0.01) continue;
        age.set(part, 0);
      }
    }
    this.touching.clear();
    for (const g of PARTS) if (age.get(g)! < ARM.touchHold) this.touching.add(g);
    return this.touching;
  }

  /** Total overlap (m) of the given robot parts with fixed surfaces (and optionally with the robot itself). */
  override depth(groups: ReadonlySet<ProbeGroup>, includeSelf = false) {
    let sum = 0;
    for (const c of this.w.contacts()) {
      if (c.depth <= 0) continue;
      const g1 = this.geomGroup.get(c.geom1);
      const g2 = this.geomGroup.get(c.geom2);
      const hit =
        (g1 && groups.has(g1) && !this.wheelGeoms.has(c.geom1) && (this.isStatic(c.geom2) || (includeSelf && g2 !== undefined))) ||
        (g2 && groups.has(g2) && !this.wheelGeoms.has(c.geom2) && (this.isStatic(c.geom1) || (includeSelf && g1 !== undefined)));
      if (hit) sum += c.depth;
    }
    return sum;
  }

  /**
   * How far into a grip that claw is, 0..1 (for the trigger motor): 0 while the claw is open,
   * moving, or shut on nothing; once something holds its fingers apart, how far the trigger has
   * gone on from that first touch towards a full press.
   */
  override squeeze(side: Side) {
    return squeezeOf(this.opening(side), GRIPPERS[side].gap(this.gripSet[side].pos));
  }

  /** Signed distance (m) between the closest left and right gripping pads (negative = pressed into each other). */
  private clawSigned() {
    let best = Infinity;
    for (const a of this.padGeoms.L)
      for (const b of this.padGeoms.R) best = Math.min(best, this.w.mj.mj_geomDistance(this.w.model, this.w.data, a, b, 1, null));
    return best;
  }
  /** How far apart the two claws are (m), and how far they are pressed into each other. */
  clawGap() {
    return Math.max(0, this.clawSigned());
  }
  clawOverlap() {
    return Math.max(0, -this.clawSigned());
  }

  /**
   * MuJoCo geom ids of everything on the robot that can run into furniture (for bump detection):
   * its whole body and arms, not only the base, which slides under the cupboards' toe kicks so
   * the column or an arm often meets them first. The wheels touch the floor, so they are left out.
   */
  override colliderHandles() {
    const h = new Set<number>();
    for (const [g] of this.geomGroup) if (!this.wheelGeoms.has(g)) h.add(g);
    return h;
  }
}

const _v = new THREE.Vector3();
const _v2 = new THREE.Vector3();
const _pose: Pose = { pos: new THREE.Vector3(), quat: new THREE.Quaternion() };
