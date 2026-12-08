import * as THREE from 'three';
import { ROBOT, CLUTCH, CART, MUJOCO, ROBOT_DYNAMICS, PHYSICS, HAPTICS } from '../config';
import { solveArm, solveArmAtAbd, sidedAngles, type ArmAngles, type Side } from './ArmIK';
import type { RobotCommand } from '../app/Controls';
import { stepAxis, type Axis, type MotorLimits } from './MotorProfile';
import { Robot, ARM_KEYS, zeroArm, restArm, type ProbeGroup } from './Robot';
import { MjWorld, MjBodyHandle } from '../physics/mujoco/MjWorld';
import type { RobotXml } from '../physics/mujoco/buildWorldXml';
import { attrs, quat as mjQuat, v3, vec } from '../physics/mujoco/mjcf';

const X = new THREE.Vector3(1, 0, 0);
const Y = new THREE.Vector3(0, 1, 0);
const Z = new THREE.Vector3(0, 0, 1);
const SIDES: Side[] = ['L', 'R'];
const clamp = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v));
const approach = (cur: number, target: number, maxStep: number) => cur + clamp(target - cur, -maxStep, maxStep);
const Z_TO_Y = new THREE.Quaternion().setFromUnitVectors(Z, Y);
const Z_TO_X = new THREE.Quaternion().setFromUnitVectors(Z, X);

type Axis1 = 'shaft' | 'hip' | 'pan' | 'tilt';
const BASE_BODY = 'robot_base';
const jointName = (k: keyof ArmAngles, s: Side) => `${k}_${s}`;
const jawJoint = (f: 'A' | 'B', s: Side) => `jaw${f}_${s}`;
/** Jaw travel (m) a squeeze takes to go from nothing to full, at least: on a very thin thing it would
 *  otherwise jump straight to full. */
const MIN_SQUEEZE_ROOM = 0.003;

/**
 * The ELO robot as a real machine in MuJoCo: every joint is driven by a position servo with a
 * torque limit, so the arm sags under load, stalls against what it can't move, and is pushed back
 * by what it touches. The base rolls on four wheels and is driven through wheel traction.
 *
 * The controller is the same as the operator sees it: hand target -> straight-line hand command
 * -> inverse kinematics -> speed-limited joint set-points (MotorProfile). The physics decides where
 * the joints actually end up; `state` is what the robot *really* does (measured), which is what is
 * drawn.
 */
export class MjRobot extends Robot {
  /** the mobile base (free body) seen through Rapier-style methods */
  declare base: any;
  private w!: MjWorld;
  private baseBody = -1;
  private jq: Record<string, { q: number; d: number }> = {};
  private act: Record<string, number> = {};
  /** per servo: damping gain / stiffness (s), for velocity feed-forward */
  private ff: Record<string, number> = {};
  private geomGroup = new Map<number, ProbeGroup>();
  private wheelGeoms = new Set<number>();
  private padGeoms: Record<Side, number[]> = { L: [], R: [] };
  private fingerNodes: Record<string, THREE.Object3D> = {};
  /** servo set-points (what each motor is told to hold) */
  readonly sp = { shaft: ROBOT.shaft.rest, hip: 0, pan: 0, tilt: 0, arm: { L: restArm('L'), R: restArm('R') } as Record<Side, ArmAngles> };
  /** commanded base velocity (smoothly ramped) */
  private vRef = new THREE.Vector2();
  private wRef = 0;
  /** where the base holds still when the operator isn't driving (wheel motors hold position) */
  private hold: { x: number; z: number; yaw: number } | null = null;
  private totalMass = 50;

  // ---------------------------------------------------------------- model
  /** MuJoCo bodies, joints, motors and contact shapes for this robot, standing at `spawnPos`. */
  buildXml(spawnPos: THREE.Vector3, spawnYaw = 0): RobotXml & { assets: string } {
    this.spawn.pos.copy(spawnPos);
    this.spawn.yaw = spawnYaw;
    const M = ROBOT_DYNAMICS.masses;
    const D = ROBOT_DYNAMICS.motors;
    const G = ROBOT.gripper;
    const H = MUJOCO.hard;
    const P = MUJOCO.pad;
    const robotGeom = (name: string, a: Record<string, string | number>) =>
      `<geom ${attrs({ name, friction: vec(0.6, H.torsion, H.roll), solref: vec(...H.solref), solimp: vec(...H.solimp), condim: 3, group: 2, ...a })}/>`;
    const cyl = (name: string, r: number, hh: number, pos: THREE.Vector3, axis: 'x' | 'y', mass: number) =>
      robotGeom(name, { type: 'cylinder', size: vec(r, hh), pos: v3(pos), quat: mjQuat(axis === 'y' ? Z_TO_Y : Z_TO_X), mass });
    const box = (name: string, h: [number, number, number], pos: THREE.Vector3, mass: number, extra: Record<string, string | number> = {}) =>
      robotGeom(name, { type: 'box', size: vec(...h), pos: v3(pos), mass, ...extra });
    const capsuleY = (name: string, y0: number, y1: number, r: number, mass: number) =>
      robotGeom(name, { type: 'capsule', fromto: vec(0, y0, 0, 0, y1, 0), size: vec(r), mass });
    const V = (x: number, y: number, z: number) => new THREE.Vector3(x, y, z);
    const hinge = (name: string, axis: THREE.Vector3, range: [number, number] | null, m: { armature: number; damping: number; frictionloss: number }) =>
      `<joint ${attrs({ name, type: 'hinge', axis: v3(axis), range: range ? vec(...range) : undefined, armature: m.armature, damping: m.damping, frictionloss: m.frictionloss })}/>`;
    const slide = (name: string, axis: THREE.Vector3, range: [number, number], m: { armature: number; damping: number; frictionloss: number }) =>
      `<joint ${attrs({ name, type: 'slide', axis: v3(axis), range: vec(...range), armature: m.armature, damping: m.damping, frictionloss: m.frictionloss })}/>`;
    const smallInertia = (mass: number) => `<inertial pos="0 0 0" mass="${mass}" diaginertia="2e-4 2e-4 2e-4"/>`;

    // joint ranges (right-arm convention; the left arm mirrors abd, roll and wrist yaw)
    const A = ROBOT.arm;
    const range = (k: keyof ArmAngles, s: Side): [number, number] => {
      const lim = A[k];
      return s === 'R' || !['abd', 'roll', 'wristYaw'].includes(k) ? [lim.min, lim.max] : [-lim.max, -lim.min];
    };
    const motorOf = (k: keyof ArmAngles) => (k === 'pitch' || k === 'abd' ? D.shoulder : k === 'elbow' ? D.elbow : D.wrist);

    // rest offsets of each node relative to its parent node (all rest rotations are identity)
    const off = (n: string) => this.rest.get(this.j[n])!.pos;
    const wheelGeoms = [0, 1, 2, 3]
      .map((i) => this.j[`JNT_Wheel_${i}`])
      .filter(Boolean)
      .map((w, i) =>
        robotGeom(`rw_${i}`, {
          type: 'sphere', size: vec(0.045), pos: vec(w.position.x, 0.045, w.position.z), mass: M.wheel,
          // the wheels roll: almost no friction of their own; the drive force comes from the traction model.
          // priority: this geom's friction wins over the floor's (MuJoCo otherwise takes the larger one)
          friction: vec(0.02, 0, 0), priority: 1, condim: 3,
        }),
      )
      .join('');

    const arm = (s: Side) => {
      const k = (key: keyof ArmAngles) => jointName(key, s);
      const pads = (['A', 'B'] as const)
        .map((f) => {
          const dir = f === 'A' ? -1 : 1;
          const n = `JNT_Finger${f}_${s}`;
          return `<body name="${n}" pos="${v3(off(n))}">
              ${slide(jawJoint(f, s), V(0, 0, dir), [G.closed, G.travel], D.jaw)}
              ${box(`rg_${s}_pad${f}`, [0.021, 0.046, 0.012], V(0, -0.046, dir * 0.012), G.fingerMass, {
                friction: vec(P.friction, P.torsion, P.roll), condim: 6, solref: vec(...P.solref), solimp: vec(...P.solimp), priority: 1,
              })}
            </body>`;
        })
        .join('');
      return `<body name="JNT_ShoulderPitch_${s}" pos="${v3(off(`JNT_ShoulderPitch_${s}`))}">
        ${cyl(`rg_${s}_disc`, 0.098, 0.039, V(0, 0, 0), 'x', M.shoulderDisc)}
        <body name="JNT_ShoulderAbd_${s}" pos="${v3(off(`JNT_ShoulderAbd_${s}`))}">
          ${hinge(k('abd'), Z, range('abd', s), D.shoulder)}
          ${hinge(k('pitch'), X, range('pitch', s), D.shoulder)}
          ${capsuleY(`rg_${s}_upper`, -0.03, -0.23, 0.05, M.upperArm)}
          <body name="JNT_Elbow_${s}" pos="${v3(off(`JNT_Elbow_${s}`))}">
            ${hinge(k('elbow'), X, range('elbow', s), D.elbow)}
            ${capsuleY(`rg_${s}_fore`, -0.035, -0.195, 0.045, M.forearm)}
            <body name="JNT_WristRoll_${s}" pos="${v3(off(`JNT_WristRoll_${s}`))}">
              ${hinge(k('roll'), Y, range('roll', s), motorOf('roll'))}
              ${smallInertia(M.wristLink)}
              <body name="JNT_WristPitch_${s}" pos="${v3(off(`JNT_WristPitch_${s}`))}">
                ${hinge(k('wristPitch'), X, range('wristPitch', s), motorOf('wristPitch'))}
                ${smallInertia(M.wristLink)}
                <body name="JNT_WristYaw_${s}" pos="${v3(off(`JNT_WristYaw_${s}`))}">
                  ${hinge(k('wristYaw'), Z, range('wristYaw', s), motorOf('wristYaw'))}
                  ${box(`rg_${s}_palm`, [0.029, 0.032, 0.028], V(0, -0.06, 0), M.palm * 0.7)}
                  ${box(`rg_${s}_palm2`, [0.024, 0.028, 0.02], V(0, -0.055, -0.062), M.palm * 0.3)}
                  ${pads}
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>`;
    };

    const B = ROBOT.base;
    const R = ROBOT;
    const spawnQ = new THREE.Quaternion().setFromAxisAngle(Y, spawnYaw);
    const worldbody = `
    <body name="${BASE_BODY}" pos="${vec(spawnPos.x, 0, spawnPos.z)}" quat="${mjQuat(spawnQ)}">
      <freejoint name="robot_free"/>
      ${cyl('rg_base_shell', B.radius, 0.075, V(0, 0.095, 0), 'y', M.baseShell)}
      ${box('rg_base_column', [0.035, 0.195, 0.035], V(0, 0.365, 0), M.baseColumn)}
      ${wheelGeoms}
      <body name="JNT_Shaft" pos="${v3(off('JNT_Shaft'))}">
        ${slide('shaft', Y, [R.shaft.min, R.shaft.max], D.shaft)}
        ${box('rg_column_0', [0.028, 0.265, 0.028], V(0, -0.115, 0), M.mast)}
        <body name="JNT_Hip" pos="${v3(off('JNT_Hip'))}">
          ${hinge('hip', X.clone().negate(), [R.hip.min, R.hip.max], D.hip)}
          ${robotGeom('rg_torso_core', { type: 'sphere', size: vec(0.104), mass: M.torsoCore })}
          ${robotGeom('rg_torso_box', { type: 'mesh', mesh: 'torso_rounded', pos: vec(0, 0.205, 0), mass: M.torso })}
          <body name="JNT_HeadPan" pos="${v3(off('JNT_HeadPan'))}">
            ${hinge('pan', Y, [R.head.panMin, R.head.panMax], D.head)}
            ${smallInertia(0.2)}
            <body name="JNT_HeadTilt" pos="${v3(off('JNT_HeadTilt'))}">
              ${hinge('tilt', X, [R.head.tiltMin, R.head.tiltMax], D.head)}
              ${cyl('rg_head_0', 0.095, 0.088, V(0, 0, 0), 'x', M.head)}
            </body>
          </body>
          ${arm('L')}
          ${arm('R')}
        </body>
      </body>
    </body>`;

    // servos (position control with a torque/force limit), critically damped
    const servo = (name: string, joint: string, kp: number, force: number) =>
      `    <position ${attrs({ name, joint, kp, dampratio: 1, forcerange: vec(-force, force) })}/>`;
    const actuators = [
      servo('m_shaft', 'shaft', D.shaft.kp, D.shaft.force),
      servo('m_hip', 'hip', D.hip.kp, D.hip.force),
      servo('m_pan', 'pan', D.head.kp, D.head.force),
      servo('m_tilt', 'tilt', D.head.kp, D.head.force),
      ...SIDES.flatMap((s) => [
        ...ARM_KEYS.map((key) => servo(`m_${jointName(key, s)}`, jointName(key, s), motorOf(key).kp, motorOf(key).force)),
        ...(['A', 'B'] as const).map((f) => servo(`m_${jawJoint(f, s)}`, jawJoint(f, s), G.stiffness, G.maxForce)),
      ]),
    ].join('\n');

    // parts that touch at rest / by construction never collide with each other (the real robot's
    // cabling and covers make them one piece); everything else -- arm vs torso, arm vs arm -- does
    const ex = (a: string, b: string) => `    <exclude body1="${a}" body2="${b}"/>`;
    const contact = [
      ex(BASE_BODY, 'JNT_Hip'),
      ex('JNT_Hip', 'JNT_HeadTilt'),
      ex('JNT_Shaft', 'JNT_HeadTilt'),
      ...SIDES.flatMap((s) => [
        ex('JNT_Hip', `JNT_ShoulderAbd_${s}`),
        ex(`JNT_ShoulderPitch_${s}`, `JNT_Elbow_${s}`),
        ex(`JNT_Elbow_${s}`, `JNT_WristYaw_${s}`),
        ex(`JNT_Elbow_${s}`, `JNT_FingerA_${s}`),
        ex(`JNT_Elbow_${s}`, `JNT_FingerB_${s}`),
        ex(`JNT_WristPitch_${s}`, `JNT_FingerA_${s}`),
        ex(`JNT_WristPitch_${s}`, `JNT_FingerB_${s}`),
      ]),
    ].join('\n');

    // torso: a box with 6 cm rounded edges, as a convex hull (MuJoCo has no rounded-box primitive)
    const assets = `<mesh name="torso_rounded" vertex="${roundedBoxVertices(0.1, 0.0625, 0.045, 0.06).map((v) => vec(v.x, v.y, v.z)).join(' ')}"/>`;
    void PHYSICS;
    return { worldbody, actuators, contact, assets };
  }

  // ---------------------------------------------------------------- runtime binding
  /** Connect to the compiled world (call once after MjWorld.create). */
  attach(w: MjWorld) {
    this.w = w;
    const m = w.model;
    this.baseBody = w.bodyId(BASE_BODY);
    this.base = w.freeBody(BASE_BODY) as MjBodyHandle;
    this.totalMass = m.body_subtreemass[this.baseBody];
    const joints = ['shaft', 'hip', 'pan', 'tilt', ...SIDES.flatMap((s) => [...ARM_KEYS.map((k) => jointName(k, s)), jawJoint('A', s), jawJoint('B', s)])];
    for (const n of joints) {
      const j = w.jointId(n);
      this.jq[n] = { q: w.jointQposAdr(j), d: w.jointDofAdr(j) };
      this.act[n] = w.actuatorId(`m_${n}`);
      // MuJoCo position servo: force = kp (ctrl - q) - kv q'. Commanding ctrl = sp + (kv/kp) v makes it
      // a proper tracking servo, force = kp (sp - q) + kv (v - q'), with no lag while moving.
      const a = this.act[n];
      const kp = m.actuator_gainprm[10 * a];
      const kv = -m.actuator_biasprm[10 * a + 2];
      this.ff[n] = kp > 0 ? kv / kp : 0;
    }
    for (let g = 0; g < m.ngeom; g++) {
      const name: string = this.geomName(g);
      if (!name.startsWith('r')) continue;
      if (name.startsWith('rw_')) this.wheelGeoms.add(g);
      const grp = /^rg_(base|column|torso|head|L|R)_/.exec(name)?.[1] as ProbeGroup | undefined;
      if (grp) this.geomGroup.set(g, grp);
      if (name.startsWith('rw_')) this.geomGroup.set(g, 'base');
      const pad = /^rg_([LR])_pad/.exec(name);
      if (pad) this.padGeoms[pad[1] as Side].push(g);
    }
    for (const s of SIDES) for (const f of ['A', 'B'] as const) this.fingerNodes[jawJoint(f, s)] = this.j[`JNT_Finger${f}_${s}`];
    this.reset();
  }

  private geomName(g: number): string {
    const m = this.w.model;
    const adr = m.name_geomadr[g];
    const names: Uint8Array = m.names;
    let s = '';
    for (let i = adr; i < names.length && names[i] !== 0; i++) s += String.fromCharCode(names[i]);
    return s;
  }

  private q(n: string) {
    return this.w.qpos[this.jq[n].q];
  }

  // ---------------------------------------------------------------- state
  /** Jaw openings (m): L-A, L-B, R-A, R-B, for drawing on another device. */
  fingerOpenings() {
    return SIDES.flatMap((s) => (['A', 'B'] as const).map((f) => this.fingerOpen.get(this.fingerNodes[jawJoint(f, s)]) ?? this.state.jaw[s]));
  }

  /** How far the wheels have turned (rad). */
  get wheelAngle() {
    return this.wheelSpin;
  }

  /** Put the robot back at its spawn point in its rest pose (props are reset separately). */
  override reset() {
    const qpos = this.w.qpos;
    const qvel = this.w.qvel;
    const free = this.base as MjBodyHandle;
    const q0 = new THREE.Quaternion().setFromAxisAngle(Y, this.spawn.yaw);
    free.setTranslation({ x: this.spawn.pos.x, y: 0, z: this.spawn.pos.z });
    free.setRotation(q0);
    free.setLinvel({ x: 0, y: 0, z: 0 });
    free.setAngvel({ x: 0, y: 0, z: 0 });
    const rest: Record<string, number> = { shaft: ROBOT.shaft.rest, hip: 0, pan: 0, tilt: 0 };
    for (const s of SIDES) {
      const a = restArm(s);
      for (const k of ARM_KEYS) rest[jointName(k, s)] = a[k];
      rest[jawJoint('A', s)] = rest[jawJoint('B', s)] = ROBOT.gripper.travel;
    }
    for (const [n, v] of Object.entries(rest)) {
      qpos[this.jq[n].q] = v;
      qvel[this.jq[n].d] = 0;
      this.w.ctrl[this.act[n]] = v;
    }
    this.sp.shaft = ROBOT.shaft.rest;
    this.sp.hip = this.sp.pan = this.sp.tilt = 0;
    this.sp.arm = { L: restArm('L'), R: restArm('R') };
    Object.assign(this.targets, { shaft: ROBOT.shaft.rest, hip: 0, pan: 0, tilt: 0 });
    this.targets.wristPos = { L: null, R: null };
    this.targets.wristQuat = { L: null, R: null };
    this.grip = { L: 0, R: 0 };
    this.engaged.L = this.engaged.R = true;
    this.cmd = { L: null, R: null };
    this.blockedTime = { L: 0, R: 0 };
    for (const sd of SIDES) Object.assign(this.jawCmd[sd], { pos: ROBOT.gripper.travel, vel: 0 });
    Object.assign(this.vel, { shaft: 0, hip: 0, pan: 0, tilt: 0 });
    this.vel.arm.L = zeroArm();
    this.vel.arm.R = zeroArm();
    this.vRef.set(0, 0);
    this.wRef = 0;
    this.hold = null;
    const x = this.w.xfrc;
    for (let i = 0; i < 6; i++) x[6 * this.baseBody + i] = 0;
    this.w.forward();
    this.postStep();
  }

  /** Read the joints MuJoCo actually reached and pose the visual rig there. */
  override postStep() {
    const s = this.state;
    s.shaft = this.q('shaft');
    s.hip = this.q('hip');
    s.pan = this.q('pan');
    s.tilt = this.q('tilt');
    for (const side of SIDES) {
      for (const k of ARM_KEYS) s.arm[side][k] = this.q(jointName(k, side));
      const a = this.q(jawJoint('A', side));
      const b = this.q(jawJoint('B', side));
      this.fingerOpen.set(this.fingerNodes[jawJoint('A', side)], a);
      this.fingerOpen.set(this.fingerNodes[jawJoint('B', side)], b);
      s.jaw[side] = (a + b) / 2;
    }
    this.pose();
  }

  override syncRootToBase(_alpha: number) {
    this.w.bodyPos(this.baseBody, this.root.position);
    this.w.bodyQuat(this.baseBody, this.root.quaternion);
  }

  override get yaw() {
    const r = this.base.rotation();
    const f = new THREE.Vector3(0, 0, -1).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w));
    return Math.atan2(-f.x, -f.z);
  }

  override get speed() {
    const v = this.base.linvel();
    return Math.hypot(v.x, v.z);
  }

  // ---------------------------------------------------------------- control
  override preStep(cmd: RobotCommand, dt: number) {
    const s = this.state;
    const T = this.targets;
    const R = ROBOT;
    const L = ROBOT_DYNAMICS.lead;
    const V = this.vel;
    const sp = this.sp;
    this.pose();
    const touching = this.touchingStatic();

    // --- shaft, hip, head: motor-profiled set-points that never run far ahead of the real joint
    T.shaft = clamp(T.shaft + cmd.shaft * R.shaft.speed * dt, R.shaft.min, R.shaft.max);
    const servo1 = (k: Axis1, target: number, lim: MotorLimits, lead: number) => {
      const r = motor(sp[k], V[k], target, lim, dt);
      const lo = s[k] - lead;
      const hi = s[k] + lead;
      const stalled = r.pos < lo || r.pos > hi;
      // held back to within `lead` of the real joint, but never moved faster than the motor can
      sp[k] = stalled ? approach(sp[k], clamp(r.pos, lo, hi), lim.vmax * dt) : r.pos;
      V[k] = stalled ? 0 : r.vel;
      return stalled;
    };
    const shaftStall = servo1('shaft', T.shaft, { vmax: R.shaft.speed, amax: R.shaft.accel }, L.shaft);
    if (shaftStall) T.shaft = clamp(T.shaft, s.shaft - L.shaft, s.shaft + L.shaft); // don't wind up
    const bodyTouch = touching.has('torso') || touching.has('head');
    const hipStall = servo1('hip', clamp(T.hip, R.hip.min, R.hip.max), { vmax: R.hip.speed, amax: R.hip.accel }, bodyTouch ? ROBOT_DYNAMICS.touchLead.hip : L.hip);
    const headLim = { vmax: R.head.speed, amax: R.head.accel };
    servo1('pan', clamp(T.pan, R.head.panMin, R.head.panMax), headLim, L.head);
    servo1('tilt', clamp(T.tilt, R.head.tiltMin, R.head.tiltMax), headLim, L.head);
    // the lean is blocked when the hip is short of where the operator leans and the torso or head is
    // pressing on something (or the hip motor has stalled outright)
    this.blocked.lean = T.hip > s.hip + 0.02 && (hipStall || bodyTouch);
    this.blocked.body = shaftStall || this.blocked.lean;

    // --- arms: hand command -> IK (in the torso frame as it really is) -> joint set-points
    const hipQInv = new THREE.Quaternion().setFromAxisAngle(X, s.hip);
    const AM = R.arm.motor;
    const LIMS: Record<keyof ArmAngles, MotorLimits> = {
      pitch: AM.shoulder, abd: AM.shoulder, elbow: AM.elbow, roll: AM.wrist, wristPitch: AM.wrist, wristYaw: AM.wrist,
    };
    for (const side of SIDES) {
      const p = T.wristPos[side];
      const q = T.wristQuat[side];
      const set = sp.arm[side];
      const va = V.arm[side];
      const meas = s.arm[side];
      const wNow = this.wristInCarriage(side);
      // "put it back": pause when stuck or when the operator's hand is far from the robot's
      if (p && q) {
        const err = wNow.pos.distanceTo(p);
        const angErr = wNow.quat.angleTo(q);
        const lastT = this.lastTarget[side];
        if (lastT.distanceTo(p) > 0.01 || err < this.bestErr[side] - 0.002) {
          this.blockedTime[side] = 0;
          this.bestErr[side] = err;
          lastT.copy(p);
        }
        const stuck = this.blockedTime[side] > CLUTCH.stuckTime && err > CLUTCH.blockedDist;
        if (CLUTCH.enabled && this.engaged[side] && (stuck || err > CLUTCH.maxDist)) {
          this.engaged[side] = false;
          // hold exactly where it is now (not where it was being pushed to)
          Object.assign(set, meas);
          for (const k of ARM_KEYS) va[k] = 0;
          this.onArmPaused(side, stuck ? 'stuck' : 'too far');
        } else if (!this.engaged[side] && (!CLUTCH.enabled || (err < CLUTCH.resumeDist && angErr < CLUTCH.resumeAngle))) {
          this.engaged[side] = true;
          this.onArmResumed(side);
        }
      }

      let reached = true;
      let stalled = false;
      if (p && q && this.engaged[side]) {
        // the command point moves in a straight line toward the operator's hand, never far ahead of the real hand
        let c = this.cmd[side];
        if (!c) c = this.cmd[side] = { pos: wNow.pos.clone(), quat: wNow.quat.clone() };
        const step = _v.copy(p).sub(c.pos);
        const len = step.length();
        const maxStep = CART.speed * dt;
        if (len > maxStep) step.multiplyScalar(maxStep / len);
        c.pos.add(step);
        const lead = _v2.copy(c.pos).sub(wNow.pos);
        if (lead.length() > CART.maxLead) c.pos.copy(wNow.pos).add(lead.setLength(CART.maxLead));
        const ang = c.quat.angleTo(q);
        if (ang > 1e-6) c.quat.slerp(q, Math.min(1, (CART.turnRate * dt) / ang));
        // inverse kinematics for that point (branch continuity from the current set-points)
        _v3.copy(c.pos).sub(this.geo.hipInCarriage).applyQuaternion(hipQInv).sub(this.geo.shoulder[side]);
        _q.copy(hipQInv).multiply(c.quat);
        const r = solveArm(_v3, _q, side, _goal, this.geo.L1, this.geo.L2, R.arm, set);
        reached = r.reached;
        // The shoulder's out/in joint turns about the forward axis, so its angle is set by which side of
        // that axis the hand is on. A hand passing in front of the shoulder can need it to swing most of
        // a half turn within a few centimetres, far faster than the motor can turn. If the other joints
        // waited for it, the hand would stall. So the out/in joint follows at its own pace, and the
        // other joints are solved for the angle it really has: the hand keeps moving, and is off only
        // sideways, by less than its distance from the axis. Right on the axis the angle hardly matters,
        // so there the joint is slowed down and does not chase it.
        const fromAxis = Math.hypot(_v3.x, _v3.y);
        const pace = clamp((fromAxis - CART.axisZone[0]) / (CART.axisZone[1] - CART.axisZone[0]), 0.05, 1);
        const abdGoal = _goal.abd;
        const abdLim = { vmax: LIMS.abd.vmax * pace, amax: LIMS.abd.amax * pace };
        const abdNext = motor(set.abd, va.abd, abdGoal, abdLim, dt).pos;
        solveArmAtAbd(_v3, _q, side, abdNext, _goal, this.geo.L1, this.geo.L2, R.arm);
        _goal.abd = abdGoal;
        // the other joints move in sync (the hand path stays straight), within each motor's limits; pressing
        // on something, the arm keeps only a gentle touch (contact detection)
        const jointLead = touching.has(side) ? ROBOT_DYNAMICS.touchLead.arm : L.arm;
        let tMax = 0;
        for (const k of ARM_KEYS) if (k !== 'abd') tMax = Math.max(tMax, Math.abs(_goal[k] - set[k]) / LIMS[k].vmax);
        for (const k of ARM_KEYS) {
          const share = tMax > 1e-6 ? Math.min(1, Math.abs(_goal[k] - set[k]) / LIMS[k].vmax / tMax) : 1;
          const lim = k === 'abd' ? abdLim : { vmax: LIMS[k].vmax * Math.max(0.05, share), amax: LIMS[k].amax * Math.max(0.05, share) };
          const m = motor(set[k], va[k], _goal[k], lim, dt);
          const lo = meas[k] - jointLead;
          const hi = meas[k] + jointLead;
          if (m.pos < lo || m.pos > hi) {
            stalled = true;
            set[k] = approach(set[k], clamp(m.pos, lo, hi), LIMS[k].vmax * dt);
            va[k] = 0;
          } else {
            set[k] = m.pos;
            va[k] = m.vel;
          }
        }
      } else {
        // paused / no target: the servos hold their last set-point, braking any motion smoothly
        this.cmd[side] = null;
        for (const k of ARM_KEYS) {
          const brakeTo = set[k] + (Math.sign(va[k]) * va[k] * va[k]) / (2 * LIMS[k].amax);
          const m = motor(set[k], va[k], brakeTo, LIMS[k], dt);
          set[k] = m.pos;
          va[k] = m.vel;
        }
      }
      this.blocked[side] = stalled || touching.has(side);
      this.blockedTime[side] = this.blocked[side] ? this.blockedTime[side] + dt : 0;
      this.reached[side] = reached && !this.blocked[side];
    }

    // --- write every servo set-point
    const ctrl = this.w.ctrl;
    const out = (n: string, pos: number, vel: number) => (ctrl[this.act[n]] = pos + this.ff[n] * vel);
    out('shaft', sp.shaft, V.shaft);
    out('hip', sp.hip, V.hip);
    out('pan', sp.pan, V.pan);
    out('tilt', sp.tilt, V.tilt);
    const G = R.gripper;
    for (const side of SIDES) {
      for (const k of ARM_KEYS) out(jointName(k, side), sp.arm[side][k], V.arm[side][k]);
      const want = G.travel + (G.closed - G.travel) * clamp(this.grip[side], 0, 1);
      stepAxis(this.jawCmd[side], want, { vmax: G.speed, amax: G.accel }, dt);
      ctrl[this.act[jawJoint('A', side)]] = this.jawCmd[side].pos;
      ctrl[this.act[jawJoint('B', side)]] = this.jawCmd[side].pos;
    }

    this.drive(cmd, dt, touching);
  }

  /**
   * Mecanum base through wheel traction: the wheel motors push the robot toward the commanded
   * velocity, but never harder than the wheels' grip on the floor (mu x the load on them). So it
   * accelerates like a 40 kg machine, spins its wheels if it pushes against something immovable,
   * and loses drive on a wheel that lifts.
   */
  private drive(cmd: RobotCommand, dt: number, touching: Set<ProbeGroup>) {
    const B = ROBOT.base;
    const yaw = this.yaw;
    const fwd = _v4.set(-Math.sin(yaw), 0, -Math.cos(yaw));
    const right = _v5.set(Math.cos(yaw), 0, -Math.sin(yaw));
    const dx = fwd.x * cmd.forward * B.maxSpeed + right.x * cmd.strafe * B.maxSpeed;
    const dz = fwd.z * cmd.forward * B.maxSpeed + right.z * cmd.strafe * B.maxSpeed;
    // smooth reference (the operator never gets a jolt)
    const ex = dx - this.vRef.x;
    const ez = dz - this.vRef.y;
    const e = Math.hypot(ex, ez);
    const k = e > B.maxAccel * dt ? (B.maxAccel * dt) / e : 1;
    this.vRef.x += ex * k;
    this.vRef.y += ez * k;
    this.wRef = approach(this.wRef, cmd.turn * B.maxTurnRate, B.maxTurnAccel * dt);

    // load on the wheels
    let load = 0;
    const cs = this.w.contacts();
    for (let i = 0; i < cs.length; i++) {
      const c = cs[i];
      if (c.depth < 0) continue;
      if (this.wheelGeoms.has(c.geom1) || this.wheelGeoms.has(c.geom2)) load += Math.max(0, this.w.contactNormalForce(i));
    }
    const mu = ROBOT_DYNAMICS.wheelMu;
    const tau = ROBOT_DYNAMICS.driveTau;
    const lv = this.base.linvel();
    const av = this.base.angvel();
    let fx = (this.totalMass * (this.vRef.x - lv.x)) / tau;
    let fz = (this.totalMass * (this.vRef.y - lv.z)) / tau;
    // stopped: the wheel motors hold the robot where it is (a push doesn't roll it away), like
    // a real drive in position hold -- a stiff spring + the damping above, within the motor limits
    const idle = Math.hypot(this.vRef.x, this.vRef.y) < 1e-3 && Math.abs(this.wRef) < 1e-3 && Math.hypot(dx, dz) < 1e-3 && Math.abs(cmd.turn) < 1e-3;
    const bp = this.base.translation();
    if (!idle) this.hold = null;
    else if (!this.hold) this.hold = { x: bp.x, z: bp.z, yaw };
    let holdTorque = 0;
    if (this.hold) {
      const k = this.totalMass / (tau * tau);
      fx += k * (this.hold.x - bp.x);
      fz += k * (this.hold.z - bp.z);
      let dyaw = this.hold.yaw - yaw;
      dyaw = Math.atan2(Math.sin(dyaw), Math.cos(dyaw));
      holdTorque = ((this.totalMass * 0.12) / (tau * tau)) * dyaw;
    }
    const fMax = Math.min(mu * load, ROBOT_DYNAMICS.driveForce);
    const f = Math.hypot(fx, fz);
    if (f > fMax) {
      fx *= fMax / f;
      fz *= fMax / f;
    }
    const yawInertia = this.totalMass * 0.12; // ~ m r², r ≈ 0.35 m
    const tMax = Math.min(mu * load * 0.2, ROBOT_DYNAMICS.driveTorque); // wheels ~0.2 m from the centre
    const ty = clamp((yawInertia * (this.wRef - av.y)) / tau + holdTorque, -tMax, tMax);
    const x = this.w.xfrc;
    const o = 6 * this.baseBody;
    x[o] = fx;
    x[o + 1] = 0;
    x[o + 2] = fz;
    x[o + 3] = 0;
    x[o + 4] = ty;
    x[o + 5] = 0;

    const commanding = Math.hypot(dx, dz) > 0.05 || Math.abs(cmd.turn) > 0.05;
    const slow = Math.hypot(lv.x, lv.z) < 0.4 * Math.hypot(this.vRef.x, this.vRef.y) || Math.abs(av.y) < 0.4 * Math.abs(this.wRef);
    const bodyTouch = ['column', 'torso', 'head', 'L', 'R'].some((g) => touching.has(g as ProbeGroup)) || this.baseTouching(cs);
    this.blocked.base = commanding && slow && bodyTouch;
    this.wheelSpin += ((lv.x * fwd.x + lv.z * fwd.z) / 0.045) * dt;
  }

  // ---------------------------------------------------------------- contact queries
  private isStatic(g: number) {
    return this.w.geomBody(g) === 0;
  }

  /** Which robot parts are touching the kitchen's fixed surfaces right now. */
  private touchingStatic() {
    const out = new Set<ProbeGroup>();
    for (const c of this.w.contacts()) {
      if (c.depth < 0) continue;
      const g1 = this.geomGroup.get(c.geom1);
      const g2 = this.geomGroup.get(c.geom2);
      if (g1 && this.isStatic(c.geom2) && !this.wheelGeoms.has(c.geom1)) out.add(g1);
      if (g2 && this.isStatic(c.geom1) && !this.wheelGeoms.has(c.geom2)) out.add(g2);
    }
    return out;
  }

  private baseTouching(cs = this.w.contacts()) {
    return cs.some(
      (c) =>
        c.depth >= 0 &&
        ((this.geomGroup.get(c.geom1) === 'base' && !this.wheelGeoms.has(c.geom1) && this.isStatic(c.geom2) && c.pos.y > 0.01) ||
          (this.geomGroup.get(c.geom2) === 'base' && !this.wheelGeoms.has(c.geom2) && this.isStatic(c.geom1) && c.pos.y > 0.01)),
    );
  }

  /** Total overlap (m) of the given robot parts with fixed surfaces (and optionally the robot itself). */
  override depth(groups: ReadonlySet<ProbeGroup>, includeSelf = false) {
    let sum = 0;
    for (const c of this.w.contacts()) {
      if (c.depth <= 0) continue;
      const g1 = this.geomGroup.get(c.geom1);
      const g2 = this.geomGroup.get(c.geom2);
      const robot1 = g1 !== undefined;
      const robot2 = g2 !== undefined;
      const hit =
        (g1 && groups.has(g1) && !this.wheelGeoms.has(c.geom1) && (this.isStatic(c.geom2) || (includeSelf && robot2))) ||
        (g2 && groups.has(g2) && !this.wheelGeoms.has(c.geom2) && (this.isStatic(c.geom1) || (includeSelf && robot1)));
      if (hit) sum += c.depth;
    }
    return sum;
  }

  override hits(groups: ReadonlySet<ProbeGroup>, includeSelf = false) {
    return this.depth(groups, includeSelf) > 0;
  }

  /**
   * How far into a grip that claw is, 0..1 (for the trigger motor). 0 while the claw is open, moving,
   * or shut on nothing. Once its jaws are stopped by something it is how far the trigger has gone on
   * from that first touch towards a full press: 1 at a full press whatever the size of the thing.
   * (The jaw motors' force is no use for this: it reaches its cap before a full press on a wide
   * thing, and never gets near it on a thin one.)
   */
  squeeze(side: Side) {
    const G = ROBOT.gripper;
    const want = this.jawCmd[side].pos;
    const force = this.w.actuatorForce;
    let over = 0;
    let room = 0;
    for (const f of ['A', 'B'] as const) {
      const at = this.q(jawJoint(f, side));
      // How far the jaw is held back from its set-point: read from its motor's push, which is that
      // distance x stiffness until the push reaches its cap (a jaw that is only moving trails its
      // set-point too, but pushes next to nothing), and from the distance itself beyond that.
      const push = Math.max(0, -force[this.act[jawJoint(f, side)]]);
      const back = push < G.maxForce * 0.999 ? push / G.stiffness : Math.max(push / G.stiffness, at - want);
      over += Math.max(0, back - HAPTICS.touch);
      room += Math.max(at - G.closed - HAPTICS.touch, MIN_SQUEEZE_ROOM); // ...of this much at a full press
    }
    return clamp(over / room, 0, 1);
  }

  /** Signed distance (m) between the closest left and right jaw pads (negative = pressed together). */
  private clawSigned() {
    let best = Infinity;
    for (const a of this.padGeoms.L)
      for (const b of this.padGeoms.R) best = Math.min(best, this.w.mj.mj_geomDistance(this.w.model, this.w.data, a, b, 1, null));
    return best;
  }
  override clawGap() {
    return Math.max(0, this.clawSigned());
  }
  override clawOverlap() {
    return Math.max(0, -this.clawSigned());
  }

  /** Start from a given arm pose (tests / scripted setups): joints, set-points and motors all agree. */
  setArmPose(side: Side, a: ArmAngles) {
    for (const k of ARM_KEYS) {
      this.w.qpos[this.jq[jointName(k, side)].q] = a[k];
      this.w.qvel[this.jq[jointName(k, side)].d] = 0;
      this.w.ctrl[this.act[jointName(k, side)]] = a[k];
    }
    Object.assign(this.sp.arm[side], a);
    this.vel.arm[side] = zeroArm();
    this.cmd[side] = null;
    this.w.forward();
    this.postStep();
  }

  /** MuJoCo geom ids of the base (for bump detection). */
  override colliderHandles() {
    const h = new Set<number>();
    for (const [g, grp] of this.geomGroup) if (grp === 'base' && !this.wheelGeoms.has(g)) h.add(g);
    return h;
  }

  /** Every MuJoCo geom that belongs to the robot. */
  robotGeoms() {
    return new Set(this.geomGroup.keys());
  }
}

/** Vertices of a box with rounded edges: inner half-extents (hx, hy, hz) grown by radius r. */
function roundedBoxVertices(hx: number, hy: number, hz: number, r: number) {
  const dirs: THREE.Vector3[] = [];
  for (let i = 0; i <= 4; i++) {
    const phi = (i / 4) * (Math.PI / 2);
    for (let k = 0; k <= 4; k++) {
      const th = (k / 4) * (Math.PI / 2);
      dirs.push(new THREE.Vector3(Math.cos(phi) * Math.cos(th), Math.sin(phi), Math.cos(phi) * Math.sin(th)));
    }
  }
  const out: THREE.Vector3[] = [];
  for (const sx of [-1, 1])
    for (const sy of [-1, 1])
      for (const sz of [-1, 1])
        for (const d of dirs) out.push(new THREE.Vector3(sx * (hx + r * d.x), sy * (hy + r * d.y), sz * (hz + r * d.z)));
  return out;
}

const _axis: Axis = { pos: 0, vel: 0 };
function motor(pos: number, vel: number, target: number, lim: MotorLimits, dt: number) {
  _axis.pos = pos;
  _axis.vel = vel;
  stepAxis(_axis, target, lim, dt);
  return { pos: _axis.pos, vel: _axis.vel };
}
const _goal: ArmAngles = zeroArm();
const _q = new THREE.Quaternion();
const _v = new THREE.Vector3();
const _v2 = new THREE.Vector3();
const _v3 = new THREE.Vector3();
const _v4 = new THREE.Vector3();
const _v5 = new THREE.Vector3();
void sidedAngles;
