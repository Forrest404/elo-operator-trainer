import * as THREE from 'three';
import { RAPIER, ROBOT_GROUPS } from '../physics/Physics';
import { ROBOT, PHYSICS, CLUTCH, CART } from '../config';
import { solveArm, sidedAngles, shoulderRotation, type ArmAngles, type Side } from './ArmIK';
import type { RobotCommand } from '../app/Controls';
import { mergeRigid } from '../render/merge';
import { stepAxis, type Axis, type MotorLimits } from './MotorProfile';
import { handToControllerFrame } from './HandFrame';

const X = new THREE.Vector3(1, 0, 0);
const Y = new THREE.Vector3(0, 1, 0);
const Z = new THREE.Vector3(0, 0, 1);
const SIDES: Side[] = ['L', 'R'];
const clamp = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v));
const approach = (cur: number, target: number, maxStep: number) => cur + clamp(target - cur, -maxStep, maxStep);

export interface JointState {
  shaft: number;
  hip: number; // forward lean, rad (>= 0)
  pan: number;
  tilt: number;
  arm: Record<Side, ArmAngles>;
  /** Current jaw opening per side (m, from physics). */
  jaw: Record<Side, number>;
}

export const restArm = (side: Side): ArmAngles => sidedAngles(ROBOT.restArm, side, { ...ROBOT.restArm });

/** Targets requested by the operator; the robot moves toward them at joint speed limits. */
export interface RobotTargets {
  shaft: number;
  hip: number;
  pan: number;
  tilt: number;
  wristPos: Record<Side, THREE.Vector3 | null>; // carriage frame
  wristQuat: Record<Side, THREE.Quaternion | null>; // carriage frame
}

interface KinLink {
  node: THREE.Object3D;
  body: RAPIER.RigidBody;
  prevPos: THREE.Vector3;
  prevQuat: THREE.Quaternion;
}

interface Finger {
  side: Side;
  node: THREE.Object3D;
  restLocal: THREE.Vector3;
  dir: number; // +1 opens towards +Z (palm frame), -1 towards -Z
  body: RAPIER.RigidBody;
  joint: RAPIER.PrismaticImpulseJoint;
  anchorLocal: THREE.Vector3; // in palm frame
}

/**
 * The ELO robot: visual rig from robot.glb + its physical body.
 *  - Mobile base: dynamic rigid body (yaw only), driven by wheel velocity with acceleration
 *    limits, so it is stopped by counters and can shove chairs.
 *  - Column, torso, head, arm links: kinematic bodies that follow the joint pose; they push props.
 *  - Gripper jaws: dynamic bodies on prismatic joints with force-limited motors. Objects are
 *    held only by contact force and pad friction.
 */
export class Robot {
  readonly root: THREE.Object3D;
  readonly j: Record<string, THREE.Object3D> = {};
  protected rest = new Map<THREE.Object3D, { pos: THREE.Vector3; quat: THREE.Quaternion }>();
  readonly state: JointState = {
    shaft: ROBOT.shaft.rest,
    hip: 0,
    pan: 0,
    tilt: 0,
    arm: { L: restArm('L'), R: restArm('R') },
    jaw: { L: ROBOT.gripper.travel, R: ROBOT.gripper.travel },
  };
  readonly targets: RobotTargets = {
    shaft: ROBOT.shaft.rest,
    hip: 0,
    pan: 0,
    tilt: 0,
    wristPos: { L: null, R: null },
    wristQuat: { L: null, R: null },
  };
  /** Measured geometry (from the model). */
  readonly geo = {
    L1: ROBOT.upperArm,
    L2: ROBOT.forearm,
    shoulder: { L: new THREE.Vector3(), R: new THREE.Vector3() } as Record<Side, THREE.Vector3>,
    hipInCarriage: new THREE.Vector3(),
    /** Robot eye (camera) and rest wrist poses in the carriage frame, hip upright, head centred. */
    eyeRest: new THREE.Vector3(),
    wristRest: { L: new THREE.Vector3(), R: new THREE.Vector3() } as Record<Side, THREE.Vector3>,
    wristRestQuat: { L: new THREE.Quaternion(), R: new THREE.Quaternion() } as Record<Side, THREE.Quaternion>,
    /** Robot wrist frame -> controller-style frame (-Z along the claw, +Y up): wristQuat * handFrame. */
    handFrame: { L: new THREE.Quaternion(), R: new THREE.Quaternion() } as Record<Side, THREE.Quaternion>,
    /** The rest hand's X/Y/Z axes (controller convention) in the carriage frame: what operators line up with. */
    restHandAxes: { L: new THREE.Quaternion(), R: new THREE.Quaternion() } as Record<Side, THREE.Quaternion>,
  };

  base!: RAPIER.RigidBody;
  private links: KinLink[] = [];
  private fingers: Finger[] = [];
  /** Per-jaw opening read back from physics (m). */
  protected fingerOpen = new Map<THREE.Object3D, number>();
  private palms: Record<Side, KinLink> = {} as any;
  protected wheelSpin = 0;
  grip: Record<Side, number> = { L: 0, R: 0 };
  readonly reached: Record<Side, boolean> = { L: true, R: true };
  /** Arm follows the operator's hand only while engaged; paused arms wait to be "picked back up". */
  readonly engaged: Record<Side, boolean> = { L: true, R: true };
  /** Cartesian hand command per arm (carriage frame), advanced toward the operator's hand each step. */
  protected cmd: Record<Side, { pos: THREE.Vector3; quat: THREE.Quaternion } | null> = { L: null, R: null };
  protected blockedTime: Record<Side, number> = { L: 0, R: 0 };
  protected bestErr: Record<Side, number> = { L: Infinity, R: Infinity };
  protected lastTarget: Record<Side, THREE.Vector3> = { L: new THREE.Vector3(1e9, 0, 0), R: new THREE.Vector3(1e9, 0, 0) };
  protected lastWrist: Record<Side, THREE.Vector3> = { L: new THREE.Vector3(), R: new THREE.Vector3() };
  protected lastWristQ: Record<Side, THREE.Quaternion> = { L: new THREE.Quaternion(), R: new THREE.Quaternion() };
  /** Commanded jaw opening per side (servo set-point, motor-profiled). */
  readonly jawCmd: Record<Side, Axis> = { L: { pos: ROBOT.gripper.travel, vel: 0 }, R: { pos: ROBOT.gripper.travel, vel: 0 } };
  onArmPaused: (side: Side, why: 'stuck' | 'too far') => void = () => {};
  onArmResumed: (side: Side) => void = () => {};
  /** Joint velocities (motor state). */
  readonly vel = { shaft: 0, hip: 0, pan: 0, tilt: 0, arm: { L: zeroArm(), R: zeroArm() } as Record<Side, ArmAngles> };
  protected spawn = { pos: new THREE.Vector3(), yaw: 0 };
  private world!: RAPIER.World;
  /** Collision probes: link shapes tested against the fixed kitchen before each motion. */
  private probes: Probe[] = [];
  /** Per arm: robot bodies that arm must not pass through (own torso/head/column/base, the other arm). */
  private selfObstacles: Record<Side, Probe[]> = { L: [], R: [] };
  /** True while that part of the robot is pressed against fixed geometry (for haptics/UI). */
  readonly blocked: Record<'body' | 'lean' | Side | 'base', boolean> = { body: false, lean: false, L: false, R: false, base: false };

  constructor(model: THREE.Object3D) {
    this.root = model.getObjectByName('ROBOT_Root') ?? model;
    this.root.traverse((o) => {
      if (o.name.startsWith('JNT_') || o.name === 'EYE_Cam' || o.name.startsWith('TCP_')) this.j[o.name] = o;
      if (o.name.startsWith('JNT_')) this.rest.set(o, { pos: o.position.clone(), quat: o.quaternion.clone() });
      if ((o as THREE.Mesh).isMesh) {
        o.castShadow = true;
        o.receiveShadow = true;
      }
    });
    // one draw call per material per moving part (Quest performance)
    mergeRigid(this.root, (o) => o.name.startsWith('JNT_') || o.name.startsWith('TCP_') || o.name === 'EYE_Cam');
    this.measure();
  }

  /** Read link lengths and frames from the model at its rest pose. */
  private measure() {
    const r = this.root;
    const saved = { ...this.state, arm: { L: { ...this.state.arm.L }, R: { ...this.state.arm.R } } };
    this.state.shaft = 0;
    this.state.hip = this.state.pan = this.state.tilt = 0;
    this.state.arm.L = { pitch: 0, abd: 0, elbow: 0, roll: 0, wristPitch: 0, wristYaw: 0 };
    this.state.arm.R = { ...this.state.arm.L };
    this.applyPose();
    r.updateMatrixWorld(true);
    const w = (n: string) => this.j[n].getWorldPosition(new THREE.Vector3());
    const toLocal = (n: string, frame: THREE.Object3D) => frame.worldToLocal(w(n));
    this.geo.L1 = w('JNT_ShoulderAbd_R').distanceTo(w('JNT_Elbow_R'));
    this.geo.L2 = w('JNT_Elbow_R').distanceTo(w('JNT_WristRoll_R'));
    for (const s of SIDES) this.geo.shoulder[s] = toLocal(`JNT_ShoulderAbd_${s}`, this.j.JNT_Hip);
    this.geo.hipInCarriage = toLocal('JNT_Hip', this.j.JNT_Shaft);
    this.geo.eyeRest = toLocal('EYE_Cam', this.j.JNT_Shaft);
    // rest arm pose
    this.state.arm.R = restArm('R');
    this.state.arm.L = restArm('L');
    this.applyPose();
    r.updateMatrixWorld(true);
    const shaftInv = new THREE.Quaternion();
    this.j.JNT_Shaft.getWorldQuaternion(shaftInv).invert();
    for (const s of SIDES) {
      this.geo.wristRest[s] = toLocal(`JNT_WristYaw_${s}`, this.j.JNT_Shaft);
      this.geo.wristRestQuat[s] = shaftInv.clone().multiply(this.j[`JNT_WristYaw_${s}`].getWorldQuaternion(new THREE.Quaternion()));
      this.geo.handFrame[s] = handToControllerFrame(this.geo.wristRestQuat[s]);
      this.geo.restHandAxes[s] = this.geo.wristRestQuat[s].clone().multiply(this.geo.handFrame[s]);
    }
    Object.assign(this.state, saved);
    this.applyPose();
  }

  // ---------------------------------------------------------------- pose
  private setRot(name: string, axis: THREE.Vector3, angle: number) {
    const n = this.j[name];
    const r = this.rest.get(n)!;
    n.quaternion.copy(r.quat).multiply(_q.setFromAxisAngle(axis, angle));
  }

  /** Write the joint state into the visual hierarchy (local transforms). */
  applyPose() {
    const s = this.state;
    const shaft = this.j.JNT_Shaft;
    shaft.position.copy(this.rest.get(shaft)!.pos).addScaledVector(Y, s.shaft);
    this.setRot('JNT_Hip', X, -s.hip);
    this.setRot('JNT_HeadPan', Y, s.pan);
    this.setRot('JNT_HeadTilt', X, s.tilt);
    for (const side of SIDES) {
      const a = s.arm[side];
      // shoulder: out/in (about forward Z) then up/down (about X), both at the shoulder cap; the big
      // orange disc stays with the torso
      this.setRot(`JNT_ShoulderPitch_${side}`, X, 0);
      const sh = this.j[`JNT_ShoulderAbd_${side}`];
      sh.quaternion.copy(this.rest.get(sh)!.quat).multiply(shoulderRotation(a.pitch, a.abd, _qs));
      this.setRot(`JNT_Elbow_${side}`, X, a.elbow);
      this.setRot(`JNT_WristRoll_${side}`, Y, a.roll);
      this.setRot(`JNT_WristPitch_${side}`, X, a.wristPitch);
      this.setRot(`JNT_WristYaw_${side}`, Z, a.wristYaw);
      for (const [f, dir] of [['A', -1], ['B', 1]] as const) {
        const n = this.j[`JNT_Finger${f}_${side}`];
        // each jaw is drawn (and collision-probed) where its own physics body is: when one jaw is
        // held back by a counter and the other isn't, they're not at the same opening
        n.position.copy(this.rest.get(n)!.pos).addScaledVector(Z, dir * (this.fingerOpen.get(n) ?? s.jaw[side]));
      }
    }
    for (let i = 0; i < 4; i++) {
      const w = this.j[`JNT_Wheel_${i}`];
      if (w) this.setRot(`JNT_Wheel_${i}`, X, this.wheelSpin);
    }
  }

  // ---------------------------------------------------------------- physics
  buildPhysics(world: RAPIER.World, spawnPos: THREE.Vector3, spawnYaw = 0) {
    this.spawn.pos.copy(spawnPos);
    this.spawn.yaw = spawnYaw;
    const B = ROBOT.base;
    const q = new THREE.Quaternion().setFromAxisAngle(Y, spawnYaw);
    this.base = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(spawnPos.x, 0, spawnPos.z)
        .setRotation(q)
        .setGravityScale(0)
        .enabledRotations(false, true, false)
        .enabledTranslations(true, false, true)
        .setLinearDamping(0)
        .setAngularDamping(0)
        .setCanSleep(false),
    );
    // base shell: frictionless (the wheels drive it), lower column fixed to it
    world.createCollider(
      RAPIER.ColliderDesc.cylinder(0.075, B.radius).setTranslation(0, 0.095, 0).setMass(B.mass - 3).setFriction(0.05)
        .setRestitution(0.05).setCollisionGroups(ROBOT_GROUPS).setActiveEvents(RAPIER.ActiveEvents.COLLISION_EVENTS),
      this.base,
    );
    world.createCollider(
      RAPIER.ColliderDesc.cuboid(0.035, 0.195, 0.035).setTranslation(0, 0.365, 0).setMass(3).setCollisionGroups(ROBOT_GROUPS),
      this.base,
    );
    this.syncRootToBase(1);
    this.applyPose();
    this.root.updateMatrixWorld(true);

    this.world = world;
    const kin = (node: string, shapes: RAPIER.ColliderDesc[], group: ProbeGroup, self = false) => {
      const n = this.j[node];
      for (const d of shapes) {
        const t = d.translation;
        const r = d.rotation;
        this.probes.push({ node: n, shape: d.shape, pos: new THREE.Vector3(t.x, t.y, t.z), rot: new THREE.Quaternion(r.x, r.y, r.z, r.w), group, self });
      }
      const p = n.getWorldPosition(new THREE.Vector3());
      const r = n.getWorldQuaternion(new THREE.Quaternion());
      const body = world.createRigidBody(RAPIER.RigidBodyDesc.kinematicPositionBased().setTranslation(p.x, p.y, p.z).setRotation(r));
      for (const s of shapes) world.createCollider(s.setCollisionGroups(ROBOT_GROUPS).setFriction(0.6), body);
      const link = { node: n, body, prevPos: p.clone(), prevQuat: r.clone() };
      this.links.push(link);
      return link;
    };
    const C = RAPIER.ColliderDesc;
    const column = kin('JNT_Shaft', [C.cuboid(0.028, 0.265, 0.028).setTranslation(0, -0.115, 0)], 'column');
    // torso: rounded box matching the model's 6 cm rounded edges
    const torso = kin('JNT_Hip', [C.ball(0.104), C.roundCuboid(0.1, 0.0625, 0.045, 0.06).setTranslation(0, 0.205, 0)], 'torso');
    const head = kin('JNT_HeadTilt', [C.cylinder(0.088, 0.095).setRotation(new THREE.Quaternion().setFromAxisAngle(Z, Math.PI / 2))], 'head');
    const armBodies: Record<Side, number[]> = { L: [], R: [] };
    for (const s of SIDES) {
      // (the shoulder disc is mounted on the torso, so it's not self-checked against it)
      const sh = kin(`JNT_ShoulderPitch_${s}`, [C.cylinder(0.039, 0.098).setRotation(new THREE.Quaternion().setFromAxisAngle(Z, Math.PI / 2))], s);
      const up = kin(`JNT_ShoulderAbd_${s}`, [C.capsule(0.1, 0.05).setTranslation(0, -0.13, 0)], s, true);
      const fo = kin(`JNT_Elbow_${s}`, [C.capsule(0.08, 0.045).setTranslation(0, -0.115, 0)], s, true);
      this.palms[s] = kin(`JNT_WristYaw_${s}`, [
        C.cuboid(0.029, 0.032, 0.028).setTranslation(0, -0.06, 0),
        C.cuboid(0.024, 0.028, 0.02).setTranslation(0, -0.055, -0.062),
      ], s, true);
      armBodies[s].push(sh.body.handle, up.body.handle, fo.body.handle, this.palms[s].body.handle);
    }
    // gripper jaws
    const G = ROBOT.gripper;
    for (const s of SIDES) {
      const palm = this.palms[s];
      for (const [f, dir] of [['A', -1], ['B', 1]] as const) {
        const node = this.j[`JNT_Finger${f}_${s}`];
        const anchorLocal = this.rest.get(node)!.pos.clone(); // finger rest position in the palm frame
        const p = node.getWorldPosition(new THREE.Vector3());
        const r = node.getWorldQuaternion(new THREE.Quaternion());
        const body = world.createRigidBody(
          RAPIER.RigidBodyDesc.dynamic().setTranslation(p.x, p.y, p.z).setRotation(r).setCcdEnabled(true)
            .setLinearDamping(2).setAngularDamping(2).setCanSleep(false).setAdditionalSolverIterations(4),
        );
        world.createCollider(
          C.cuboid(0.021, 0.046, 0.012).setTranslation(0, -0.046, dir * 0.012).setMass(G.fingerMass)
            .setFriction(G.padFriction).setRestitution(0).setCollisionGroups(ROBOT_GROUPS),
          body,
        );
        const params = RAPIER.JointData.prismatic(
          { x: anchorLocal.x, y: anchorLocal.y, z: anchorLocal.z },
          { x: 0, y: 0, z: 0 },
          { x: 0, y: 0, z: dir },
        );
        params.limitsEnabled = true;
        params.limits = [-0.012, G.travel];
        // the jaws are part of the claw's collision check too: the arm stops when a jaw tip touches
        // a table or counter (otherwise the palm-driven joint would drag the jaw through it)
        this.probes.push({
          node,
          shape: C.cuboid(0.021, 0.046, 0.012).shape,
          pos: new THREE.Vector3(0, -0.046, dir * 0.012),
          rot: new THREE.Quaternion(),
          group: s,
          self: true,
        });
        const joint = world.createImpulseJoint(params, palm.body, body, true) as RAPIER.PrismaticImpulseJoint;
        joint.configureMotorModel(RAPIER.MotorModel.ForceBased);
        this.fingers.push({ side: s, node, restLocal: this.rest.get(node)!.pos.clone(), dir, body, joint, anchorLocal });
        armBodies[s].push(body.handle);
      }
    }
    // self-collision: each arm is stopped by the robot's own body (base, column, torso, head) and by
    // the other arm, using their *current* poses (shape vs shape), arms checked one after the other
    this.probes.push(
      { node: this.root, shape: C.cylinder(0.075, ROBOT.base.radius).shape, pos: new THREE.Vector3(0, 0.095, 0), rot: new THREE.Quaternion(), group: 'base' },
      { node: this.root, shape: C.cuboid(0.035, 0.195, 0.035).shape, pos: new THREE.Vector3(0, 0.365, 0), rot: new THREE.Quaternion(), group: 'base' },
    );
    for (const sd of SIDES) {
      const other = sd === 'L' ? 'R' : 'L';
      this.selfObstacles[sd] = this.probes.filter((p) => ['base', 'column', 'torso', 'head', other].includes(p.group));
    }
    void column; void torso; void head; void armBodies;
  }

  /** Put the robot back at its spawn point in its rest pose. */
  reset() {
    this.fingerOpen.clear();
    const q = new THREE.Quaternion().setFromAxisAngle(Y, this.spawn.yaw);
    this.base.setTranslation({ x: this.spawn.pos.x, y: 0, z: this.spawn.pos.z }, true);
    this.base.setRotation(q, true);
    this.base.setLinvel({ x: 0, y: 0, z: 0 }, true);
    this.base.setAngvel({ x: 0, y: 0, z: 0 }, true);
    Object.assign(this.state, { shaft: ROBOT.shaft.rest, hip: 0, pan: 0, tilt: 0 });
    this.state.arm.R = restArm('R');
    this.state.arm.L = restArm('L');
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
    this.syncRootToBase(1);
    this.applyPose();
    this.root.updateMatrixWorld(true);
    for (const l of this.links) {
      l.node.getWorldPosition(l.prevPos);
      l.node.getWorldQuaternion(l.prevQuat);
      l.body.setTranslation(l.prevPos, true);
      l.body.setRotation(l.prevQuat, true);
    }
    for (const f of this.fingers) {
      const p = f.node.getWorldPosition(new THREE.Vector3());
      f.body.setTranslation(p, true);
      f.body.setRotation(f.node.getWorldQuaternion(new THREE.Quaternion()), true);
      f.body.setLinvel({ x: 0, y: 0, z: 0 }, true);
    }
  }

  protected _basePos = new THREE.Vector3();
  protected _baseQuat = new THREE.Quaternion();
  protected _prevBasePos = new THREE.Vector3();
  protected _prevBaseQuat = new THREE.Quaternion();

  /** Copy the base body pose into the visual root (alpha interpolates between physics steps). */
  syncRootToBase(alpha: number) {
    const t = this.base.translation();
    const r = this.base.rotation();
    this._basePos.set(t.x, 0, t.z);
    this._baseQuat.set(r.x, r.y, r.z, r.w);
    if (alpha >= 1) {
      this.root.position.copy(this._basePos);
      this.root.quaternion.copy(this._baseQuat);
    } else {
      this.root.position.lerpVectors(this._prevBasePos, this._basePos, alpha);
      this.root.quaternion.slerpQuaternions(this._prevBaseQuat, this._baseQuat, alpha);
    }
  }

  get yaw() {
    const r = this.base.rotation();
    return 2 * Math.atan2(r.y, r.w);
  }

  /** Horizontal speed of the base (m/s). */
  get speed() {
    const v = this.base.linvel();
    return Math.hypot(v.x, v.z);
  }

  /**
   * One physics substep: move joints toward their targets (speed-limited), drive the base,
   * update kinematic link targets and gripper motors. Call before world.step().
   */
  preStep(cmd: RobotCommand, dt: number) {
    const s = this.state;
    const T = this.targets;
    const R = ROBOT;
    // remember last physics pose for render interpolation
    const bt = this.base.translation();
    const br = this.base.rotation();
    this._prevBasePos.set(bt.x, 0, bt.z);
    this._prevBaseQuat.set(br.x, br.y, br.z, br.w);

    // Every motion is checked against the fixed kitchen (counters, tables, walls, floor) before it
    // happens: a link that would enter it stops at the surface, like the real robot's arm would.
    this.pose();
    const was = { body: this.hits(BODY), L: this.hits(ARM_L, true), R: this.hits(ARM_R, true) };

    // --- shaft, hip, head (move the whole upper body, arms included). Motor-profiled.
    const V = this.vel;
    T.shaft = clamp(T.shaft + cmd.shaft * R.shaft.speed * dt, R.shaft.min, R.shaft.max);
    const f0 = { shaft: s.shaft, hip: s.hip, pan: s.pan, tilt: s.tilt };
    const nShaft = motor(s.shaft, V.shaft, T.shaft, { vmax: R.shaft.speed, amax: R.shaft.accel }, dt);
    const nHip = motor(s.hip, V.hip, clamp(T.hip, R.hip.min, R.hip.max), { vmax: R.hip.speed, amax: R.hip.accel }, dt);
    const headLim = { vmax: R.head.speed, amax: R.head.accel };
    const nPan = motor(s.pan, V.pan, clamp(T.pan, R.head.panMin, R.head.panMax), headLim, dt);
    const nTilt = motor(s.tilt, V.tilt, clamp(T.tilt, R.head.tiltMin, R.head.tiltMax), headLim, dt);
    // shaft + head: the arms ride along (hand targets move with the shaft), so check them too
    const shaftFree = this.tryMove((k) => {
      s.shaft = lerp(f0.shaft, nShaft.pos, k);
      s.pan = lerp(f0.pan, nPan.pos, k);
      s.tilt = lerp(f0.tilt, nTilt.pos, k);
    }, BODY, was.body);
    if (shaftFree) {
      V.shaft = nShaft.vel;
      V.pan = nPan.vel;
      V.tilt = nTilt.vel;
    } else {
      V.shaft = V.pan = V.tilt = 0; // motors stall against the obstacle
      T.shaft = s.shaft; // don't wind up the shaft target against an obstacle
    }
    // hip lean: the arms' joints compensate as the torso tips, so each hand stays where it is (the
    // operator's hands didn't move). The lean only stops if the torso, head or an arm would hit
    // something, or a hand can't be held still (out of reach).
    const hold = SIDES.map((side) => {
      const w = this.wristInCarriage(side);
      return { side, pos: w.pos.clone(), quat: w.quat.clone(), a0: { ...s.arm[side] } };
    });
    const leanQInv = new THREE.Quaternion();
    const leanV = new THREE.Vector3();
    const leanQ = new THREE.Quaternion();
    const sol = {} as ArmAngles;
    const leanFree = this.tryMove((k) => {
      s.hip = lerp(f0.hip, nHip.pos, k);
      leanQInv.setFromAxisAngle(X, s.hip);
      for (const h of hold) {
        Object.assign(s.arm[h.side], h.a0);
        if (s.hip === f0.hip) continue;
        leanV.copy(h.pos).sub(this.geo.hipInCarriage).applyQuaternion(leanQInv).sub(this.geo.shoulder[h.side]);
        leanQ.copy(leanQInv).multiply(h.quat);
        const r = solveArm(leanV, leanQ, h.side, sol, this.geo.L1, this.geo.L2, R.arm, h.a0);
        // a small, smooth correction only (never a posture flip mid-lean)
        let jump = 0;
        for (const key of Object.keys(sol) as (keyof ArmAngles)[]) jump = Math.max(jump, Math.abs(sol[key] - h.a0[key]));
        if (r.reached && jump < 0.2) Object.assign(s.arm[h.side], sol);
      }
    }, BODY, this.hits(BODY));
    V.hip = leanFree ? nHip.vel : 0;
    this.blocked.body = !shaftFree || !leanFree;
    this.blocked.lean = !leanFree;

    // --- arms: IK from carriage-frame wrist targets into the leaning torso frame. Motor-profiled.
    const hipQ = _q2.setFromAxisAngle(X, -s.hip);
    const hipQInv = _q3.copy(hipQ).invert();
    const AM = R.arm.motor;
    const LIMS: Record<keyof ArmAngles, MotorLimits> = {
      pitch: AM.shoulder, abd: AM.shoulder, elbow: AM.elbow, roll: AM.wrist, wristPitch: AM.wrist, wristYaw: AM.wrist,
    };
    for (const side of SIDES) {
      const p = T.wristPos[side];
      const q = T.wristQuat[side];
      const a = s.arm[side];
      const va = V.arm[side];
      // "put it back": pause the arm when it's stuck or the operator's hand is too far from it
      if (p && q) {
        const { pos: wp, quat: wq } = this.wristInCarriage(side);
        const err = wp.distanceTo(p);
        const angErr = wq.angleTo(q);
        // "stuck" = can't get any closer to where the operator is reaching *now*: a new reach (hand
        // moved) or getting closer resets the timer
        const lastT = this.lastTarget[side];
        if (lastT.distanceTo(p) > 0.01 || err < this.bestErr[side] - 0.002) {
          this.blockedTime[side] = 0;
          this.bestErr[side] = err;
          lastT.copy(p);
        }
        const stuck = this.blockedTime[side] > CLUTCH.stuckTime && err > CLUTCH.blockedDist;
        if (this.engaged[side] && (stuck || err > CLUTCH.maxDist)) {
          this.engaged[side] = false;
          this.onArmPaused(side, stuck ? 'stuck' : 'too far');
        } else if (!this.engaged[side] && err < CLUTCH.resumeDist && angErr < CLUTCH.resumeAngle) {
          this.engaged[side] = true;
          this.onArmResumed(side);
        }
      }
      const group = side === 'L' ? ARM_L : ARM_R;
      const from = { ...a };
      // joint step toward `goal` with servo limits; all joints synchronised so the hand path stays consistent
      const stepJoints = (goal: ArmAngles, next: ArmAngles, nextV: ArmAngles) => {
        let tMax = 0;
        for (const k of ARM_KEYS) tMax = Math.max(tMax, Math.abs(goal[k] - from[k]) / LIMS[k].vmax);
        for (const k of ARM_KEYS) {
          const share = tMax > 1e-6 ? Math.abs(goal[k] - from[k]) / LIMS[k].vmax / tMax : 1;
          const lim = { vmax: LIMS[k].vmax * Math.max(0.05, share), amax: LIMS[k].amax * Math.max(0.05, share) };
          const r = motor(from[k], va[k], goal[k], lim, dt);
          next[k] = r.pos;
          nextV[k] = r.vel;
        }
      };
      // collision test for a candidate pose (if already touching something: only allow not going deeper)
      // a pose is fine if it doesn't press into anything deeper than a thin contact skin (so the arm
      // can rest on / slide along surfaces), or deeper than it already was
      this.pose();
      const d0 = was[side] ? this.depth(group, true) : 0;
      const poseOk = (cand: ArmAngles, limit = Math.max(d0, CONTACT_SKIN)) => {
        Object.assign(a, cand);
        this.pose();
        return this.depth(group, true) <= limit + 1e-6;
      };
      let free = true;
      let reached = true;
      const next = {} as ArmAngles;
      const nextV = {} as ArmAngles;

      if (p && q && this.engaged[side]) {
        // Cartesian servoing: the robot's hand follows a command point that moves in a straight line
        // toward the operator's hand at a bounded speed (never far ahead of the real hand). Each step
        // the joints are solved for that point. If the step would touch something, the hand slides
        // along it (the blocked direction is dropped) or stops -- it never swings around an obstacle.
        const wNow = this.wristInCarriage(side);
        let cmd = this.cmd[side];
        if (!cmd) cmd = this.cmd[side] = { pos: wNow.pos.clone(), quat: wNow.quat.clone() };
        const maxStep = CART.speed * dt;
        const ang = cmd.quat.angleTo(q);
        const candQuat = _q6.copy(cmd.quat).slerp(q, ang > 1e-6 ? Math.min(1, (CART.turnRate * dt) / ang) : 1);
        // Free: the command advances in a straight line toward the operator's hand. Pressed against
        // something: plan from where the hand really is, trying slide directions a short reach away
        // (toward the operator's hand; eased forward around the body, like reaching out a little to
        // bring your hands together; with one direction dropped; or just turning the wrist in place).
        const base = this.blocked[side] ? wNow.pos : cmd.pos;
        const tries: THREE.Vector3[] = [];
        if (!this.blocked[side]) {
          const step = _v5.copy(p).sub(cmd.pos);
          const len = step.length();
          if (len > maxStep) step.multiplyScalar(maxStep / len);
          tries.push(step.clone());
        }
        const toward = new THREE.Vector3().copy(p).sub(wNow.pos);
        const reach = Math.min(CART.slideLead, toward.length());
        const dir = toward.lengthSq() > 1e-12 ? toward.clone().normalize() : new THREE.Vector3();
        const fwd = new THREE.Vector3(0, 0, -1);
        for (const d of [dir, dir.clone().add(fwd).normalize(), fwd, dir.clone().setX(0), dir.clone().setY(0), dir.clone().setZ(0)]) {
          if (d.lengthSq() > 1e-12) tries.push(d.clone().normalize().multiplyScalar(d === fwd ? CART.slideLead * 0.5 : reach));
        }
        tries.push(new THREE.Vector3());
        // the same moves again but holding the hand's current angle: e.g. lift a claw off a worktop
        // first, and turn it once there's room (turning while touching would dig the jaw tips in)
        const nTurning = tries.length;
        if (this.blocked[side] && ang > 0.35) for (let i = 0; i < nTurning; i++) tries.push(tries[i].clone());
        const curQuat = wNow.quat.clone();
        let accepted = -1;
        for (let i = 0; i < tries.length; i++) {
          const pos = _v6.copy(base).add(tries[i]);
          const tryQuat = i < nTurning ? candQuat : curQuat;
          if (pos.distanceTo(wNow.pos) > CART.maxLead && pos.distanceTo(wNow.pos) > base.distanceTo(wNow.pos)) continue; // don't run ahead of the real hand
          _v.copy(pos).sub(this.geo.hipInCarriage).applyQuaternion(hipQInv).sub(this.geo.shoulder[side]);
          _q4.copy(hipQInv).multiply(tryQuat);
          const r = solveArm(_v, _q4, side, _angles, this.geo.L1, this.geo.L2, R.arm, from);
          // if this step's destination is clear, the motors may brush a hair deeper on the way there
          // (joints don't move in a perfectly straight hand line), capped at a few millimetres
          const goalClear = poseOk(_angles, CONTACT_SKIN);
          stepJoints(_angles, next, nextV);
          if (poseOk(next, goalClear ? Math.max(d0, CONTACT_SKIN) + 0.001 : Math.max(d0, CONTACT_SKIN))) {
            Object.assign(va, nextV);
            cmd.pos.copy(pos);
            cmd.quat.copy(tryQuat);
            reached = r.reached;
            accepted = i;
            break;
          }
        }
        if (accepted < 0) {
          Object.assign(a, from); // stalled against something
          for (const k of ARM_KEYS) va[k] = 0;
          this.pose();
        }
        free = accepted === 0 && !this.blocked[side];
      } else {
        // paused (or no target): brake every joint smoothly to a stop where it is
        this.cmd[side] = null;
        for (const k of ARM_KEYS) _brake[k] = a[k] + (Math.sign(va[k]) * va[k] * va[k]) / (2 * LIMS[k].amax);
        stepJoints(_brake, next, nextV);
        if (poseOk(next)) Object.assign(va, nextV);
        else {
          Object.assign(a, from);
          for (const k of ARM_KEYS) va[k] = 0;
          this.pose();
          free = false;
        }
      }
      this.blocked[side] = !free;
      // "stuck" = touching something AND the hand isn't getting anywhere (sliding along a surface is progress)
      const wAfter = this.wristInCarriage(side);
      const progress = wAfter.pos.distanceTo(this.lastWrist[side]) + 0.1 * wAfter.quat.angleTo(this.lastWristQ[side]);
      this.lastWrist[side].copy(wAfter.pos);
      this.lastWristQ[side].copy(wAfter.quat);
      void progress;
      this.blockedTime[side] = free ? 0 : this.blockedTime[side] + dt;
      this.reached[side] = reached && free;
    }

    // --- base drive (mecanum: forward/strafe/turn), acceleration limited
    const B = R.base;
    const yaw = this.yaw;
    const fwd = _v2.set(-Math.sin(yaw), 0, -Math.cos(yaw));
    const right = _v3.set(Math.cos(yaw), 0, -Math.sin(yaw));
    const desired = _v4.copy(fwd).multiplyScalar(cmd.forward * B.maxSpeed).addScaledVector(right, cmd.strafe * B.maxSpeed);
    const lv = this.base.linvel();
    const dvx = desired.x - lv.x;
    const dvz = desired.z - lv.z;
    const dvm = Math.hypot(dvx, dvz);
    const maxDv = B.maxAccel * dt;
    const k = dvm > maxDv ? maxDv / dvm : 1;
    let vx = lv.x + dvx * k;
    let vz = lv.z + dvz * k;
    let wy = approach(this.base.angvel().y, cmd.turn * B.maxTurnRate, B.maxTurnAccel * dt);
    // the base body itself is stopped by physics; the column, torso, head and arms ride on it,
    // so check them too before letting the base move (slide along the obstacle if possible)
    // Already touching something (an arm resting on a counter)? Then only moves that don't push
    // anything in deeper are allowed: backing off is fine, turning into the counter is not.
    this.blocked.base = false;
    const touchLimit = was.body ? Math.max(this.depth(BODY), CONTACT_SKIN) + 1e-6 : -1;
    if ((Math.abs(vx) + Math.abs(vz) + Math.abs(wy)) > 1e-4 && this.hitsAfterBaseMove(vx, vz, wy, dt, touchLimit)) {
      this.blocked.base = true;
      if (!this.hitsAfterBaseMove(vx, 0, 0, dt, touchLimit)) (vz = 0), (wy = 0);
      else if (!this.hitsAfterBaseMove(0, vz, 0, dt, touchLimit)) (vx = 0), (wy = 0);
      else if (!this.hitsAfterBaseMove(0, 0, wy, dt, touchLimit)) (vx = 0), (vz = 0);
      else vx = vz = wy = 0;
    }
    const m = this.base.mass();
    this.base.applyImpulse({ x: (vx - lv.x) * m, y: 0, z: (vz - lv.z) * m }, true);
    this.base.setAngvel({ x: 0, y: wy, z: 0 }, true);
    this.wheelSpin += (Math.hypot(lv.x, lv.z) * Math.sign(lv.x * fwd.x + lv.z * fwd.z || 1) / 0.045) * dt;

    // --- pose the rig at the current base pose, push kinematic targets
    this.pose();
    for (const l of this.links) {
      l.node.matrixWorld.decompose(_v, _q, _s);
      // q and -q are the same orientation, but the physics engine works out the link's spin from the
      // change since last step: a sign flip would read as a half-turn in 1/120 s and the jaws would
      // fling whatever they hold. Keep every link on the same sign as its previous pose.
      if (_q.dot(l.prevQuat) < 0) _q.set(-_q.x, -_q.y, -_q.z, -_q.w);
      l.prevQuat.copy(_q);
      l.body.setNextKinematicTranslation(_v);
      l.body.setNextKinematicRotation(_q);
    }

    // --- grippers: position-controlled servos. The trigger sets the commanded opening (0 = open,
    // 1 = closed); the command moves at servo speed; meeting an object, the jaws push with a force
    // proportional to how much further they're told to close (capped), like a real servo gripper.
    const G = R.gripper;
    for (const side of SIDES) {
      const want = G.travel + (G.closed - G.travel) * clamp(this.grip[side], 0, 1);
      stepAxis(this.jawCmd[side], want, { vmax: G.speed, amax: G.accel }, dt);
    }
    for (const f of this.fingers) {
      f.joint.setMotorMaxForce(G.maxForce);
      f.joint.configureMotorPosition(this.jawCmd[f.side].pos, G.stiffness, G.damping);
    }
  }

  /** The robot's wrist pose (JNT_WristYaw) in the carriage frame, from the current rig pose. */
  wristInCarriage(side: Side) {
    const inv = _m2.copy(this.j.JNT_Shaft.matrixWorld).invert();
    _m3.multiplyMatrices(inv, this.j[`JNT_WristYaw_${side}`].matrixWorld).decompose(_wp, _wq, _ws);
    return { pos: _wp, quat: _wq };
  }

  /** Update the visual rig (and therefore probe poses) from the base body and joint state. */
  protected pose() {
    this.syncRootToBase(1);
    this.applyPose();
    this.root.updateMatrixWorld(true);
  }

  /** Does any probe in `groups` overlap fixed kitchen geometry at the current rig pose? */
  hits(groups: ReadonlySet<ProbeGroup>, includeSelf = false) {
    if (!this.world) return false;
    let hit = false;
    for (const p of this.probes) {
      if (!groups.has(p.group)) continue;
      _m.compose(p.pos, p.rot, _one).premultiply(p.node.matrixWorld).decompose(_pv, _pq, _ps);
      this.world.intersectionsWithShape(_pv, _pq, p.shape, () => ((hit = true), false), RAPIER.QueryFilterFlags.ONLY_FIXED);
      if (hit) return true;
      if (includeSelf && p.self) {
        for (const o of this.selfObstacles[p.group as Side]) {
          _m.compose(o.pos, o.rot, _one).premultiply(o.node.matrixWorld).decompose(_ov, _oq, _ps);
          if (p.shape.intersectsShape(_pv, _pq, o.shape, _ov, _oq)) return true;
        }
      }
    }
    return false;
  }

  /** Closest distance (m) between the left and right claws' jaws (0 = touching). */
  clawGap() {
    const pose = (p: Probe, v: THREE.Vector3, q: THREE.Quaternion) =>
      _m.compose(p.pos, p.rot, _one).premultiply(p.node.matrixWorld).decompose(v, q, _ps);
    const jaws = (sd: Side) => this.probes.filter((p) => p.group === sd && p.node.name.startsWith('JNT_Finger'));
    let best = Infinity;
    for (const a of jaws('L')) {
      pose(a, _pv, _pq);
      for (const b of jaws('R')) {
        pose(b, _ov, _oq);
        const ct = a.shape.contactShape(_pv, _pq, b.shape, _ov, _oq, 1);
        if (ct) best = Math.min(best, ct.distance);
      }
    }
    this._clawSigned = best;
    return Math.max(0, best);
  }

  /** How far (m) the two claws are pushed into each other (0 = not overlapping). */
  clawOverlap() {
    this.clawGap();
    return Math.max(0, -this._clawSigned);
  }
  private _clawSigned = 0;

  /** Total penetration depth (m) of the probes in `groups` into fixed geometry (and, optionally, the robot itself). */
  depth(groups: ReadonlySet<ProbeGroup>, includeSelf = false) {
    let sum = 0;
    for (const p of this.probes) {
      if (!groups.has(p.group)) continue;
      _m.compose(p.pos, p.rot, _one).premultiply(p.node.matrixWorld).decompose(_pv, _pq, _ps);
      this.world.intersectionsWithShape(_pv, _pq, p.shape, (c) => {
        const ct = p.shape.contactShape(_pv, _pq, c.shape, c.translation(), c.rotation(), 0);
        if (ct && ct.distance < 0) sum -= ct.distance;
        return true;
      }, RAPIER.QueryFilterFlags.ONLY_FIXED);
      if (includeSelf && p.self) {
        for (const o of this.selfObstacles[p.group as Side]) {
          _m.compose(o.pos, o.rot, _one).premultiply(o.node.matrixWorld).decompose(_ov, _oq, _ps);
          const ct = p.shape.contactShape(_pv, _pq, o.shape, _ov, _oq, 0);
          if (ct && ct.distance < 0) sum -= ct.distance;
        }
      }
    }
    return sum;
  }

  /**
   * Apply a motion (apply(1) = full step). If it would push a probe into fixed geometry, find the
   * largest fraction that doesn't (bisection) and stop there. Returns false when blocked.
   * If the robot already overlaps something (e.g. after a reset), motion is allowed so it can escape.
   */
  private tryMove(apply: (k: number) => void, groups: ReadonlySet<ProbeGroup>, alreadyHit: boolean, includeSelf = false) {
    if (alreadyHit) {
      // already overlapping something: only allow moves that don't push in any deeper
      apply(0);
      this.pose();
      const d0 = this.depth(groups, includeSelf);
      apply(1);
      this.pose();
      if (this.depth(groups, includeSelf) <= Math.max(d0, CONTACT_SKIN) + 1e-6) return true;
      apply(0);
      this.pose();
      return false;
    }
    apply(1);
    this.pose();
    if (!this.hits(groups, includeSelf)) return true;
    let lo = 0;
    let hi = 1;
    for (let i = 0; i < 5; i++) {
      const mid = (lo + hi) / 2;
      apply(mid);
      this.pose();
      if (this.hits(groups, includeSelf)) hi = mid;
      else lo = mid;
    }
    apply(lo);
    this.pose();
    return false;
  }

  /** Would the upper body / arms hit fixed geometry if the base moved with this velocity for dt? */
  private hitsAfterBaseMove(vx: number, vz: number, wy: number, dt: number, depthLimit = -1) {
    const t = this.base.translation();
    const r = this.base.rotation();
    this.root.position.set(t.x + vx * dt * 2, 0, t.z + vz * dt * 2); // look one step ahead + margin
    this.root.quaternion.set(r.x, r.y, r.z, r.w).multiply(_q.setFromAxisAngle(Y, wy * dt * 2));
    this.applyPose();
    this.root.updateMatrixWorld(true);
    const hit = depthLimit < 0 ? this.hits(BODY) : this.depth(BODY) > depthLimit;
    this.pose();
    return hit;
  }

  /** After world.step(): read jaw openings back from physics for the visuals. */
  postStep() {
    for (const side of SIDES) {
      let sum = 0;
      let n = 0;
      const palm = this.palms[side].body;
      const pt = palm.translation();
      const pr = palm.rotation();
      _q.set(pr.x, pr.y, pr.z, pr.w).invert();
      for (const f of this.fingers) {
        if (f.side !== side) continue;
        const ft = f.body.translation();
        _v.set(ft.x - pt.x, ft.y - pt.y, ft.z - pt.z).applyQuaternion(_q);
        const open = (_v.z - f.anchorLocal.z) * f.dir;
        this.fingerOpen.set(f.node, clamp(open, -0.012, ROBOT.gripper.travel));
        sum += open;
        n++;
      }
      this.state.jaw[side] = clamp(sum / n, -0.012, ROBOT.gripper.travel);
    }
  }

  /** Carriage frame (rides the shaft, turns with the base) in world space. */
  carriageMatrix(out = new THREE.Matrix4()) {
    this.j.JNT_Shaft.updateWorldMatrix(true, false);
    return out.copy(this.j.JNT_Shaft.matrixWorld);
  }

  colliderHandles() {
    const h = new Set<number>();
    for (let i = 0; i < this.base.numColliders(); i++) h.add(this.base.collider(i).handle);
    return h;
  }
}

/** Parts already touching may slide along a surface within this contact depth (m), never deeper. */
const CONTACT_SKIN = 0.002;
export const ARM_KEYS = ['pitch', 'abd', 'elbow', 'roll', 'wristPitch', 'wristYaw'] as const;
export const zeroArm = (): ArmAngles => ({ pitch: 0, abd: 0, elbow: 0, roll: 0, wristPitch: 0, wristYaw: 0 });
const _brake: ArmAngles = zeroArm();
const _axis: Axis = { pos: 0, vel: 0 };
/** One motor step for a joint (see MotorProfile). */
function motor(pos: number, vel: number, target: number, lim: MotorLimits, dt: number) {
  _axis.pos = pos;
  _axis.vel = vel;
  stepAxis(_axis, target, lim, dt);
  return { pos: _axis.pos, vel: _axis.vel };
}
const _m2 = new THREE.Matrix4();
const _m3 = new THREE.Matrix4();
const _wp = new THREE.Vector3();
const _wq = new THREE.Quaternion();
const _ws = new THREE.Vector3();

export type ProbeGroup = 'column' | 'torso' | 'head' | 'base' | Side;
interface Probe {
  node: THREE.Object3D;
  shape: RAPIER.Shape;
  pos: THREE.Vector3;
  rot: THREE.Quaternion;
  group: ProbeGroup;
  /** Also checked against the robot's own body and the other arm (arm links and claws). */
  self?: boolean;
}
const BODY: ReadonlySet<ProbeGroup> = new Set<ProbeGroup>(['column', 'torso', 'head', 'L', 'R']);
const ARM_L: ReadonlySet<ProbeGroup> = new Set<ProbeGroup>(['L']);
const ARM_R: ReadonlySet<ProbeGroup> = new Set<ProbeGroup>(['R']);
const lerp = (a: number, b: number, k: number) => a + (b - a) * k;
const _m = new THREE.Matrix4();
const _one = new THREE.Vector3(1, 1, 1);
const _pv = new THREE.Vector3();
const _ov = new THREE.Vector3();
const _oq = new THREE.Quaternion();
const _pq = new THREE.Quaternion();
const _ps = new THREE.Vector3();


const _q = new THREE.Quaternion();
const _q6 = new THREE.Quaternion();
const _v5 = new THREE.Vector3();
const _v6 = new THREE.Vector3();
const _qs = new THREE.Quaternion();
const _q2 = new THREE.Quaternion();
const _q3 = new THREE.Quaternion();
const _q4 = new THREE.Quaternion();
const _v = new THREE.Vector3();
const _v2 = new THREE.Vector3();
const _v3 = new THREE.Vector3();
const _v4 = new THREE.Vector3();
const _s = new THREE.Vector3();
const _angles: ArmAngles = { pitch: 0, abd: 0, elbow: 0, roll: 0, wristPitch: 0, wristYaw: 0 };
void PHYSICS;
