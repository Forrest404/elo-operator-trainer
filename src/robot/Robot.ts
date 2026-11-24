import * as THREE from 'three';
import { RAPIER, ROBOT_GROUPS } from '../physics/Physics';
import { ROBOT, PHYSICS } from '../config';
import { solveArm, type ArmAngles, type Side } from './ArmIK';
import type { RobotCommand } from '../app/Controls';
import { mergeRigid } from '../render/merge';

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

const restArm = (): ArmAngles => ({ ...ROBOT.restArm });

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
  private rest = new Map<THREE.Object3D, { pos: THREE.Vector3; quat: THREE.Quaternion }>();
  readonly state: JointState = {
    shaft: ROBOT.shaft.rest,
    hip: 0,
    pan: 0,
    tilt: 0,
    arm: { L: restArm(), R: restArm() },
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
  };

  base!: RAPIER.RigidBody;
  private links: KinLink[] = [];
  private fingers: Finger[] = [];
  private palms: Record<Side, KinLink> = {} as any;
  private yawRate = 0;
  private wheelSpin = 0;
  grip: Record<Side, number> = { L: 0, R: 0 };
  readonly reached: Record<Side, boolean> = { L: true, R: true };
  private spawn = { pos: new THREE.Vector3(), yaw: 0 };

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
    this.state.arm.R = { ...ROBOT.restArm };
    this.state.arm.L = { ...ROBOT.restArm, abd: -ROBOT.restArm.abd };
    this.applyPose();
    r.updateMatrixWorld(true);
    const shaftInv = new THREE.Quaternion();
    this.j.JNT_Shaft.getWorldQuaternion(shaftInv).invert();
    for (const s of SIDES) {
      this.geo.wristRest[s] = toLocal(`JNT_WristYaw_${s}`, this.j.JNT_Shaft);
      this.geo.wristRestQuat[s] = shaftInv.clone().multiply(this.j[`JNT_WristYaw_${s}`].getWorldQuaternion(new THREE.Quaternion()));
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
      this.setRot(`JNT_ShoulderPitch_${side}`, X, a.pitch);
      this.setRot(`JNT_ShoulderAbd_${side}`, Z, a.abd);
      this.setRot(`JNT_Elbow_${side}`, X, a.elbow);
      this.setRot(`JNT_WristRoll_${side}`, Y, a.roll);
      this.setRot(`JNT_WristPitch_${side}`, X, a.wristPitch);
      this.setRot(`JNT_WristYaw_${side}`, Z, a.wristYaw);
      for (const [f, dir] of [['A', -1], ['B', 1]] as const) {
        const n = this.j[`JNT_Finger${f}_${side}`];
        n.position.copy(this.rest.get(n)!.pos).addScaledVector(Z, dir * s.jaw[side]);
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

    const kin = (node: string, shapes: RAPIER.ColliderDesc[]) => {
      const n = this.j[node];
      const p = n.getWorldPosition(new THREE.Vector3());
      const r = n.getWorldQuaternion(new THREE.Quaternion());
      const body = world.createRigidBody(RAPIER.RigidBodyDesc.kinematicPositionBased().setTranslation(p.x, p.y, p.z).setRotation(r));
      for (const s of shapes) world.createCollider(s.setCollisionGroups(ROBOT_GROUPS).setFriction(0.6), body);
      const link = { node: n, body, prevPos: p.clone(), prevQuat: r.clone() };
      this.links.push(link);
      return link;
    };
    const C = RAPIER.ColliderDesc;
    kin('JNT_Shaft', [C.cuboid(0.028, 0.265, 0.028).setTranslation(0, -0.115, 0)]);
    kin('JNT_Hip', [C.ball(0.104), C.cuboid(0.16, 0.1225, 0.105).setTranslation(0, 0.205, 0)]);
    kin('JNT_HeadTilt', [C.cylinder(0.088, 0.095).setRotation(_q.setFromAxisAngle(Z, Math.PI / 2))]);
    for (const s of SIDES) {
      kin(`JNT_ShoulderPitch_${s}`, [C.cylinder(0.039, 0.098).setRotation(_q.setFromAxisAngle(Z, Math.PI / 2))]);
      kin(`JNT_ShoulderAbd_${s}`, [C.capsule(0.1, 0.05).setTranslation(0, -0.13, 0)]);
      kin(`JNT_Elbow_${s}`, [C.capsule(0.08, 0.045).setTranslation(0, -0.115, 0)]);
      this.palms[s] = kin(`JNT_WristYaw_${s}`, [
        C.cuboid(0.029, 0.032, 0.028).setTranslation(0, -0.06, 0),
        C.cuboid(0.024, 0.028, 0.02).setTranslation(0, -0.055, -0.062),
      ]);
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
        const joint = world.createImpulseJoint(params, palm.body, body, true) as RAPIER.PrismaticImpulseJoint;
        joint.configureMotorModel(RAPIER.MotorModel.ForceBased);
        this.fingers.push({ side: s, node, restLocal: this.rest.get(node)!.pos.clone(), dir, body, joint, anchorLocal });
      }
    }
  }

  /** Put the robot back at its spawn point in its rest pose. */
  reset() {
    const q = new THREE.Quaternion().setFromAxisAngle(Y, this.spawn.yaw);
    this.base.setTranslation({ x: this.spawn.pos.x, y: 0, z: this.spawn.pos.z }, true);
    this.base.setRotation(q, true);
    this.base.setLinvel({ x: 0, y: 0, z: 0 }, true);
    this.base.setAngvel({ x: 0, y: 0, z: 0 }, true);
    Object.assign(this.state, { shaft: ROBOT.shaft.rest, hip: 0, pan: 0, tilt: 0 });
    this.state.arm.R = { ...ROBOT.restArm };
    this.state.arm.L = { ...ROBOT.restArm, abd: -ROBOT.restArm.abd };
    Object.assign(this.targets, { shaft: ROBOT.shaft.rest, hip: 0, pan: 0, tilt: 0 });
    this.targets.wristPos = { L: null, R: null };
    this.targets.wristQuat = { L: null, R: null };
    this.grip = { L: 0, R: 0 };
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

  private _basePos = new THREE.Vector3();
  private _baseQuat = new THREE.Quaternion();
  private _prevBasePos = new THREE.Vector3();
  private _prevBaseQuat = new THREE.Quaternion();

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

    // --- shaft, hip, head
    T.shaft = clamp(T.shaft + cmd.shaft * R.shaft.speed * dt, R.shaft.min, R.shaft.max);
    s.shaft = approach(s.shaft, T.shaft, R.shaft.speed * dt);
    s.hip = approach(s.hip, clamp(T.hip, R.hip.min, R.hip.max), R.hip.speed * dt);
    s.pan = approach(s.pan, clamp(T.pan, R.head.panMin, R.head.panMax), R.head.speed * dt);
    s.tilt = approach(s.tilt, clamp(T.tilt, R.head.tiltMin, R.head.tiltMax), R.head.speed * dt);

    // --- arms: IK from carriage-frame wrist targets into the leaning torso frame
    const hipQ = _q2.setFromAxisAngle(X, -s.hip);
    const hipQInv = _q3.copy(hipQ).invert();
    for (const side of SIDES) {
      const p = T.wristPos[side];
      const q = T.wristQuat[side];
      if (!p || !q) continue;
      // carriage -> torso (hip) frame -> shoulder frame
      _v.copy(p).sub(this.geo.hipInCarriage).applyQuaternion(hipQInv).sub(this.geo.shoulder[side]);
      _q4.copy(hipQInv).multiply(q);
      const r = solveArm(_v, _q4, side, _angles, this.geo.L1, this.geo.L2);
      this.reached[side] = r.reached;
      const a = s.arm[side];
      const step = R.arm.speed * dt;
      a.pitch = approach(a.pitch, _angles.pitch, step);
      a.abd = approach(a.abd, _angles.abd, step);
      a.elbow = approach(a.elbow, _angles.elbow, step);
      a.roll = approachAngle(a.roll, _angles.roll, step * 1.5);
      a.wristPitch = approach(a.wristPitch, _angles.wristPitch, step * 1.5);
      a.wristYaw = approach(a.wristYaw, _angles.wristYaw, step * 1.5);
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
    const m = this.base.mass();
    this.base.applyImpulse({ x: dvx * k * m, y: 0, z: dvz * k * m }, true);
    this.yawRate = approach(this.base.angvel().y, cmd.turn * B.maxTurnRate, B.maxTurnAccel * dt);
    this.base.setAngvel({ x: 0, y: this.yawRate, z: 0 }, true);
    this.wheelSpin += (Math.hypot(lv.x, lv.z) * Math.sign(lv.x * fwd.x + lv.z * fwd.z || 1) / 0.045) * dt;

    // --- pose the rig at the current base pose, push kinematic targets
    this.syncRootToBase(1);
    this.applyPose();
    this.root.updateMatrixWorld(true);
    for (const l of this.links) {
      l.node.matrixWorld.decompose(_v, _q, _s);
      l.body.setNextKinematicTranslation(_v);
      l.body.setNextKinematicRotation(_q);
    }

    // --- grippers: trigger sets squeeze force; released = open with a light spring
    const G = R.gripper;
    for (const f of this.fingers) {
      const g = this.grip[f.side];
      if (g > 0.05) {
        f.joint.setMotorMaxForce(g * G.maxForce);
        f.joint.configureMotorPosition(-0.04, 4000, 60);
      } else {
        f.joint.setMotorMaxForce(G.openForce);
        f.joint.configureMotorPosition(G.travel, 4000, 60);
      }
    }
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
        sum += (_v.z - f.anchorLocal.z) * f.dir;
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

function approachAngle(cur: number, target: number, maxStep: number) {
  let d = target - cur;
  d = Math.atan2(Math.sin(d), Math.cos(d));
  return cur + clamp(d, -maxStep, maxStep);
}

const _q = new THREE.Quaternion();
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
