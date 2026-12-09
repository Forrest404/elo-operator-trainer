import * as THREE from 'three';
import type { RobotCommand } from '../app/Controls';
import { BODY_REST, type BodyPose } from './elo/body';
import { GRIPPERS } from './elo/gripper';
import { ARMS, type Pose } from './elo/kinematics';
import { ELO, JOINT_INDEX, SIDES, WHEELS, childrenOf, coupled, joint, originOf, type RobotPart, type Side } from './elo/model';
import { LIFT_JOINTS } from './elo/motors';
import { handToControllerFrame } from './HandFrame';

export type { Side };
/** A part of the robot, for "what is touching" questions. */
export type ProbeGroup = RobotPart;

/** What the operator is asking for. The robot goes there as fast as its motors allow. */
export interface RobotTargets {
  /** how far out the lift should stand (m) */
  lift: number;
  /** how far forward the torso should lean (rad) */
  lean: number;
  /** where the head should look: left (rad) and up (rad, from the torso) */
  pan: number;
  tilt: number;
  /** where each wrist should be, in the carriage frame; null = stay where it is */
  wristPos: Record<Side, THREE.Vector3 | null>;
  wristQuat: Record<Side, THREE.Quaternion | null>;
}

type V = { x: number; y: number; z: number };
type Q = { x: number; y: number; z: number; w: number };
/** The base as the rest of the trainer reads it: where it stands and how it is moving. */
export interface RobotBase {
  translation(): V;
  rotation(): Q;
  linvel(): V;
  angvel(): V;
}

/** A base that is wherever it is put (no physics on this device, or none yet). */
export class StandingBase implements RobotBase {
  readonly p = new THREE.Vector3();
  readonly q = new THREE.Quaternion();
  readonly v = new THREE.Vector3();
  readonly w = new THREE.Vector3();
  translation() {
    return this.p;
  }
  rotation() {
    return this.q;
  }
  linvel() {
    return this.v;
  }
  angvel() {
    return this.w;
  }
}

const HIP = JOINT_INDEX.hip;
const PAN = JOINT_INDEX.pan;
const TILT = JOINT_INDEX.tilt;
const LIFT = LIFT_JOINTS.map((n) => JOINT_INDEX[n]);
const ARM_AT: Record<Side, number[]> = { L: ARMS.L.joints.map((n) => JOINT_INDEX[n]), R: ARMS.R.joints.map((n) => JOINT_INDEX[n]) };
const HIP_AXIS = new THREE.Vector3(...joint('hip').axis).normalize();
const HIP_AT = new THREE.Vector3(...joint('hip').pos);
/** the point between the fingertips, from the wrist, in the wrist's own frame */
const TCP_FROM_WRIST: Record<Side, THREE.Vector3> = {
  L: new THREE.Vector3(...ELO.arms.L.tcp).sub(new THREE.Vector3(...originOf(ELO.arms.L.hand))),
  R: new THREE.Vector3(...ELO.arms.R.tcp).sub(new THREE.Vector3(...originOf(ELO.arms.R.hand))),
};
const Y = new THREE.Vector3(0, 1, 0);
const below = (link: string): string[] => childrenOf(link).flatMap((c) => [c, ...below(c)]);
/**
 * Links that cast no shadow: the claws' small moving parts, and the wheels under the base. Every
 * part that casts is drawn a second time for the shadow, and theirs would not be noticed.
 */
const NO_SHADOW = new Set<string>([...WHEELS, ...SIDES.flatMap((s) => below(ELO.arms[s].hand))]);
const ONE = new THREE.Vector3(1, 1, 1);

/** Every joint's value with the robot at rest: lift part way out, upright, hands out in front, claws open. (ELO.joints order.) */
export function restJoints(): number[] {
  const q = ELO.joints.map(() => 0);
  for (const i of LIFT) q[i] = BODY_REST.lift / LIFT.length;
  q[HIP] = 0 - BODY_REST.lean;
  q[PAN] = BODY_REST.pan;
  q[TILT] = BODY_REST.tilt;
  for (const s of SIDES) {
    ARM_AT[s].forEach((at, k) => (q[at] = ARMS[s].rest[k]));
    q[JOINT_INDEX[ELO.arms[s].grip]] = GRIPPERS[s].open;
  }
  return coupled(q);
}

interface Drawn {
  node: THREE.Object3D;
  index: number;
  slide: boolean;
  axis: THREE.Vector3;
  pos: THREE.Vector3;
  quat: THREE.Quaternion;
}

/**
 * The ELO robot as the trainer shows and steers it: the drawn model (robot.glb, one part per link,
 * hung from a node on every joint), the value of every joint, and what the operator is asking for.
 * This class has no physics: MjRobot adds the simulated robot, RemoteRobot one whose physics runs
 * on another computer.
 *
 * Joint values are one list, `q`, in the order of the robot's description (ELO.joints): radians,
 * metres for the two lift stages, and for a wheel how far it has turned about its axle.
 *
 * The "carriage frame" is the base's frame raised by the lift: X right, Y up, forward along -Z,
 * its origin on the floor under the base when the lift is down. It goes up and down with the lift
 * but does not lean with the torso. The operator's hands and head are mapped into this frame.
 */
export class Robot {
  readonly root: THREE.Object3D;
  /** the model's named nodes: JNT_<joint>, VIS_<link>, TCP_L, TCP_R, EYE_Cam */
  readonly j: Record<string, THREE.Object3D> = {};
  readonly q: number[] = restJoints();
  /** where the body is, read from `q` */
  readonly state: Readonly<BodyPose> = bodyOf(this.q);
  readonly targets: RobotTargets = { ...BODY_REST, wristPos: { L: null, R: null }, wristQuat: { L: null, R: null } };
  /** measurements of the rest pose, in the carriage frame */
  readonly geo = {
    /** the camera between the eyes, with the torso upright and the head level */
    eyeRest: new THREE.Vector3(...ELO.eye.pos),
    /** a point on the line the torso leans about */
    hip: HIP_AT.clone(),
    wristRest: {} as Record<Side, THREE.Vector3>,
    wristRestQuat: {} as Record<Side, THREE.Quaternion>,
    /** turns a wrist's own axes into the axes a controller has (see HandFrame.ts) */
    handFrame: {} as Record<Side, THREE.Quaternion>,
    /** the resting hand's X/Y/Z axes, controller style: what the operator lines their controllers up with */
    restHandAxes: {} as Record<Side, THREE.Quaternion>,
  };
  base: RobotBase;
  /** how far each trigger is pressed: 0 = claw open, 1 = shut */
  grip: Record<Side, number> = { L: 0, R: 0 };
  /** false while a hand is not where the operator's is and is not getting there (out of reach, or held back by something) */
  readonly reached: Record<Side, boolean> = { L: true, R: true };
  /** an arm follows the operator's hand only while engaged; a paused arm waits to be picked back up (see CLUTCH) */
  readonly engaged: Record<Side, boolean> = { L: true, R: true };
  /** true while that part of the robot is pressed against something and cannot go where it is asked */
  readonly blocked: Record<'body' | 'lean' | Side | 'base', boolean> = { body: false, lean: false, L: false, R: false, base: false };
  onArmPaused: (side: Side, why: 'stuck' | 'too far') => void = () => {};
  onArmResumed: (side: Side) => void = () => {};
  protected spawn = { pos: new THREE.Vector3(), yaw: 0 };
  protected readonly standing = new StandingBase();
  private readonly drawn: Drawn[] = [];
  private readonly armNow: Record<Side, number[]> = { L: new Array(7).fill(0), R: new Array(7).fill(0) };
  private readonly wrist: Record<Side, Pose> = {
    L: { pos: new THREE.Vector3(), quat: new THREE.Quaternion() },
    R: { pos: new THREE.Vector3(), quat: new THREE.Quaternion() },
  };

  constructor(model: THREE.Object3D) {
    this.root = model.getObjectByName('ROBOT_Root') ?? model;
    this.base = this.standing;
    this.root.traverse((o) => {
      if (o.name) this.j[o.name] = o;
      // one mesh per link already, each with its own colours: nothing to merge
      if ((o as THREE.Mesh).isMesh) {
        o.castShadow = !NO_SHADOW.has(o.name.replace(/^VIS_/, ''));
        o.receiveShadow = true;
      }
    });
    ELO.joints.forEach((d, index) => {
      const node = this.j[`JNT_${d.name}`];
      if (!node) throw new Error(`robot.glb has no node for the joint "${d.name}": it was made for another robot (rebuild it, see blender/build_robot_cad.py)`);
      this.drawn.push({ node, index, slide: d.type === 'slide', axis: new THREE.Vector3(...d.axis).normalize(), pos: node.position.clone(), quat: node.quaternion.clone() });
    });
    for (const s of SIDES) {
      const rest = ARMS[s].fk(ARMS[s].rest);
      this.geo.wristRest[s] = rest.pos.clone();
      this.geo.wristRestQuat[s] = rest.quat.clone();
      this.geo.handFrame[s] = handToControllerFrame(rest.quat);
      this.geo.restHandAxes[s] = rest.quat.clone().multiply(this.geo.handFrame[s]);
    }
    this.applyPose();
  }

  /** Move the drawn parts to the joint values in `q`. */
  applyPose() {
    for (const d of this.drawn) {
      const v = this.q[d.index];
      if (d.slide) d.node.position.copy(d.pos).addScaledVector(d.axis, v);
      else d.node.quaternion.copy(d.quat).multiply(_q.setFromAxisAngle(d.axis, v));
    }
  }

  /** Put the drawn robot where its base is. */
  syncRootToBase(_alpha: number) {
    const p = this.base.translation();
    const r = this.base.rotation();
    this.root.position.set(p.x, p.y, p.z);
    this.root.quaternion.set(r.x, r.y, r.z, r.w);
  }

  /** Stand a robot that has no physics of its own somewhere, facing `yaw` (rad, 0 = along -Z, positive turns left). */
  stand(x: number, z: number, yaw: number) {
    this.standing.p.set(x, 0, z);
    this.standing.q.setFromAxisAngle(Y, yaw);
  }

  /** Which way the robot faces (rad about up; 0 = along -Z, positive turns left). */
  get yaw() {
    const r = this.base.rotation();
    const f = _v.set(0, 0, -1).applyQuaternion(_q.set(r.x, r.y, r.z, r.w));
    return Math.atan2(-f.x, -f.z);
  }

  /** How fast the base is travelling (m/s). */
  get speed() {
    const v = this.base.linvel();
    return Math.hypot(v.x, v.z);
  }

  /** One arm's seven joint angles, shoulder first. */
  arm(side: Side): number[] {
    return ARM_AT[side].map((at) => this.q[at]);
  }

  /** How far apart a claw's two gripping faces are (m). */
  opening(side: Side) {
    return GRIPPERS[side].gapOfFingers(this.q[JOINT_INDEX[`${side}_rod_u`]], this.q[JOINT_INDEX[`${side}_rod_l`]]);
  }

  /** The carriage frame in the room (see the class comment). */
  carriageMatrix(out = new THREE.Matrix4()) {
    const p = this.base.translation();
    const r = this.base.rotation();
    _q.set(r.x, r.y, r.z, r.w);
    _v.set(0, this.state.lift, 0).applyQuaternion(_q);
    return out.compose(_v.set(p.x + _v.x, p.y + _v.y, p.z + _v.z), _q, ONE);
  }

  /** A pose in the torso's frame (what the arm solver works in) as it is in the carriage frame, with the torso leaning as it is now. In place. */
  protected torsoToCarriage(pose: Pose) {
    _q.setFromAxisAngle(HIP_AXIS, this.q[HIP]);
    pose.pos.sub(HIP_AT).applyQuaternion(_q).add(HIP_AT);
    pose.quat.premultiply(_q);
    return pose;
  }

  /** The other way: a pose in the carriage frame as the leaning torso sees it. In place. */
  protected carriageToTorso(pose: Pose) {
    _q.setFromAxisAngle(HIP_AXIS, -this.q[HIP]);
    pose.pos.sub(HIP_AT).applyQuaternion(_q).add(HIP_AT);
    pose.quat.premultiply(_q);
    return pose;
  }

  /** Where a wrist is right now, in the carriage frame. (The same object each call for a side: copy what you keep.) */
  wristInCarriage(side: Side): Pose {
    const a = this.armNow[side];
    ARM_AT[side].forEach((at, k) => (a[k] = this.q[at]));
    return this.torsoToCarriage(ARMS[side].fk(a, this.wrist[side]));
  }

  /** The point between a claw's fingertips, in the room. */
  tcp(side: Side, out = new THREE.Vector3()) {
    const w = this.wristInCarriage(side);
    return out.copy(TCP_FROM_WRIST[side]).applyQuaternion(w.quat).add(w.pos).applyMatrix4(this.carriageMatrix(_m));
  }

  /** Back to the rest pose, asking for nothing. */
  reset() {
    const rest = restJoints();
    for (let i = 0; i < rest.length; i++) this.q[i] = rest[i];
    Object.assign(this.targets, BODY_REST);
    this.targets.wristPos = { L: null, R: null };
    this.targets.wristQuat = { L: null, R: null };
    this.grip = { L: 0, R: 0 };
    Object.assign(this.blocked, { body: false, lean: false, L: false, R: false, base: false });
    this.engaged.L = this.engaged.R = true;
    this.reached.L = this.reached.R = true;
  }

  // What a robot with physics does; this one has none.
  preStep(_cmd: RobotCommand, _dt: number) {}
  postStep() {}
  /** How far (m, added up) these parts are sunk into fixed things. */
  depth(_groups: ReadonlySet<ProbeGroup>, _includeSelf = false) {
    return 0;
  }
  hits(groups: ReadonlySet<ProbeGroup>, includeSelf = false) {
    return this.depth(groups, includeSelf) > 0;
  }
  /** How far into a grip a claw is, 0..1 (see squeezeOf in elo/gripper.ts). */
  squeeze(_side: Side) {
    return 0;
  }
  /** The physics shapes of the base (for telling a bump). */
  colliderHandles(): Set<number> {
    return new Set();
  }
}

function bodyOf(q: number[]): Readonly<BodyPose> {
  return {
    get lift() {
      let sum = 0;
      for (const i of LIFT) sum += q[i];
      return sum;
    },
    get lean() {
      return 0 - q[HIP];
    },
    get pan() {
      return q[PAN];
    },
    get tilt() {
      return q[TILT];
    },
  };
}

const _q = new THREE.Quaternion();
const _v = new THREE.Vector3();
const _m = new THREE.Matrix4();
