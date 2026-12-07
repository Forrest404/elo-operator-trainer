import * as THREE from 'three';
import { Robot, ARM_KEYS, restArm } from '../robot/Robot';
import { ROBOT } from '../config';
import { RemoteBody } from './RemoteProps';
import type { StateMsg } from './protocol';
import type { Side } from '../robot/ArmIK';

const SIDES: Side[] = ['L', 'R'];
const FINGERS = ['JNT_FingerA_L', 'JNT_FingerB_L', 'JNT_FingerA_R', 'JNT_FingerB_R'];
const mix = (a: number, b: number, k: number) => a + (b - a) * k;

/** The base as the app sees it, filled in from the Mac's snapshots. */
class RemoteBase extends RemoteBody {
  readonly w = new THREE.Vector3();
  angvel() {
    return this.w;
  }
}

/**
 * The robot on the headset when the Mac does the physics: the same rig, geometry and `targets`
 * the app already writes, but its joints are wherever the Mac says they are.
 */
export class RemoteRobot extends Robot {
  declare base: any;
  private armTouching = false;
  /** called by reset(), so the Mac resets too */
  onReset: () => void = () => {};

  constructor(model: THREE.Object3D, spawnPos: THREE.Vector3) {
    super(model);
    this.spawn.pos.copy(spawnPos);
    this.base = new RemoteBase(0);
    this.settle();
  }

  private settle() {
    this.base.p.set(this.spawn.pos.x, 0, this.spawn.pos.z);
    this.base.q.setFromAxisAngle(new THREE.Vector3(0, 1, 0), this.spawn.yaw);
    this.base.v.set(0, 0, 0);
    this.base.w.set(0, 0, 0);
    Object.assign(this.state, { shaft: ROBOT.shaft.rest, hip: 0, pan: 0, tilt: 0 });
    this.state.arm.L = restArm('L');
    this.state.arm.R = restArm('R');
    this.state.jaw.L = this.state.jaw.R = ROBOT.gripper.travel;
    this.fingerOpen.clear();
    Object.assign(this.blocked, { body: false, lean: false, L: false, R: false, base: false });
    this.engaged.L = this.engaged.R = true;
    this.reached.L = this.reached.R = true;
    this.armTouching = false;
    this.pose();
  }

  override reset() {
    Object.assign(this.targets, { shaft: ROBOT.shaft.rest, hip: 0, pan: 0, tilt: 0 });
    this.targets.wristPos = { L: null, R: null };
    this.targets.wristQuat = { L: null, R: null };
    this.grip = { L: 0, R: 0 };
    this.settle();
    this.onReset();
  }

  /** Pose the rig a fraction `k` of the way from snapshot `a` to snapshot `b`. */
  show(a: StateMsg, b: StateMsg, k: number) {
    const s = this.state;
    for (const key of ['shaft', 'hip', 'pan', 'tilt'] as const) s[key] = mix(a.joints[key], b.joints[key], k);
    for (const side of SIDES) {
      for (const j of ARM_KEYS) s.arm[side][j] = mix(a.joints.arm[side][j], b.joints.arm[side][j], k);
      s.jaw[side] = mix(a.joints.jaw[side], b.joints.jaw[side], k);
    }
    FINGERS.forEach((n, i) => this.fingerOpen.set(this.j[n], mix(a.fingers[i], b.fingers[i], k)));
    this.wheelSpin = mix(a.wheel, b.wheel, k);
    this.base.p.set(mix(a.base[0], b.base[0], k), mix(a.base[1], b.base[1], k), mix(a.base[2], b.base[2], k));
    _qa.set(a.base[3], a.base[4], a.base[5], a.base[6]);
    _qb.set(b.base[3], b.base[4], b.base[5], b.base[6]);
    this.base.q.slerpQuaternions(_qa, _qb, k);
    this.base.v.set(b.vel[0], b.vel[1], b.vel[2]);
    this.base.w.set(b.vel[3], b.vel[4], b.vel[5]);
    Object.assign(this.blocked, b.blocked);
    Object.assign(this.reached, b.reached);
    this.armTouching = b.armTouching;
    this.pose();
  }

  override syncRootToBase(_alpha: number) {
    this.root.position.copy(this.base.p);
    this.root.quaternion.copy(this.base.q);
  }

  override get yaw() {
    const f = _f.set(0, 0, -1).applyQuaternion(this.base.q);
    return Math.atan2(-f.x, -f.z);
  }

  override depth() {
    return this.armTouching ? 1 : 0;
  }

  // the Mac does these
  override preStep() {}
  override postStep() {}
}

const _qa = new THREE.Quaternion();
const _qb = new THREE.Quaternion();
const _f = new THREE.Vector3();
