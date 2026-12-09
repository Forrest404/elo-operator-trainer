import * as THREE from 'three';
import { Robot } from '../robot/Robot';
import type { StateMsg } from './protocol';

const mix = (a: number, b: number, k: number) => a + (b - a) * k;

/**
 * The robot on the headset when the Mac does the physics: the same rig, geometry and `targets`
 * the app already writes, but its joints and its base are wherever the Mac says they are.
 */
export class RemoteRobot extends Robot {
  private armTouching = false;
  /** called by reset(), so the Mac resets too */
  onReset: () => void = () => {};

  constructor(model: THREE.Object3D, spawnPos: THREE.Vector3) {
    super(model);
    this.spawn.pos.copy(spawnPos);
    this.settle();
  }

  /** At the start, at rest, asking for nothing. */
  private settle() {
    super.reset();
    this.stand(this.spawn.pos.x, this.spawn.pos.z, this.spawn.yaw);
    this.standing.v.set(0, 0, 0);
    this.standing.w.set(0, 0, 0);
    this.armTouching = false;
    this.applyPose();
  }

  override reset() {
    this.settle();
    this.onReset();
  }

  /** Pose the rig a fraction `k` of the way from snapshot `a` to snapshot `b`. */
  show(a: StateMsg, b: StateMsg, k: number) {
    for (let i = 0; i < this.q.length; i++) this.q[i] = mix(a.q[i], b.q[i], k);
    const base = this.standing;
    base.p.set(mix(a.base[0], b.base[0], k), mix(a.base[1], b.base[1], k), mix(a.base[2], b.base[2], k));
    _qa.set(a.base[3], a.base[4], a.base[5], a.base[6]);
    _qb.set(b.base[3], b.base[4], b.base[5], b.base[6]);
    base.q.slerpQuaternions(_qa, _qb, k);
    base.v.set(b.vel[0], b.vel[1], b.vel[2]);
    base.w.set(b.vel[3], b.vel[4], b.vel[5]);
    Object.assign(this.blocked, b.blocked);
    Object.assign(this.reached, b.reached);
    this.armTouching = b.armTouching;
    this.applyPose();
  }

  /** Whether an arm is against something is all the headset is told. */
  override depth() {
    return this.armTouching ? 1 : 0;
  }
}

const _qa = new THREE.Quaternion();
const _qb = new THREE.Quaternion();
