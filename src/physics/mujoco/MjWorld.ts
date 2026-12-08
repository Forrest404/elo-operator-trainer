import * as THREE from 'three';
import { loadMujoco, type Mujoco } from './loadMujoco';

type V3 = { x: number; y: number; z: number };
type Q4 = { x: number; y: number; z: number; w: number };

/** mjtObj values we use (stable across MuJoCo versions). */
export const OBJ = { BODY: 1, JOINT: 3, GEOM: 5, ACTUATOR: 19 } as const;

/** One contact this step. `depth` > 0 = overlapping by that much (m). */
export interface MjContactInfo {
  geom1: number;
  geom2: number;
  depth: number;
  pos: THREE.Vector3;
  /** contact normal (from geom1 towards geom2) */
  normal: THREE.Vector3;
}

/**
 * Thin wrapper around a MuJoCo model + simulation state.
 * MuJoCo arrays are live Float64Array views into WebAssembly memory; we re-fetch them on each
 * access (cheap) so a memory reallocation can never leave us holding a stale view.
 */
export class MjWorld {
  private stepCount = 0;
  private hooks: (() => void)[] = [];
  private contactCache: MjContactInfo[] | null = null;
  /** scratch output buffer for MuJoCo functions that write 6 numbers */
  private buf6: any = null;
  private scratch6(): Float64Array {
    this.buf6 ??= new this.mj.DoubleBuffer(6);
    return this.buf6.GetView();
  }

  private constructor(readonly mj: Mujoco & Record<string, any>, readonly model: any, readonly data: any) {}

  static async create(xml: string) {
    const mj = (await loadMujoco()) as any;
    const model = mj.MjModel.from_xml_string(xml);
    const data = new mj.MjData(model);
    mj.mj_forward(model, data);
    return new MjWorld(mj, model, data);
  }

  get timestep(): number {
    return this.model.opt.timestep;
  }

  /** Run fn before every step (e.g. to set forces that depend on the current state). */
  beforeStep(fn: () => void) {
    this.hooks.push(fn);
  }

  step() {
    for (const h of this.hooks) h();
    this.mj.mj_step(this.model, this.data);
    this.stepCount++;
    this.contactCache = null;
  }

  /** Recompute positions etc. after editing qpos directly (no time passes). */
  forward() {
    this.mj.mj_forward(this.model, this.data);
    this.contactCache = null;
  }

  id(type: number, name: string): number {
    const i = this.mj.mj_name2id(this.model, type, name);
    if (i < 0) throw new Error(`MuJoCo: no ${type} named "${name}"`);
    return i;
  }
  bodyId = (name: string) => this.id(OBJ.BODY, name);
  jointId = (name: string) => this.id(OBJ.JOINT, name);
  geomId = (name: string) => this.id(OBJ.GEOM, name);
  actuatorId = (name: string) => this.id(OBJ.ACTUATOR, name);

  jointQposAdr = (j: number): number => this.model.jnt_qposadr[j];
  jointDofAdr = (j: number): number => this.model.jnt_dofadr[j];

  get qpos(): Float64Array {
    return this.data.qpos;
  }
  get qvel(): Float64Array {
    return this.data.qvel;
  }
  get ctrl(): Float64Array {
    return this.data.ctrl;
  }
  /** force each motor is applying right now (N or N m), in motor order */
  get actuatorForce(): Float64Array {
    return this.data.actuator_force;
  }
  get xfrc(): Float64Array {
    return this.data.xfrc_applied;
  }
  /** generalized forces applied to each degree of freedom (persist until changed) */
  get qfrc(): Float64Array {
    return this.data.qfrc_applied;
  }

  bodyPos(b: number, out = new THREE.Vector3()) {
    const x = this.data.xpos;
    return out.set(x[3 * b], x[3 * b + 1], x[3 * b + 2]);
  }
  bodyQuat(b: number, out = new THREE.Quaternion()) {
    const q = this.data.xquat;
    return out.set(q[4 * b + 1], q[4 * b + 2], q[4 * b + 3], q[4 * b]);
  }
  /** Body velocity at its origin, world frame: linear [0..2], angular [3..5]. */
  bodyVel(b: number, lin = new THREE.Vector3(), ang?: THREE.Vector3) {
    this.scratch6();
    this.mj.mj_objectVelocity(this.model, this.data, OBJ.BODY, b, this.buf6, 0);
    const v = this.scratch6();
    ang?.set(v[0], v[1], v[2]);
    return lin.set(v[3], v[4], v[5]);
  }
  geomBody(g: number): number {
    return this.model.geom_bodyid[g];
  }
  /** The root of a body's kinematic tree (free-floating bodies are their own root). */
  rootBody(b: number): number {
    return this.model.body_rootid[b];
  }

  /** All contacts at the current state (cached until the next step). */
  contacts(): MjContactInfo[] {
    if (this.contactCache) return this.contactCache;
    const out: MjContactInfo[] = [];
    const vecs = this.data.contact;
    try {
      const n = vecs.size();
      for (let i = 0; i < n; i++) {
        const c = vecs.get(i);
        try {
          const p = c.pos;
          const fr = c.frame;
          out.push({
            geom1: c.geom1,
            geom2: c.geom2,
            depth: -c.dist,
            pos: new THREE.Vector3(p[0], p[1], p[2]),
            normal: new THREE.Vector3(fr[0], fr[1], fr[2]),
          });
        } finally {
          c.delete?.();
        }
      }
    } finally {
      vecs.delete?.();
    }
    this.contactCache = out;
    return out;
  }

  /** Normal force of contact i (N). */
  contactNormalForce(i: number) {
    this.scratch6();
    this.mj.mj_contactForce(this.model, this.data, i, this.buf6);
    return this.scratch6()[0];
  }

  /** A free-floating body's pose/velocity, with the same method names as a Rapier rigid body. */
  freeBody(bodyName: string): MjBodyHandle {
    const b = this.bodyId(bodyName);
    const j = this.model.body_jntadr[b];
    if (j < 0 || this.model.jnt_type[j] !== 0) throw new Error(`MuJoCo: body "${bodyName}" has no free joint`);
    return new MjBodyHandle(this, b, this.jointQposAdr(j), this.jointDofAdr(j));
  }

  dispose() {
    this.buf6?.delete();
    this.data.delete();
    this.model.delete();
  }

  get steps() {
    return this.stepCount;
  }
}

/**
 * A free body seen through the subset of Rapier's RigidBody API the app uses, so the rest of the
 * code (task, HUD, impacts) doesn't care which engine runs underneath.
 * Free-joint qpos = [x y z, qw qx qy qz]; qvel = [linear (world), angular (body-local)].
 */
export class MjBodyHandle {
  constructor(private w: MjWorld, readonly body: number, private qadr: number, private dadr: number) {}
  translation(): V3 {
    const q = this.w.qpos;
    return { x: q[this.qadr], y: q[this.qadr + 1], z: q[this.qadr + 2] };
  }
  rotation(): Q4 {
    const q = this.w.qpos;
    return { w: q[this.qadr + 3], x: q[this.qadr + 4], y: q[this.qadr + 5], z: q[this.qadr + 6] };
  }
  linvel(): V3 {
    const v = this.w.qvel;
    return { x: v[this.dadr], y: v[this.dadr + 1], z: v[this.dadr + 2] };
  }
  /** angular velocity in world frame */
  angvel(): V3 {
    const v = this.w.qvel;
    const r = this.rotation();
    const a = new THREE.Vector3(v[this.dadr + 3], v[this.dadr + 4], v[this.dadr + 5]).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w));
    return { x: a.x, y: a.y, z: a.z };
  }
  mass(): number {
    return this.w.model.body_subtreemass[this.body];
  }
  setTranslation(p: V3, _wake = true) {
    const q = this.w.qpos;
    q[this.qadr] = p.x;
    q[this.qadr + 1] = p.y;
    q[this.qadr + 2] = p.z;
    this.w.forward();
  }
  setRotation(r: Q4, _wake = true) {
    const q = this.w.qpos;
    q[this.qadr + 3] = r.w;
    q[this.qadr + 4] = r.x;
    q[this.qadr + 5] = r.y;
    q[this.qadr + 6] = r.z;
    this.w.forward();
  }
  setLinvel(v: V3, _wake = true) {
    const d = this.w.qvel;
    d[this.dadr] = v.x;
    d[this.dadr + 1] = v.y;
    d[this.dadr + 2] = v.z;
  }
  /** world-frame angular velocity */
  setAngvel(v: V3, _wake = true) {
    const r = this.rotation();
    const a = new THREE.Vector3(v.x, v.y, v.z).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w).invert());
    const d = this.w.qvel;
    d[this.dadr + 3] = a.x;
    d[this.dadr + 4] = a.y;
    d[this.dadr + 5] = a.z;
  }
}
