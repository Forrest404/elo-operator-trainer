import * as THREE from 'three';
import type { PartDef } from '../sceneMeta';
import type { SceneMeta } from '../sceneMeta';
import { partBodyName, partJointName } from './buildWorldXml';
import type { MjWorld } from './MjWorld';

const OUT = new THREE.Vector3(0, 0, 1); // a part's front faces its local +Z (Blender -Y)
const _p = new THREE.Vector3();
const _q = new THREE.Quaternion();

/**
 * A door or drawer simulated in MuJoCo. q = 0 is closed, range[1] fully open (rad or m).
 * A soft magnetic catch holds it shut: a pull of `catch` (N·m or N) at closed, fading to nothing
 * at `catchRange`, like the magnets in real cupboard doors.
 */
export class MjPart {
  readonly closed: { pos: THREE.Vector3; quat: THREE.Quaternion };
  readonly body: number;
  private qadr: number;
  private dadr: number;
  private handle: THREE.Vector3;

  constructor(private w: MjWorld, readonly def: PartDef, i: number) {
    this.body = w.bodyId(partBodyName(i));
    const j = w.jointId(partJointName(i));
    this.qadr = w.jointQposAdr(j);
    this.dadr = w.jointDofAdr(j);
    this.closed = { pos: def.pos.clone(), quat: def.quat.clone() };
    const bar = def.shapes.find((s) => s.name.endsWith('_Bar')) ?? def.shapes[0];
    this.handle = bar.pos.clone();
  }

  get name() {
    return this.def.name;
  }
  get label() {
    return this.def.label;
  }
  get joint() {
    return this.def.joint;
  }
  get range() {
    return this.def.range;
  }
  /** the visual node this part drives */
  get object() {
    return this.def.root;
  }
  get q(): number {
    return this.w.qpos[this.qadr];
  }
  get qd(): number {
    return this.w.qvel[this.dadr];
  }
  /** Put the part at q (stopped). Call w.forward() afterwards to update poses. */
  set(q: number) {
    this.w.qpos[this.qadr] = q;
    this.w.qvel[this.dadr] = 0;
  }

  /** the catch force for the current opening */
  applyCatch() {
    const { catch: c, catchRange: r } = this.def;
    const q = this.q;
    this.w.qfrc[this.dadr] = c > 0 && r > 0 && q < r ? -c * Math.min(1, 1 - q / r) : 0;
  }

  pose(pos = new THREE.Vector3(), quat = new THREE.Quaternion()) {
    this.w.bodyPos(this.body, pos);
    this.w.bodyQuat(this.body, quat);
    return { pos, quat };
  }
  /** where the handle is now (world) */
  handleWorld(out = new THREE.Vector3()) {
    this.pose(_p, _q);
    return out.copy(this.handle).applyQuaternion(_q).add(_p);
  }
  /** the direction straight out of the cabinet when closed (world) */
  outward(out = new THREE.Vector3()) {
    return out.copy(OUT).applyQuaternion(this.closed.quat);
  }
}

/** Shut every door and drawer (stopped). Call w.forward() afterwards. */
export function closeParts(parts: MjPart[]) {
  for (const p of parts) p.set(0);
}

/** Every door and drawer in the model, with their catches installed. */
export function mjParts(w: MjWorld, meta: SceneMeta): MjPart[] {
  const parts = meta.parts.map((d, i) => new MjPart(w, d, i));
  w.beforeStep(() => {
    for (const p of parts) p.applyCatch();
  });
  return parts;
}
