import * as THREE from 'three';
import type { PartDef, SceneMeta } from './sceneMeta';

/**
 * Drawing doors and drawers wherever their joint says they are, whichever engine (or the Mac)
 * simulates them. A part's node is moved out of the kitchen tree (so the static kitchen can be
 * merged without it) and posed from its joint value q: closed pose, then turned about / slid
 * along its axis.
 */
export interface ViewPart {
  name: string;
  label: string;
  def: PartDef;
  object: THREE.Object3D;
  q: number;
}

export function viewParts(meta: SceneMeta, root: THREE.Object3D): ViewPart[] {
  return meta.parts.map((def) => {
    def.root.traverse((c) => {
      if (c.name.startsWith('COL_')) c.visible = false;
    });
    root.attach(def.root);
    return { name: def.name, label: def.label, def, object: def.root, q: 0 };
  });
}

/**
 * The doors and drawers as they stand, shut, left in the kitchen: for an engine where they never
 * move (Rapier), so that what is behind them can still be left undrawn.
 */
export function shutParts(meta: SceneMeta): ViewPart[] {
  return meta.parts.map((def) => ({ name: def.name, label: def.label, def, object: def.root, q: 0 }));
}

/** The part's world pose at joint value q. */
export function partPose(def: PartDef, q: number, pos = new THREE.Vector3(), quat = new THREE.Quaternion()) {
  pos.copy(def.pos);
  quat.copy(def.quat);
  if (def.joint === 'hinge') quat.multiply(_r.setFromAxisAngle(def.axis, q));
  else pos.add(_v.copy(def.axis).multiplyScalar(q).applyQuaternion(def.quat));
  return { pos, quat };
}

/** Pose a part's node (its parent must be at the world origin, as viewParts arranges). */
export function showPart(p: ViewPart, q: number) {
  p.q = q;
  partPose(p.def, q, p.object.position, p.object.quaternion);
}

const _r = new THREE.Quaternion();
const _v = new THREE.Vector3();
