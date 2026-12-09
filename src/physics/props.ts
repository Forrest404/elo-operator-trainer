import * as THREE from 'three';

type V3 = { x: number; y: number; z: number };
type Q4 = { x: number; y: number; z: number; w: number };
/** What the app asks of a loose thing's body, wherever its physics runs (here, or on another computer). */
export interface PropBody {
  translation(): V3;
  rotation(): Q4;
  linvel(): V3;
  angvel(): V3;
  mass(): number;
  setTranslation(p: V3, wake: boolean): void;
  setRotation(q: Q4, wake: boolean): void;
  setLinvel(v: V3, wake: boolean): void;
  setAngvel(v: V3, wake: boolean): void;
}

/** A loose thing: its drawn object, its body and what Blender says about it. */
export interface Prop {
  name: string;
  label: string;
  kind: 'trash' | 'dish' | 'item' | 'furniture';
  object: THREE.Object3D;
  body: PropBody;
  /** its shapes in the physics (MuJoCo geom ids); none when the physics runs on another computer */
  geoms?: number[];
  mass: number;
  start: { pos: THREE.Vector3; quat: THREE.Quaternion };
  prev: { pos: THREE.Vector3; quat: THREE.Quaternion };
  prevVel: THREE.Vector3;
  broken: boolean;
}

export interface Zone {
  name: string;
  center: THREE.Vector3;
  half: THREE.Vector3;
}

/** Put a thing back where it started, whole and at rest. */
export function resetProp(p: Prop) {
  p.body.setTranslation(p.start.pos, true);
  p.body.setRotation(p.start.quat, true);
  p.body.setLinvel({ x: 0, y: 0, z: 0 }, true);
  p.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
  p.prev.pos.copy(p.start.pos);
  p.prev.quat.copy(p.start.quat);
  p.prevVel.set(0, 0, 0);
  p.broken = false;
}
