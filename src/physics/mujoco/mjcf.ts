import * as THREE from 'three';
import type { ShapeDef } from '../sceneMeta';

/** Small helpers for writing MuJoCo's XML model format (MJCF). */

const f = (n: number) => (Math.abs(n) < 1e-12 ? '0' : +n.toPrecision(7) + '');
export const vec = (...a: number[]) => a.map(f).join(' ');
/** MuJoCo quaternions are w x y z. */
export const quat = (q: THREE.Quaternion) => vec(q.w, q.x, q.y, q.z);
export const v3 = (v: THREE.Vector3) => vec(v.x, v.y, v.z);

export function attrs(a: Record<string, string | number | undefined | null>) {
  return Object.entries(a)
    .filter(([, v]) => v !== undefined && v !== null && v !== '')
    .map(([k, v]) => `${k}="${typeof v === 'number' ? f(v) : v}"`)
    .join(' ');
}

/** The kitchen's cylinders (as Blender writes them) run along local Y; MuJoCo's along local Z. */
const Z_TO_Y = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 0, 1), new THREE.Vector3(0, 1, 0));

/** The geometric part of a <geom> (type, size, pos, quat) for one of our shapes. */
export function shapeGeomAttrs(s: ShapeDef) {
  switch (s.kind) {
    case 'box':
      return { type: 'box', size: vec(s.hx, s.hy, s.hz), pos: v3(s.pos), quat: quat(s.quat) };
    case 'cyl':
      return { type: 'cylinder', size: vec(s.r, s.hh), pos: v3(s.pos), quat: quat(s.quat.clone().multiply(Z_TO_Y)) };
    case 'ball':
      return { type: 'sphere', size: vec(s.r), pos: v3(s.pos), quat: quat(s.quat) };
  }
}

export const escapeName = (n: string) => n.replace(/[^A-Za-z0-9_.-]/g, '_');
