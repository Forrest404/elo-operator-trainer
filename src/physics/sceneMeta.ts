import * as THREE from 'three';

/**
 * Engine-neutral reading of the physics metadata authored in Blender (see blender/build_kitchen.py):
 *  - COL_* empties carry a collision shape in their extras (box / cyl / ball) plus friction & restitution,
 *  - objects with extras.body === 'dynamic' are props (mass, label, kind, friction),
 *  - ZONE_* empties are task zones, SPAWN_Robot is the robot's start.
 * Both physics back ends (Rapier, MuJoCo) build their worlds from this.
 */

export type ShapeKind = 'box' | 'cyl' | 'ball';

/** A collision shape in some frame. Box half-extents / cylinder (axis = local Y) / sphere radius. */
export interface ShapeDef {
  kind: ShapeKind;
  hx: number;
  hy: number;
  hz: number;
  r: number;
  hh: number;
  volume: number;
  pos: THREE.Vector3;
  quat: THREE.Quaternion;
  friction: number;
  restitution: number;
  name: string;
}

export interface PropDef {
  name: string;
  label: string;
  kind: 'trash' | 'dish' | 'item' | 'furniture';
  root: THREE.Object3D;
  mass: number;
  friction: number;
  restitution: number;
  /** world pose of the prop root at load */
  pos: THREE.Vector3;
  quat: THREE.Quaternion;
  /** shapes in the prop root's frame */
  shapes: ShapeDef[];
}

export interface Zone {
  name: string;
  center: THREE.Vector3;
  half: THREE.Vector3;
}

export interface SceneMeta {
  /** world-space static shapes */
  statics: ShapeDef[];
  props: PropDef[];
  zones: Zone[];
  spawn: THREE.Vector3;
}

const _m = new THREE.Matrix4();
const _s = new THREE.Vector3();

export function isColliderNode(o: THREE.Object3D) {
  return o.name.startsWith('COL_') && typeof o.userData?.shape === 'string';
}

function shapeFrom(node: THREE.Object3D, frame: THREE.Matrix4 | null, friction: number, restitution: number): ShapeDef | null {
  const ud = node.userData;
  const pos = new THREE.Vector3();
  const quat = new THREE.Quaternion();
  (frame ? _m.multiplyMatrices(frame, node.matrixWorld) : _m.copy(node.matrixWorld)).decompose(pos, quat, _s);
  const base = { pos, quat, friction, restitution, name: node.name.slice(4), hx: 0, hy: 0, hz: 0, r: 0, hh: 0 };
  switch (ud.shape) {
    case 'box':
      return { ...base, kind: 'box', hx: ud.hx, hy: ud.hy, hz: ud.hz, volume: 8 * ud.hx * ud.hy * ud.hz };
    case 'cyl':
      return { ...base, kind: 'cyl', r: ud.r, hh: ud.hh, volume: Math.PI * ud.r * ud.r * 2 * ud.hh };
    case 'ball':
      return { ...base, kind: 'ball', r: ud.r, volume: (4 / 3) * Math.PI * ud.r ** 3 };
  }
  return null;
}

/** Read every physics annotation in the loaded kitchen scene (does not modify the scene). */
export function readSceneMeta(scene: THREE.Object3D): SceneMeta {
  scene.updateMatrixWorld(true);
  const zones: Zone[] = [];
  let spawn = new THREE.Vector3();
  const dynamicRoots: THREE.Object3D[] = [];
  scene.traverse((o) => {
    if (o.userData?.body === 'dynamic') dynamicRoots.push(o);
    else if (o.name.startsWith('ZONE_')) {
      zones.push({ name: o.name.slice(5), center: o.getWorldPosition(new THREE.Vector3()), half: new THREE.Vector3(o.userData.hx, o.userData.hy, o.userData.hz) });
    } else if (o.name === 'SPAWN_Robot') spawn = o.getWorldPosition(new THREE.Vector3());
  });
  const inDynamic = new Set<THREE.Object3D>();
  for (const r of dynamicRoots) r.traverse((c) => inDynamic.add(c));

  const statics: ShapeDef[] = [];
  scene.traverse((o) => {
    if (!isColliderNode(o) || inDynamic.has(o)) return;
    const s = shapeFrom(o, null, o.userData.friction ?? 0.5, o.userData.restitution ?? 0.1);
    if (s) statics.push(s);
  });

  const props: PropDef[] = dynamicRoots.map((root) => {
    const ud = root.userData;
    const pos = new THREE.Vector3();
    const quat = new THREE.Quaternion();
    root.matrixWorld.decompose(pos, quat, _s);
    const inv = new THREE.Matrix4().copy(root.matrixWorld).invert();
    const friction = ud.friction ?? 0.5;
    const restitution = ud.restitution ?? 0.1;
    const shapes: ShapeDef[] = [];
    root.traverse((c) => {
      if (!isColliderNode(c)) return;
      const s = shapeFrom(c, inv, friction, restitution);
      if (s) shapes.push(s);
    });
    return { name: root.name, label: ud.label ?? root.name, kind: ud.kind ?? 'item', root, mass: ud.mass, friction, restitution, pos, quat, shapes };
  });
  return { statics, props, zones, spawn };
}
