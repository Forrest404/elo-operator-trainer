import * as THREE from 'three';

/**
 * Reading of the physics metadata authored in Blender (see blender/build_kitchen.py):
 *  - COL_* empties carry a collision shape in their extras (box / cyl / ball) plus friction & restitution,
 *  - objects with extras.body === 'dynamic' are props (mass, label, kind, friction),
 *  - PART_* empties are moving parts (doors, drawers): extras.joint = 'hinge' | 'slide' with axis, range,
 *    mass, damping, frictionloss and a catch; their COL_* children move with them,
 *  - ZONE_* empties are task zones, SPAWN_Robot is the robot's start.
 * The MuJoCo world, and the headset's picture of it, are built from this.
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
  /** an invisible fence only the robot's base meets (arms and items pass through it) */
  fence?: boolean;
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

/** A door or drawer: one body on one joint, fixed to the kitchen. q = 0 is closed. */
export interface PartDef {
  name: string;
  label: string;
  root: THREE.Object3D;
  joint: 'hinge' | 'slide';
  /** joint axis in the part root's frame (unit); positive q opens */
  axis: THREE.Vector3;
  /** [closed, fully open]: rad for hinges, m for slides */
  range: [number, number];
  mass: number;
  damping: number;
  frictionloss: number;
  /** holding force/torque at closed, fading to 0 at catchRange */
  catch: number;
  catchRange: number;
  /** world pose of the joint (the root) when closed */
  pos: THREE.Vector3;
  quat: THREE.Quaternion;
  /** shapes in the root's frame */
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
  parts: PartDef[];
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
  const base = { pos, quat, friction, restitution, name: node.name.slice(4), hx: 0, hy: 0, hz: 0, r: 0, hh: 0, fence: ud.fence === true || undefined };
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
  const partRoots: THREE.Object3D[] = [];
  scene.traverse((o) => {
    if (o.userData?.body === 'dynamic') dynamicRoots.push(o);
    else if (o.name.startsWith('PART_') && typeof o.userData?.joint === 'string') partRoots.push(o);
    else if (o.name.startsWith('ZONE_')) {
      zones.push({ name: o.name.slice(5), center: o.getWorldPosition(new THREE.Vector3()), half: new THREE.Vector3(o.userData.hx, o.userData.hy, o.userData.hz) });
    } else if (o.name === 'SPAWN_Robot') spawn = o.getWorldPosition(new THREE.Vector3());
  });
  const inDynamic = new Set<THREE.Object3D>();
  for (const r of [...dynamicRoots, ...partRoots]) r.traverse((c) => inDynamic.add(c));

  const statics: ShapeDef[] = [];
  scene.traverse((o) => {
    if (!isColliderNode(o) || inDynamic.has(o)) return;
    const s = shapeFrom(o, null, o.userData.friction ?? 0.5, o.userData.restitution ?? 0.1);
    if (s) statics.push(s);
  });

  const props: PropDef[] = dynamicRoots.map((root) => {
    const ud = root.userData;
    const friction = ud.friction ?? 0.5;
    const restitution = ud.restitution ?? 0.1;
    const { pos, quat, shapes } = bodyShapes(root, () => [friction, restitution]);
    return { name: root.name, label: ud.label ?? root.name, kind: ud.kind ?? 'item', root, mass: ud.mass, friction, restitution, pos, quat, shapes };
  });
  const parts: PartDef[] = partRoots.map((root) => {
    const ud = root.userData;
    const { pos, quat, shapes } = bodyShapes(root, (c) => [c.userData.friction ?? 0.5, c.userData.restitution ?? 0.1]);
    const [ax, ay, az] = ud.axis as number[];
    const [lo, hi] = ud.range as number[];
    return {
      name: root.name, label: ud.label ?? root.name, root, joint: ud.joint, axis: new THREE.Vector3(ax, ay, az).normalize(), range: [lo, hi],
      mass: ud.mass, damping: ud.damping ?? 0, frictionloss: ud.frictionloss ?? 0, catch: ud.catch ?? 0, catchRange: ud.catchRange ?? 0,
      pos, quat, shapes,
    };
  });
  return { statics, props, parts, zones, spawn };
}

/** A body root's world pose and its COL_* shapes in the root's frame. */
function bodyShapes(root: THREE.Object3D, surface: (c: THREE.Object3D) => [number, number]) {
  const pos = new THREE.Vector3();
  const quat = new THREE.Quaternion();
  root.matrixWorld.decompose(pos, quat, _s);
  const inv = new THREE.Matrix4().copy(root.matrixWorld).invert();
  const shapes: ShapeDef[] = [];
  root.traverse((c) => {
    if (!isColliderNode(c)) return;
    const s = shapeFrom(c, inv, ...surface(c));
    if (s) shapes.push(s);
  });
  return { pos, quat, shapes };
}
