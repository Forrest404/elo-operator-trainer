import * as THREE from 'three';
import { RAPIER, PROP_GROUPS, WORLD_GROUPS } from './Physics';

type V3 = { x: number; y: number; z: number };
type Q4 = { x: number; y: number; z: number; w: number };
/** The physics-body methods the app uses (both Rapier and MuJoCo bodies provide them). */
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

/** A dynamic prop: its render object, rigid body and metadata from Blender. */
export interface Prop {
  name: string;
  label: string;
  kind: 'trash' | 'dish' | 'item' | 'furniture';
  object: THREE.Object3D;
  body: PropBody;
  /** Rapier colliders (empty under MuJoCo) */
  colliders: RAPIER.Collider[];
  /** MuJoCo geom ids (empty under Rapier) */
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

interface ShapeInfo {
  desc: RAPIER.ColliderDesc;
  volume: number;
}

/** Build a Rapier collider description from a COL_* node's extras. */
export function shapeFromExtras(ud: Record<string, any>): ShapeInfo | null {
  switch (ud.shape) {
    case 'box':
      return { desc: RAPIER.ColliderDesc.cuboid(ud.hx, ud.hy, ud.hz), volume: 8 * ud.hx * ud.hy * ud.hz };
    case 'cyl':
      return { desc: RAPIER.ColliderDesc.cylinder(ud.hh, ud.r), volume: Math.PI * ud.r * ud.r * 2 * ud.hh };
    case 'ball':
      return { desc: RAPIER.ColliderDesc.ball(ud.r), volume: (4 / 3) * Math.PI * ud.r ** 3 };
  }
  return null;
}

const _m = new THREE.Matrix4();
const _p = new THREE.Vector3();
const _q = new THREE.Quaternion();
const _s = new THREE.Vector3();

function isCollider(o: THREE.Object3D) {
  return o.name.startsWith('COL_') && typeof o.userData?.shape === 'string';
}

/**
 * Walk the loaded kitchen scene and create:
 *  - one fixed body holding every static COL_* collider (world-space),
 *  - one dynamic body per object with userData.body === 'dynamic', with its child COL_* colliders,
 *    mass distributed across colliders by volume (so hollow mugs/bins have realistic inertia),
 *  - task zones from ZONE_* nodes.
 * Dynamic prop objects are re-parented to `propRoot` so physics can drive them directly.
 */
export function loadPhysicsFromScene(world: RAPIER.World, scene: THREE.Object3D, propRoot: THREE.Object3D) {
  scene.updateMatrixWorld(true);
  const fixed = world.createRigidBody(RAPIER.RigidBodyDesc.fixed());
  const props: Prop[] = [];
  const zones: Zone[] = [];
  let spawn = new THREE.Vector3();
  const dynamicRoots: THREE.Object3D[] = [];
  const staticCols: THREE.Object3D[] = [];

  scene.traverse((o) => {
    if (o.userData?.body === 'dynamic') dynamicRoots.push(o);
    else if (o.name.startsWith('ZONE_')) {
      o.getWorldPosition(_p);
      zones.push({ name: o.name.slice(5), center: _p.clone(), half: new THREE.Vector3(o.userData.hx, o.userData.hy, o.userData.hz) });
    } else if (o.name === 'SPAWN_Robot') spawn = o.getWorldPosition(new THREE.Vector3());
  });
  const inDynamic = new Set<THREE.Object3D>();
  for (const r of dynamicRoots) r.traverse((c) => inDynamic.add(c));
  scene.traverse((o) => {
    if (isCollider(o) && !inDynamic.has(o)) staticCols.push(o);
  });

  for (const c of staticCols) {
    const s = shapeFromExtras(c.userData);
    if (!s) continue;
    c.matrixWorld.decompose(_p, _q, _s);
    s.desc
      .setTranslation(_p.x, _p.y, _p.z)
      .setRotation(_q)
      .setFriction(c.userData.friction ?? 0.5)
      .setRestitution(c.userData.restitution ?? 0.1)
      .setCollisionGroups(WORLD_GROUPS);
    world.createCollider(s.desc, fixed);
  }

  for (const root of dynamicRoots) {
    const ud = root.userData;
    root.matrixWorld.decompose(_p, _q, _s);
    const startPos = _p.clone();
    const startQuat = _q.clone();
    const body = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(startPos.x, startPos.y, startPos.z)
        .setRotation(startQuat)
        .setCcdEnabled(true)
        .setLinearDamping(0.05)
        .setAngularDamping(0.15)
        .setCanSleep(true),
    );
    const inv = new THREE.Matrix4().copy(root.matrixWorld).invert();
    const shapes: { info: ShapeInfo; node: THREE.Object3D }[] = [];
    root.traverse((c) => {
      if (!isCollider(c)) return;
      const info = shapeFromExtras(c.userData);
      if (info) shapes.push({ info, node: c });
    });
    const totalVol = shapes.reduce((a, s) => a + s.info.volume, 0) || 1;
    const colliders: RAPIER.Collider[] = [];
    for (const { info, node } of shapes) {
      _m.multiplyMatrices(inv, node.matrixWorld).decompose(_p, _q, _s);
      info.desc
        .setTranslation(_p.x, _p.y, _p.z)
        .setRotation(_q)
        .setMass((ud.mass * info.volume) / totalVol)
        .setFriction(ud.friction ?? 0.5)
        .setRestitution(ud.restitution ?? 0.1)
        .setCollisionGroups(PROP_GROUPS)
        .setActiveEvents(RAPIER.ActiveEvents.COLLISION_EVENTS);
      colliders.push(world.createCollider(info.desc, body));
    }
    // hide collider helpers, move the visual to the prop root (world transform kept)
    root.traverse((c) => {
      if (c.name.startsWith('COL_')) c.visible = false;
    });
    propRoot.attach(root);
    props.push({
      name: root.name,
      label: ud.label ?? root.name,
      kind: ud.kind ?? 'item',
      object: root,
      body,
      colliders,
      mass: ud.mass,
      start: { pos: startPos, quat: startQuat },
      prev: { pos: startPos.clone(), quat: startQuat.clone() },
      prevVel: new THREE.Vector3(),
      broken: false,
    });
  }

  // hide every remaining collider / zone helper node
  scene.traverse((o) => {
    if (o.name.startsWith('COL_') || o.name.startsWith('ZONE_') || o.name.startsWith('SPAWN_')) o.visible = false;
  });
  return { fixed, props, zones, spawn };
}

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
