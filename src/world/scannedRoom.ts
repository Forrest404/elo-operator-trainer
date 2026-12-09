import * as THREE from 'three';
import { readSceneMeta } from '../physics/sceneMeta';

/**
 * A room scanned with a phone (roomscan/pipeline), built into the same kind of scene the kitchen is:
 * COL_ boxes for the physics, a ground box with its top at y = 0, SPAWN_Robot, the kitchen's bin with
 * its ZONE_Bin, and props copied from the kitchen by label. The scan itself is only drawn (scanMesh);
 * MuJoCo never sees it. Frame: metres, +Y up, the floor at 0, the robot starting facing -Z.
 */

export interface RoomBox {
  name: string;
  centre: [number, number, number];
  half: [number, number, number];
}
export interface RoomProp {
  label: string;
  /** where the prop's bottom rests */
  pos: [number, number, number];
}
export interface RoomLayout {
  version: 1;
  mesh: string;
  photos: number;
  floor: { min: [number, number]; max: [number, number] };
  bounds: { min: [number, number, number]; max: [number, number, number] };
  boxes: RoomBox[];
  spawn: [number, number];
  bin: [number, number];
  props: RoomProp[];
  scale: { factor: number; guessed: boolean; phoneHeight: number };
  notes: string[];
}

const MAX_BOXES = 5000;
const MAX_PROPS = 60;
/** no coordinate in a room is further than this from its origin (m) */
const FAR = 50;

/** Check a layout.json; throws an Error naming the first thing wrong. */
export function parseLayout(raw: unknown): RoomLayout {
  const fail = (what: string): never => {
    throw new Error(`room layout: bad ${what}`);
  };
  const o = raw as Record<string, any>;
  if (!o || typeof o !== 'object') fail('file');
  if (o.version !== 1) fail('version');
  const num = (v: unknown, what: string, lo = -FAR, hi = FAR) => (typeof v === 'number' && Number.isFinite(v) && v >= lo && v <= hi ? v : fail(what));
  const vec = (v: unknown, n: number, what: string, lo = -FAR, hi = FAR) =>
    (Array.isArray(v) && v.length === n ? v.map((x) => num(x, what, lo, hi)) : fail(what)) as any;
  if (!Array.isArray(o.boxes) || o.boxes.length > MAX_BOXES) fail('boxes');
  if (!Array.isArray(o.props) || o.props.length > MAX_PROPS) fail('props');
  const layout: RoomLayout = {
    version: 1,
    mesh: typeof o.mesh === 'string' && /^[\w.-]+\.glb$/.test(o.mesh) ? o.mesh : fail('mesh'),
    photos: num(o.photos, 'photos', 0, 10000),
    floor: { min: vec(o.floor?.min, 2, 'floor'), max: vec(o.floor?.max, 2, 'floor') },
    bounds: { min: vec(o.bounds?.min, 3, 'bounds'), max: vec(o.bounds?.max, 3, 'bounds') },
    boxes: o.boxes.map((b: any, i: number) => ({
      name: typeof b?.name === 'string' && /^\w{1,40}$/.test(b.name) ? b.name : fail(`boxes[${i}] name`),
      centre: vec(b?.centre, 3, `boxes[${i}] centre`),
      half: vec(b?.half, 3, `boxes[${i}] size`, 1e-4, FAR),
    })),
    spawn: vec(o.spawn, 2, 'spawn'),
    bin: vec(o.bin, 2, 'bin'),
    props: o.props.map((p: any, i: number) => ({
      label: typeof p?.label === 'string' && p.label.length <= 60 ? p.label : fail(`props[${i}] label`),
      pos: vec(p?.pos, 3, `props[${i}] position`),
    })),
    scale: {
      factor: num(o.scale?.factor, 'scale', 0.01, 100),
      guessed: !!o.scale?.guessed,
      phoneHeight: num(o.scale?.phoneHeight, 'scale', 0, 10),
    },
    notes: Array.isArray(o.notes) ? o.notes.filter((n: unknown) => typeof n === 'string').map((n: string) => n.slice(0, 300)) : [],
  };
  const [x0, z0] = layout.floor.min;
  const [x1, z1] = layout.floor.max;
  if (!(x1 > x0 && z1 > z0)) fail('floor');
  return layout;
}

export interface ScannedRoom {
  /** the scene the trainer reads, in place of the kitchen */
  root: THREE.Group;
  /** middle of the floor, and its half sizes, for the camera limits and the shadow box */
  centre: THREE.Vector3;
  half: { x: number; z: number };
}

const collider = (name: string, half: [number, number, number], centre: [number, number, number], friction = 0.6, fence = false) => {
  const o = new THREE.Object3D();
  o.name = `COL_${name}`;
  o.position.set(...centre);
  Object.assign(o.userData, { shape: 'box', hx: half[0], hy: half[1], hz: half[2], friction, restitution: 0.1, fence });
  return o;
};

/**
 * The room's scene from its layout. The bin and the props are copied out of the loaded kitchen
 * (which is not changed). A prop whose label the kitchen does not have is left out.
 */
export function buildRoom(layout: RoomLayout, kitchen: THREE.Object3D): ScannedRoom {
  const root = new THREE.Group();
  root.name = 'ScannedRoom';
  const [x0, z0] = layout.floor.min;
  const [x1, z1] = layout.floor.max;
  const centre = new THREE.Vector3((x0 + x1) / 2, 0, (z0 + z1) / 2);
  const half = { x: (x1 - x0) / 2, z: (z1 - z0) / 2 };

  // the ground: one level box with its top at 0 (the robot's wheels only roll on such boxes)
  root.add(collider('Ground', [half.x + 0.5, 0.05, half.z + 0.5], [centre.x, -0.05, centre.z]));
  // Edge boxes keep the robot on floor the scan saw: only its base meets them, so its arms still
  // reach over them (to a desk whose underside was not seen, say)
  for (const b of layout.boxes) root.add(collider(`Scan_${b.name}`, b.half, b.centre, 0.6, b.name.startsWith('Edge')));

  const spawn = new THREE.Object3D();
  spawn.name = 'SPAWN_Robot';
  spawn.position.set(layout.spawn[0], 0, layout.spawn[1]);
  root.add(spawn);

  // the kitchen's bin, moved: its parts, its colliders and its zone are all top-level nodes
  kitchen.updateMatrixWorld(true);
  const zone = kitchen.getObjectByName('ZONE_Bin');
  if (!zone) throw new Error('the kitchen has no bin to copy');
  const binAt = zone.getWorldPosition(new THREE.Vector3());
  const shift = new THREE.Vector3(layout.bin[0] - binAt.x, 0, layout.bin[1] - binAt.z);
  for (const o of kitchen.children) {
    if (!/^(Bin_|COL_Bin_|ZONE_Bin$)/.test(o.name)) continue;
    const c = o.clone(true);
    c.position.add(shift);
    root.add(c);
  }

  // props: a copy of the kitchen's first prop with each label, standing upright on its spot.
  // A dish becomes a plain item: there is no sink to put it in.
  const byLabel = new Map<string, THREE.Object3D>();
  for (const p of readSceneMeta(kitchen).props) if (p.kind !== 'furniture' && !byLabel.has(p.label)) byLabel.set(p.label, p.root);
  const box = new THREE.Box3();
  layout.props.forEach((p, i) => {
    const src = byLabel.get(p.label);
    if (!src) return console.warn(`room: no prop called "${p.label}" in the kitchen`);
    const c = src.clone(true);
    const q = src.getWorldQuaternion(new THREE.Quaternion());
    // upright: keep only the turn about +Y (a plate stacked on its side in a cupboard stands flat)
    const e = new THREE.Euler().setFromQuaternion(q, 'YXZ');
    c.quaternion.setFromEuler(new THREE.Euler(0, e.y, 0, 'YXZ'));
    c.scale.copy(src.getWorldScale(new THREE.Vector3()));
    c.position.set(0, 0, 0);
    c.name = `${src.name}_room${i}`;
    c.userData.kind = c.userData.kind === 'dish' ? 'item' : c.userData.kind;
    c.updateMatrixWorld(true);
    box.setFromObject(c);
    const bottom = Number.isFinite(box.min.y) ? box.min.y : 0;
    // never inside the box under it (MuJoCo would throw it out): on the highest box top within reach below
    const rest = layout.boxes.reduce((y, b) => {
      const top = b.centre[1] + b.half[1];
      const under = Math.abs(p.pos[0] - b.centre[0]) <= b.half[0] && Math.abs(p.pos[2] - b.centre[2]) <= b.half[2];
      return under && top > y && top < p.pos[1] + 0.15 ? top : y;
    }, p.pos[1]);
    c.position.set(p.pos[0], rest - bottom + 0.004, p.pos[2]);
    root.add(c);
  });
  root.updateMatrixWorld(true);
  return { root, centre, half };
}

/** Make the scan's mesh draw like the photos it came from: unlit, its photo textures or vertex colours as they were. */
export function showScan(scan: THREE.Object3D) {
  scan.traverse((o) => {
    const m = o as THREE.Mesh;
    if (!m.isMesh) return;
    const col = m.geometry.getAttribute('color');
    if (col) {
      // the photos' colours are sRGB; glTF vertex colours are read as linear
      const c = new THREE.Color();
      const out = new Float32Array(col.count * 3);
      for (let i = 0; i < col.count; i++) {
        c.setRGB(col.getX(i), col.getY(i), col.getZ(i), THREE.SRGBColorSpace);
        out.set([c.r, c.g, c.b], i * 3);
      }
      m.geometry.setAttribute('color', new THREE.BufferAttribute(out, 3));
    }
    // a part painted from a photo keeps the photo (the GLB marks it sRGB)
    const map = (m.material as THREE.MeshStandardMaterial).map ?? null;
    if (map) map.anisotropy = 8;
    m.material = new THREE.MeshBasicMaterial({ map, vertexColors: !map && !!col, side: THREE.DoubleSide, toneMapped: false });
    m.castShadow = false;
    m.receiveShadow = false;
  });
}
