/**
 * Test photos for the room scan pipeline: renders the trainer's own kitchen, lit as in the trainer,
 * from a phone-like camera walked round the free floor at chest height. The kitchen's true sizes
 * are known, so the pipeline's floor, worktop heights and scale can be checked against them.
 *
 * Driven by tools/roomscan/render_walk.mjs through headless Chrome: window.walk.plan() gives the
 * camera poses, window.walk.shot(i) renders one as a JPEG (base64).
 */
import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { applyBakedLighting } from '../../src/render/baked';
import { plainGlass } from '../../src/render/glass';
import { readSceneMeta } from '../../src/physics/sceneMeta';

const W = 1280;
const H = 720;
/** vertical field of view of a phone's main camera held sideways (about 69 degrees across); ?fov=75
 * gives an ultra-wide lens (about 108 degrees across) */
const FOV_Y = Number(new URLSearchParams(location.search).get('fov')) || 42;

const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
renderer.setPixelRatio(1);
renderer.setSize(W, H);
renderer.toneMapping = THREE.ACESFilmicToneMapping;
document.body.appendChild(renderer.domElement);
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(FOV_Y, W / H, 0.03, 40);

const gltf = await new GLTFLoader().loadAsync('/assets/kitchen.glb');
const kitchen = gltf.scene;
plainGlass(kitchen);
scene.add(kitchen);
const baked = await applyBakedLighting(kitchen, renderer, '/assets/lightmaps');
if (baked) {
  scene.environment = baked.env;
  scene.background = baked.env;
} else scene.add(new THREE.HemisphereLight('#fffaf0', '#8a7560', 2));
for (const n of ['COL_', 'ZONE_', 'SPAWN_']) kitchen.traverse((o) => o.name.startsWith(n) && (o.visible = false));

const meta = readSceneMeta(kitchen);
/** free floor: no static box reaching between 5 cm and 1.8 m within `clear` metres */
const blocked = (x: number, z: number, clear: number) =>
  meta.statics.some((s) => {
    if (s.kind !== 'box' || s.pos.y + s.hy < 0.05 || s.pos.y - s.hy > 1.8) return false;
    const local = new THREE.Vector3(x, s.pos.y, z).sub(s.pos).applyQuaternion(s.quat.clone().invert());
    return Math.abs(local.x) < s.hx + clear && Math.abs(local.z) < s.hz + clear;
  }) || meta.props.some((p) => p.kind === 'furniture' && Math.hypot(p.pos.x - x, p.pos.z - z) < 0.3 + clear);

interface Pose { pos: [number, number, number]; yaw: number; pitch: number; roll: number }

function plan(seed = 1): Pose[] {
  let s = seed;
  const rand = () => ((s = (s * 16807) % 2147483647) / 2147483647);
  const box = new THREE.Box3();
  for (const st of meta.statics) if (st.kind === 'box' && st.pos.y + st.hy < 0.02 && st.hx * st.hz > 2) box.expandByPoint(new THREE.Vector3(st.pos.x - st.hx, 0, st.pos.z - st.hz)).expandByPoint(new THREE.Vector3(st.pos.x + st.hx, 0, st.pos.z + st.hz));
  const spots: [number, number][] = [];
  for (let x = box.min.x + 0.3; x < box.max.x - 0.3; x += 0.6)
    for (let z = box.min.z + 0.3; z < box.max.z - 0.3; z += 0.6) if (!blocked(x, z, 0.25)) spots.push([x, z]);
  // walk from spot to nearest spot like a person filming: at each, turn a full circle slowly
  const order: [number, number][] = [];
  const left = [...spots];
  let cur = left.splice(0, 1)[0];
  while (cur) {
    order.push(cur);
    let j = -1;
    let best = Infinity;
    left.forEach((q, n) => { const d = Math.hypot(q[0] - cur[0], q[1] - cur[1]); if (d < best) (best = d), (j = n); });
    cur = j >= 0 ? left.splice(j, 1)[0] : (undefined as unknown as [number, number]);
  }
  // like a person filming: walk the path at about 0.12 m a photo, twice: first pointing the phone at
  // the middle of the room, then at the walls and worktops round it
  const mid = box.getCenter(new THREE.Vector3());
  const path: [number, number][] = [];
  for (let n = 0; n + 1 < order.length; n++) {
    const [ax, az] = order[n];
    const [bx, bz] = order[n + 1];
    const steps = Math.max(1, Math.round(Math.hypot(bx - ax, bz - az) / 0.12));
    for (let k = 0; k < steps; k++) path.push([ax + ((bx - ax) * k) / steps, az + ((bz - az) * k) / steps]);
  }
  if (order.length) path.push(order[order.length - 1]);
  const poses: Pose[] = [];
  for (const out of [false, true]) {
    path.forEach(([x, z], n) => {
      const toMid = Math.atan2(-(mid.x - x), -(mid.z - z)); // three.js yaw: 0 looks along -z
      const yaw = toMid + (out ? Math.PI : 0) + 0.6 * Math.sin(n / 5);
      const h = 1.3 + 0.05 * Math.sin(n / 7) + (rand() - 0.5) * 0.03;
      poses.push({ pos: [x, h, z], yaw, pitch: (out ? -0.45 : -0.3) + 0.12 * Math.sin(n / 3), roll: (rand() - 0.5) * 0.04 });
    });
  }
  return poses;
}

let poses: Pose[] = [];
function shot(i: number): string {
  const p = poses[i];
  camera.position.set(...p.pos);
  camera.rotation.set(p.pitch, p.yaw, p.roll, 'YXZ');
  camera.updateMatrixWorld();
  renderer.render(scene, camera);
  return renderer.domElement.toDataURL('image/jpeg', 0.88).split(',')[1];
}

(window as unknown as { walk: object }).walk = {
  plan: (seed?: number) => ((poses = plan(seed)), poses.map((p) => ({ ...p, camToWorld: (camera.position.set(...p.pos), camera.rotation.set(p.pitch, p.yaw, p.roll, 'YXZ'), camera.updateMatrixWorld(), camera.matrixWorld.toArray()) }))),
  shot,
  intrinsics: () => { const fy = H / 2 / Math.tan(THREE.MathUtils.degToRad(FOV_Y / 2)); return { w: W, h: H, fx: fy, fy, cx: W / 2, cy: H / 2 }; },
  worktops: () => meta.statics.filter((s) => s.kind === 'box' && s.hy > 0.2 && Math.abs(s.pos.y + s.hy - 0.9) < 0.06).length,
  ready: true,
};
