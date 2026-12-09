import * as THREE from 'three';
import type { SceneMeta, ShapeDef } from '../../src/physics/sceneMeta';
import type { MjWorld } from '../../src/physics/mujoco/MjWorld';
import type { MjRobot } from '../../src/robot/MjRobot';
import { BASE_RADIUS } from '../../src/robot/elo/reach';

/**
 * The kitchen as the robot meets it when it drives about, for the tests that drive it: how much
 * room there is at each place on the floor, and a way from one place to another.
 *
 * The room is cut into level slices 5 cm thick. In each slice the kitchen is a map of what is
 * solid, and the robot is a disc as wide as its widest part at that height: its base near the
 * floor (which slides under toe kicks), its column, and higher up its elbows, its claws and
 * whatever a claw holds. The robot fits at a place if its disc fits in every slice. A disc is the
 * same whichever way the robot faces, so a way found like this can be driven facing anywhere.
 */
const CELL = 0.025;
const X0 = -3.2;
const Z0 = -2.7;
const NX = 256;
const NZ = 216;
export const SLICE = 0.05;
export const SLICES = 40;
/** the base, wheels and all, with a little to spare (m) */
const BASE_ROOM = BASE_RADIUS + 0.012;

export interface Spot {
  x: number;
  z: number;
}

/** How wide the robot is in each slice: the radius (m) of the disc about its middle, 0 where it has nothing. */
export type Outline = Float32Array;

const up = (s: ShapeDef) => (s.kind === 'box' ? s.hy : s.kind === 'cyl' ? s.hh : s.r);
/** the slices something between these heights is in */
const slicesOf = (y0: number, y1: number) => [Math.max(0, Math.floor((y0 + 0.005) / SLICE)), Math.min(SLICES - 1, Math.floor((y1 - 0.005) / SLICE))];

/** One shape in the physics as a box square to the room: its middle and its half sizes. */
export function boxOf(w: MjWorld, g: number) {
  const m = w.model as unknown as { geom_aabb: Float64Array };
  const d = (w as unknown as { data: { geom_xpos: Float64Array; geom_xmat: Float64Array } }).data;
  const R = d.geom_xmat.subarray(g * 9, g * 9 + 9);
  const c = m.geom_aabb.subarray(g * 6, g * 6 + 3);
  const h = m.geom_aabb.subarray(g * 6 + 3, g * 6 + 6);
  return {
    mid: [0, 1, 2].map((i) => d.geom_xpos[g * 3 + i] + R[i * 3] * c[0] + R[i * 3 + 1] * c[1] + R[i * 3 + 2] * c[2]),
    half: [0, 1, 2].map((i) => Math.abs(R[i * 3]) * h[0] + Math.abs(R[i * 3 + 1]) * h[1] + Math.abs(R[i * 3 + 2]) * h[2]),
  };
}

/**
 * The robot's outline as it stands now, from its shapes in the physics: all of it, or only some of
 * its parts ('base', 'column', 'torso', 'head', 'L', 'R'), with these other shapes (something it holds).
 */
export function outlineOf(w: MjWorld, robot: MjRobot, parts: string[] | null = null, held: number[] = []): Outline {
  const groups = (robot as unknown as { geomGroup: Map<number, string> }).geomGroup;
  const b = robot.base.translation();
  const out = new Float32Array(SLICES);
  const add = (g: number, part: string) => {
    const { mid, half } = boxOf(w, g);
    // the base and its wheels are round; everything else is as wide as the far corner of its box
    const low = part === 'base' && mid[1] + half[1] < 0.2;
    const r = low ? BASE_ROOM : Math.hypot(Math.abs(mid[0] - b.x) + half[0], Math.abs(mid[2] - b.z) + half[2]);
    const [k0, k1] = slicesOf(mid[1] - half[1], mid[1] + half[1]);
    for (let k = k0; k <= k1; k++) out[k] = Math.max(out[k], r);
  };
  for (const [g, part] of groups) if (!parts || parts.includes(part)) add(g, part);
  for (const g of held) add(g, 'held');
  return out;
}

/**
 * One part of the robot as a short upright cylinder: where its middle is from the robot's middle
 * (ahead and to the right, m), how wide, which slices it is in, and whether it rides on the lift.
 */
export interface Blob {
  part: string;
  ahead: number;
  right: number;
  r: number;
  y0: number;
  y1: number;
  rides: boolean;
}

/** The robot's parts as it stands now (and these other shapes, which it holds), each as a blob. */
export function blobsOf(w: MjWorld, robot: MjRobot, held: number[] = []): Blob[] {
  const groups = (robot as unknown as { geomGroup: Map<number, string> }).geomGroup;
  const b = robot.base.translation();
  const yaw = robot.yaw;
  const out: Blob[] = [{ part: 'base', ahead: 0, right: 0, r: BASE_ROOM, y0: 0.02, y1: 0.147, rides: false }];
  const add = (g: number, part: string) => {
    const { mid, half } = boxOf(w, g);
    if (part === 'base' && mid[1] + half[1] < 0.2) return; // the base and its wheels: the one round blob above
    const dx = mid[0] - b.x;
    const dz = mid[2] - b.z;
    out.push({
      part,
      ahead: -Math.sin(yaw) * dx - Math.cos(yaw) * dz,
      right: Math.cos(yaw) * dx - Math.sin(yaw) * dz,
      r: Math.hypot(half[0], half[2]),
      y0: mid[1] - half[1],
      y1: mid[1] + half[1],
      // the foot of the column stays down; the rest goes up and down with the lift
      rides: part !== 'base' && mid[1] - half[1] > 0.3,
    });
  };
  for (const [g, part] of groups) add(g, part);
  for (const g of held) add(g, 'held');
  return out;
}

export class FloorMap {
  private readonly solid: Uint8Array[] = [];
  private readonly dist: (Float32Array | null)[] = new Array(SLICES).fill(null);

  constructor(meta: SceneMeta) {
    for (let k = 0; k < SLICES; k++) this.solid.push(new Uint8Array(NX * NZ));
    const mark = (s: ShapeDef, pos: THREE.Vector3, quat: THREE.Quaternion) => {
      const v = up(s);
      if (pos.y + v < 0.02) return; // the floor itself
      const hx = s.kind === 'box' ? s.hx : s.r;
      const hz = s.kind === 'box' ? s.hz : s.r;
      const c = [new THREE.Vector3(hx, 0, hz), new THREE.Vector3(-hx, 0, hz)].map((k) => k.applyQuaternion(quat));
      const ex = Math.max(Math.abs(c[0].x), Math.abs(c[1].x));
      const ez = Math.max(Math.abs(c[0].z), Math.abs(c[1].z));
      const [k0, k1] = slicesOf(Math.max(0.015, pos.y - v), pos.y + v);
      for (let i = Math.max(0, Math.floor((pos.x - ex - X0) / CELL)); i <= Math.min(NX - 1, Math.floor((pos.x + ex - X0) / CELL)); i++) {
        for (let j = Math.max(0, Math.floor((pos.z - ez - Z0) / CELL)); j <= Math.min(NZ - 1, Math.floor((pos.z + ez - Z0) / CELL)); j++) {
          for (let k = k0; k <= k1; k++) this.solid[k][j * NX + i] = 1;
        }
      }
    };
    for (const s of meta.statics) mark(s, s.pos, s.quat);
    for (const part of meta.parts) for (const s of part.shapes) mark(s, s.pos.clone().applyQuaternion(part.quat).add(part.pos), part.quat.clone().multiply(s.quat));
    for (const p of meta.props) for (const s of p.shapes) mark(s, s.pos.clone().applyQuaternion(p.quat).add(p.pos), p.quat.clone().multiply(s.quat));
  }

  private at(x: number, z: number) {
    const i = Math.round((x - X0) / CELL);
    const j = Math.round((z - Z0) / CELL);
    return i < 0 || j < 0 || i >= NX || j >= NZ ? -1 : j * NX + i;
  }

  private roomAt(k: number, outline: Outline) {
    let room = Infinity;
    for (let s = 0; s < SLICES; s++) {
      if (!outline[s]) continue;
      const d = (this.dist[s] ??= distances(this.solid[s]));
      room = Math.min(room, d[k] - outline[s]);
    }
    return room;
  }

  /** How much room (m) a robot with this outline has to spare standing here. Negative: it does not fit. */
  room(x: number, z: number, outline: Outline) {
    const k = this.at(x, z);
    return k < 0 ? -1 : this.roomAt(k, outline);
  }

  /**
   * How much room (m) these parts of the robot have to spare with the robot standing here and
   * facing this way, the parts on the lift `rise` metres higher than they are now. Negative: something is in the way.
   */
  fits(x: number, z: number, yaw: number, blobs: Blob[], rise = 0) {
    let room = Infinity;
    for (const p of blobs) {
      const k = this.at(x - Math.sin(yaw) * p.ahead + Math.cos(yaw) * p.right, z - Math.cos(yaw) * p.ahead - Math.sin(yaw) * p.right);
      if (k < 0) return -1;
      const up = p.rides ? rise : 0;
      const [k0, k1] = slicesOf(p.y0 + up, p.y1 + up);
      for (let s = k0; s <= k1; s++) room = Math.min(room, (this.dist[s] ??= distances(this.solid[s]))[k] - p.r);
    }
    return room;
  }

  /**
   * A way across the floor from one spot to another for a robot with this outline, keeping `margin`
   * metres to spare. Close to the two ends, where the robot is up against what it works at and
   * faces it, only its `ends` outline has to fit (its base and body, without the arms). The corners
   * of the way, the end included and the start not; null if there is none.
   */
  route(from: Spot, to: Spot, outline: Outline, ends: Outline, margin = 0.05): Spot[] | null {
    const a = this.at(from.x, from.z);
    const b = this.at(to.x, to.z);
    if (a < 0 || b < 0) return null;
    const near = (k: number, end: number) => Math.hypot((k % NX) - (end % NX), Math.floor(k / NX) - Math.floor(end / NX)) * CELL < 0.45;
    const state = new Int8Array(NX * NZ); // 0 not looked at yet, 1 open, -1 shut
    const room = new Float32Array(NX * NZ);
    const open = (k: number) => {
      if (!state[k]) {
        room[k] = this.roomAt(k, outline);
        state[k] = room[k] >= margin || ((near(k, a) || near(k, b)) && this.roomAt(k, ends) >= -0.013) ? 1 : -1;
      }
      return state[k] === 1;
    };
    if (!open(b)) return null;
    const cost = new Float32Array(NX * NZ).fill(Infinity);
    const came = new Int32Array(NX * NZ).fill(-1);
    const done = new Uint8Array(NX * NZ);
    const h = (k: number) => Math.hypot((k % NX) - (b % NX), Math.floor(k / NX) - Math.floor(b / NX));
    const queue: number[] = [a];
    cost[a] = 0;
    while (queue.length) {
      let best = 0;
      for (let i = 1; i < queue.length; i++) if (cost[queue[i]] + h(queue[i]) < cost[queue[best]] + h(queue[best])) best = i;
      const k = queue.splice(best, 1)[0];
      if (k === b) break;
      if (done[k]) continue;
      done[k] = 1;
      const i = k % NX;
      const j = Math.floor(k / NX);
      for (let dj = -1; dj <= 1; dj++) {
        for (let di = -1; di <= 1; di++) {
          if (!di && !dj) continue;
          const ni = i + di;
          const nj = j + dj;
          if (ni < 0 || nj < 0 || ni >= NX || nj >= NZ) continue;
          const n = nj * NX + ni;
          if (done[n] || !open(n)) continue;
          // a little dearer close to things, so the way keeps to the middle of an aisle
          const c = cost[k] + Math.hypot(di, dj) * (1 + Math.max(0, 0.2 - room[n]) * 4);
          if (c < cost[n]) {
            cost[n] = c;
            came[n] = k;
            queue.push(n);
          }
        }
      }
    }
    if (came[b] < 0 && a !== b) return null;
    const cells: number[] = [];
    for (let k = b; k !== -1; k = came[k]) cells.push(k);
    cells.reverse();
    const spot = (k: number): Spot => ({ x: X0 + (k % NX) * CELL, z: Z0 + Math.floor(k / NX) * CELL });
    const clear = (p: Spot, q: Spot) => {
      const n = Math.ceil(Math.hypot(q.x - p.x, q.z - p.z) / (CELL / 2));
      for (let s = 1; s < n; s++) {
        const k = this.at(p.x + ((q.x - p.x) * s) / n, p.z + ((q.z - p.z) * s) / n);
        if (k < 0 || !open(k)) return false;
      }
      return true;
    };
    // straighten: from each corner, go straight to the furthest later one that can be seen
    const pts = cells.map(spot);
    pts[0] = from;
    pts[pts.length - 1] = to;
    const way: Spot[] = [];
    let at = 0;
    while (at < pts.length - 1) {
      let next = pts.length - 1;
      while (next > at + 1 && !clear(pts[at], pts[next])) next--;
      way.push(pts[next]);
      at = next;
    }
    return way.length ? way : [to];
  }
}

/** From which cells are solid, the distance (m) from every cell to the nearest solid one. */
function distances(solid: Uint8Array) {
  const FAR = 1e12;
  const n = Math.max(NX, NZ);
  const f = new Float64Array(n);
  const d = new Float64Array(n);
  const v = new Int32Array(n);
  const z = new Float64Array(n + 1);
  // squared distance along one line, given the squared distance so far (lower envelope of parabolas)
  const line = (len: number) => {
    let k = 0;
    v[0] = 0;
    z[0] = -Infinity;
    z[1] = Infinity;
    for (let q = 1; q < len; q++) {
      let s = 0;
      for (;;) {
        const p = v[k];
        s = (f[q] + q * q - (f[p] + p * p)) / (2 * q - 2 * p);
        if (s > z[k]) break;
        k--;
      }
      k++;
      v[k] = q;
      z[k] = s;
      z[k + 1] = Infinity;
    }
    k = 0;
    for (let q = 0; q < len; q++) {
      while (z[k + 1] < q) k++;
      const p = v[k];
      d[q] = (q - p) * (q - p) + f[p];
    }
  };
  const sq = new Float64Array(NX * NZ);
  for (let i = 0; i < NX; i++) {
    for (let j = 0; j < NZ; j++) f[j] = solid[j * NX + i] ? 0 : FAR;
    line(NZ);
    for (let j = 0; j < NZ; j++) sq[j * NX + i] = d[j];
  }
  const out = new Float32Array(NX * NZ);
  for (let j = 0; j < NZ; j++) {
    for (let i = 0; i < NX; i++) f[i] = sq[j * NX + i];
    line(NX);
    for (let i = 0; i < NX; i++) out[j * NX + i] = Math.sqrt(d[i]) * CELL;
  }
  return out;
}
