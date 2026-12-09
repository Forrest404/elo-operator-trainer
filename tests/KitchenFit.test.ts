import { describe, it, expect, beforeAll } from 'vitest';
import * as THREE from 'three';
import objects from '../kitchen/objects.json';
import { loadGlb } from './helpers/assets';
import { readSceneMeta, type SceneMeta, type PropDef, type ShapeDef } from '../src/physics/sceneMeta';
import { reachPastBase } from '../src/robot/elo/reach';
import { GRIPPERS } from '../src/robot/elo/gripper';

/**
 * The kitchen is laid out for this robot (docs/specs/2026-12-09-robot-fit-kitchen-design.md).
 * These read the built kitchen and check the rules it follows, against the robot's own reach and
 * the table of weights, so a change that puts something out of the robot's reach fails here.
 */
type PropRow = { mass: number; friction: number; grip?: string; why: string };
const PROPS = objects.props as Record<string, PropRow>;
const PARTS = objects.parts as Record<string, { mass?: number; density?: number; cutlery?: number; towel?: number }>;

/** how far the base slides under a worktop or the table before its column meets the edge or a handle (m) */
const UNDER = 0.12;
/** kept in hand on every reach (m) */
const SPARE = 0.05;

let meta: SceneMeta;
beforeAll(async () => {
  meta = readSceneMeta(await loadGlb('kitchen.glb'));
});

const up = (s: ShapeDef) => (s.kind === 'box' ? s.hy : s.kind === 'cyl' ? s.hh : s.r);
const across = (s: ShapeDef) => (s.kind === 'box' ? Math.min(s.hx, s.hz) : s.r);
/** a prop's shapes in the room */
function inRoom(p: PropDef) {
  return p.shapes.map((s) => ({ s, pos: s.pos.clone().applyQuaternion(p.quat).add(p.pos) }));
}
const bottomOf = (p: PropDef) => Math.min(...inRoom(p).map(({ s, pos }) => pos.y - up(s)));
const topOf = (p: PropDef) => Math.max(...inRoom(p).map(({ s, pos }) => pos.y + up(s)));
const drill = () => meta.props.filter((p) => p.kind === 'trash' || p.kind === 'dish');
const handleOf = (part: SceneMeta['parts'][number]) => {
  const bar = part.shapes.find((s) => s.name.endsWith('_Bar'))!;
  return bar.pos.clone().applyQuaternion(part.quat).add(part.pos);
};

describe('weights', () => {
  it('every loose object has the weight and friction the table gives it', () => {
    for (const p of meta.props) {
      const row = PROPS[p.label];
      expect(row, `${p.label} is not in kitchen/objects.json`).toBeDefined();
      expect(p.mass, p.label).toBeCloseTo(row.mass, 4);
      expect(p.friction, p.label).toBeCloseTo(row.friction, 4);
    }
  });

  it('every object in the table is in the kitchen', () => {
    const present = new Set(meta.props.map((p) => p.label));
    for (const label of Object.keys(PROPS)) expect(present.has(label), label).toBe(true);
  });

  it('doors and drawers weigh what the table says', () => {
    for (const part of meta.parts) {
      const row = PARTS[part.label];
      expect(row, part.label).toBeDefined();
      if (part.label === 'Drawer') expect([row.mass! + row.cutlery!, row.mass! + row.towel!].some((m) => Math.abs(m - part.mass) < 1e-3), part.name).toBe(true);
      else if (row.mass !== undefined) expect(part.mass, part.name).toBeCloseTo(row.mass, 3);
      else expect(part.mass, part.name).toBeGreaterThan(2);
    }
  });

  it('a chair weighs over a thousand paper balls, and a full jar more than an empty can', () => {
    expect(PROPS.Chair.mass / PROPS['Paper ball'].mass).toBeGreaterThan(1000);
    expect(PROPS['Pasta jar'].mass / PROPS['Soda can'].mass).toBeGreaterThan(50);
  });

  it('what stands on the worktops and the floor can be moved: none of it is fixed in place', () => {
    const fixed = meta.statics.map((s) => s.name);
    for (const word of ['Kettle_Body', 'Toaster', 'Board_Cutting', 'Fruit_Bowl', 'Wine_Bottles', 'Utensil_Jug', 'Cleaner', 'Basket', 'Plant_Counter']) {
      expect(fixed.filter((n) => n.includes(word)), word).toEqual([]);
    }
  });
});

describe('grip', () => {
  /** the width the claw has to open to for this object, gripped the way the table says (m) */
  function gripWidth(p: PropDef) {
    const how = PROPS[p.label].grip;
    const body = p.shapes.filter((s) => !/Handle|Neck/.test(s.name));
    if (how === 'side') return 2 * Math.max(...body.map((s) => Math.hypot(s.pos.x, s.pos.z) + across(s)));
    if (how === 'rim') {
      const wall = body.filter((s) => /_w\d+$/.test(s.name));
      expect(wall.length, `${p.label} has no rim to pinch`).toBeGreaterThan(0);
      const top = Math.max(...wall.map((s) => s.pos.y + up(s)));
      expect(top, `${p.label}: its rim is not the highest part of it`).toBeGreaterThanOrEqual(Math.max(...body.map((s) => s.pos.y + up(s))) - 1e-6);
      expect(Math.min(...wall.map((s) => 2 * up(s))), `${p.label}: too little rim for the pads to hold`).toBeGreaterThanOrEqual(0.02);
      return Math.max(...wall.map((s) => 2 * across(s)));
    }
    const biggest = body.reduce((a, b) => (b.volume > a.volume ? b : a));
    return 2 * across(biggest);
  }

  it('every object in the drill has a way to be gripped, and the claw opens wide enough for it', () => {
    expect(objects.gripLimit).toBeLessThan(GRIPPERS.R.widest - 0.01);
    for (const p of [...drill(), ...meta.props.filter((q) => q.label === 'Apple')]) {
      expect(PROPS[p.label].grip, `${p.label}: the table does not say how it is gripped`).toBeDefined();
      expect(gripWidth(p), p.label).toBeLessThanOrEqual(objects.gripLimit);
    }
  });
});

describe('reach', () => {
  it('every handle is at a height the claw reaches pointing forward, with room to spare', () => {
    for (const part of meta.parts) {
      const h = handleOf(part).y;
      expect(h, `${part.name} handle`).toBeGreaterThanOrEqual(0.55);
      expect(h, `${part.name} handle`).toBeLessThanOrEqual(1.7);
      expect(reachPastBase(h, 'forward'), `${part.name} handle at ${h.toFixed(2)} m`).toBeGreaterThan(0.25);
    }
  });

  it('nothing loose is kept lower or higher than the claw can go', () => {
    for (const p of meta.props) {
      if (p.kind === 'furniture' || p.label === 'Basket') continue; // these stand on the floor
      const z = bottomOf(p);
      expect(z, `${p.name} (${p.label}) rests at ${z.toFixed(2)} m`).toBeGreaterThanOrEqual(0.4);
      expect(z, `${p.name} (${p.label}) rests at ${z.toFixed(2)} m`).toBeLessThanOrEqual(1.65);
    }
  });

  /** the worktops and the table, and which of their edges the robot can stand at: [x0, x1, z0, z1, top, open edges] */
  function surfaces() {
    const out: { x0: number; x1: number; z0: number; z1: number; top: number; open: string[] }[] = [];
    const add = (match: (n: string) => boolean, open: string[]) => {
      for (const s of meta.statics.filter((t) => match(t.name))) {
        // the left run's worktop is the same box turned a quarter turn
        const c = [new THREE.Vector3(s.hx, 0, s.hz), new THREE.Vector3(-s.hx, 0, s.hz)].map((k) => k.applyQuaternion(s.quat));
        const ex = Math.max(Math.abs(c[0].x), Math.abs(c[1].x));
        const ez = Math.max(Math.abs(c[0].z), Math.abs(c[1].z));
        out.push({ x0: s.pos.x - ex, x1: s.pos.x + ex, z0: s.pos.z - ez, z1: s.pos.z + ez, top: s.pos.y + s.hy, open });
      }
    };
    add((n) => n.includes('Island_Top'), ['x0', 'x1', 'z0', 'z1']);
    add((n) => n.includes('Table_Top'), ['z0']); // the side facing the island
    add((n) => n.includes('Back_Top'), ['z1']);
    add((n) => n.includes('Left_Top'), ['x1']);
    return out;
  }

  it('every object in the drill starts where the claw can get to it from the edge of what it stands on', () => {
    const tops = surfaces();
    expect(tops.length).toBeGreaterThan(3);
    for (const p of drill()) {
      const z = bottomOf(p);
      const on = tops.find((t) => Math.abs(t.top - z) < 0.02 && p.pos.x > t.x0 && p.pos.x < t.x1 && p.pos.z > t.z0 && p.pos.z < t.z1);
      expect(on, `${p.label} is not on a worktop or the table`).toBeDefined();
      const d = Math.min(...on!.open.map((e) => (e === 'x0' ? p.pos.x - on!.x0 : e === 'x1' ? on!.x1 - p.pos.x : e === 'z0' ? p.pos.z - on!.z0 : on!.z1 - p.pos.z)));
      const side = PROPS[p.label].grip === 'side';
      const gripAt = side ? (z + topOf(p)) / 2 : topOf(p);
      const reach = reachPastBase(gripAt, side ? 'forward' : 'down') + UNDER - SPARE;
      expect(d, `${p.label} is ${d.toFixed(2)} m in from the edge; the claw reaches ${reach.toFixed(2)} m`).toBeLessThanOrEqual(reach);
    }
  });
});

describe('room to move', () => {
  /**
   * How near a thing the robot must be able to stand to work on it (m, from its centre). The map
   * below keeps 0.4 m clear round the robot, 0.126 m more than its base needs, so this is the same
   * as the base standing against the cupboards with the thing 0.70 m from its centre: the claw's
   * forward reach.
   */
  const NEAR = 0.83;
  const CELL = 0.025;
  const X0 = -3.2;
  const Z0 = -2.7;
  const NX = Math.round(6.4 / CELL);
  const NZ = Math.round(5.4 / CELL);
  /** distance from each floor cell to the nearest thing the robot would bump (m, capped) */
  function clearance() {
    const solid = new Uint8Array(NX * NZ);
    const mark = (s: ShapeDef, pos: THREE.Vector3, quat: THREE.Quaternion) => {
      const v = up(s);
      if (pos.y + v < 0.02 || pos.y - v > 1.4) return; // under the wheels, or over the robot's head at rest
      const hx = s.kind === 'box' ? s.hx : s.r;
      const hz = s.kind === 'box' ? s.hz : s.r;
      // the box's footprint, turned with it
      const c = [new THREE.Vector3(hx, 0, hz), new THREE.Vector3(-hx, 0, hz)].map((k) => k.applyQuaternion(quat));
      const ex = Math.max(Math.abs(c[0].x), Math.abs(c[1].x));
      const ez = Math.max(Math.abs(c[0].z), Math.abs(c[1].z));
      for (let i = Math.max(0, Math.floor((pos.x - ex - X0) / CELL)); i <= Math.min(NX - 1, Math.floor((pos.x + ex - X0) / CELL)); i++) {
        for (let j = Math.max(0, Math.floor((pos.z - ez - Z0) / CELL)); j <= Math.min(NZ - 1, Math.floor((pos.z + ez - Z0) / CELL)); j++) solid[j * NX + i] = 1;
      }
    };
    for (const s of meta.statics) mark(s, s.pos, s.quat);
    for (const part of meta.parts) for (const s of part.shapes) mark(s, s.pos.clone().applyQuaternion(part.quat).add(part.pos), part.quat.clone().multiply(s.quat));
    for (const p of meta.props) {
      if (bottomOf(p) > 0.1) continue; // only what stands on the floor
      for (const s of p.shapes) mark(s, s.pos.clone().applyQuaternion(p.quat).add(p.pos), p.quat.clone().multiply(s.quat));
    }
    const R = Math.ceil(0.7 / CELL);
    const dist = new Float32Array(NX * NZ).fill(0.7);
    for (let j = 0; j < NZ; j++) {
      for (let i = 0; i < NX; i++) {
        if (!solid[j * NX + i]) continue;
        for (let dj = -R; dj <= R; dj++) {
          for (let di = -R; di <= R; di++) {
            const a = i + di;
            const b = j + dj;
            if (a < 0 || b < 0 || a >= NX || b >= NZ) continue;
            const d = Math.hypot(di, dj) * CELL;
            if (d < dist[b * NX + a]) dist[b * NX + a] = d;
          }
        }
      }
    }
    return dist;
  }
  /** the cells the robot can drive to from where it starts, keeping `half` metres clear on every side */
  function drivable(dist: Float32Array, half: number) {
    const seen = new Uint8Array(NX * NZ);
    const at = (x: number, z: number) => Math.round((z - Z0) / CELL) * NX + Math.round((x - X0) / CELL);
    const start = at(meta.spawn.x, meta.spawn.z);
    const stack = [start];
    seen[start] = 1;
    while (stack.length) {
      const k = stack.pop()!;
      for (const n of [k - 1, k + 1, k - NX, k + NX]) {
        if (n < 0 || n >= NX * NZ || seen[n] || dist[n] < half) continue;
        seen[n] = 1;
        stack.push(n);
      }
    }
    return seen;
  }
  /** is there a cell the robot can drive to within `within` metres of this point, with `clear` metres free around it? */
  function standsNear(dist: Float32Array, seen: Uint8Array, p: THREE.Vector3, within: number, clear: number) {
    const n = Math.ceil(within / CELL);
    const ci = Math.round((p.x - X0) / CELL);
    const cj = Math.round((p.z - Z0) / CELL);
    for (let dj = -n; dj <= n; dj++) {
      for (let di = -n; di <= n; di++) {
        const a = ci + di;
        const b = cj + dj;
        if (a < 0 || b < 0 || a >= NX || b >= NZ || Math.hypot(di, dj) * CELL > within) continue;
        if (seen[b * NX + a] && dist[b * NX + a] >= clear) return true;
      }
    }
    return false;
  }

  it('the robot can drive, with 0.8 m of width, to every handle, every drill object, the bin, the sink and the rack', () => {
    const dist = clearance();
    const seen = drivable(dist, 0.4);
    for (const part of meta.parts) expect(standsNear(dist, seen, handleOf(part), NEAR, 0.4), `${part.name} handle`).toBe(true);
    for (const p of drill()) expect(standsNear(dist, seen, p.pos, NEAR, 0.4), p.label).toBe(true);
    for (const z of meta.zones) expect(standsNear(dist, seen, z.center, NEAR, 0.4), z.name).toBe(true);
  });

  it('it has room to turn with its arms out (1.2 m) at the sink, the bin, the fridge, the oven and the table', () => {
    const dist = clearance();
    const seen = drivable(dist, 0.4);
    const table = meta.statics.find((s) => s.name.includes('Table_Top'))!;
    const spots: [string, THREE.Vector3][] = [
      ['sink', meta.zones.find((z) => z.name === 'Sink')!.center],
      ['bin', meta.zones.find((z) => z.name === 'Bin')!.center],
      ['fridge', handleOf(meta.parts.find((p) => p.label === 'Fridge door')!)],
      ['oven', handleOf(meta.parts.find((p) => p.label === 'Oven door')!)],
      ['table', new THREE.Vector3(table.pos.x, 0, table.pos.z - table.hz)],
    ];
    for (const [name, p] of spots) expect(standsNear(dist, seen, p, 1.0, 0.6), name).toBe(true);
  });
});
