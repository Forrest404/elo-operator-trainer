import { describe, it, expect, beforeAll, afterEach } from 'vitest';
import * as THREE from 'three';
import { loadGlb } from './helpers/assets';
import { readSceneMeta } from '../src/physics/sceneMeta';
import { buildWorldXml } from '../src/physics/mujoco/buildWorldXml';
import { MjWorld } from '../src/physics/mujoco/MjWorld';
import { mjProps } from '../src/physics/mujoco/mjProps';
import { mjParts, type MjPart } from '../src/physics/mujoco/mjParts';

/** Doors and drawers in the real kitchen.glb, simulated in MuJoCo. */
let kitchen: THREE.Group;
beforeAll(async () => {
  kitchen = await loadGlb('kitchen.glb');
});
const worlds: MjWorld[] = [];
afterEach(() => {
  while (worlds.length) worlds.pop()!.dispose();
});

async function setup() {
  const scene = kitchen.clone(true);
  const meta = readSceneMeta(scene);
  const w = await MjWorld.create(buildWorldXml(meta));
  worlds.push(w);
  const props = mjProps(w, meta, scene, new THREE.Group());
  const parts = mjParts(w, meta);
  return { w, meta, props, parts, scene };
}
const run = (w: MjWorld, seconds: number, each?: () => void) => {
  for (let i = 0; i < Math.round(seconds / w.timestep); i++) {
    each?.();
    w.step();
  }
};
const part = (parts: MjPart[], name: string) => {
  const p = parts.find((x) => x.name === `PART_${name}`);
  if (!p) throw new Error(`no part ${name}; have ${parts.map((x) => x.name).join(', ')}`);
  return p;
};
/** Pull on a part's handle bar with a force (N) straight out of the cabinet (along its closed front normal). */
function pullHandle(w: MjWorld, p: MjPart, newtons: number) {
  const b = p.body;
  const handle = p.handleWorld(new THREE.Vector3());
  const out = p.outward(new THREE.Vector3()).multiplyScalar(newtons);
  const com = new THREE.Vector3(w.data.xipos[3 * b], w.data.xipos[3 * b + 1], w.data.xipos[3 * b + 2]);
  const torque = handle.sub(com).cross(out);
  const f = w.xfrc;
  f.set([out.x, out.y, out.z, torque.x, torque.y, torque.z], 6 * b);
}
const release = (w: MjWorld, p: MjPart) => w.xfrc.fill(0, 6 * p.body, 6 * p.body + 6);
const deg = (r: number) => (r * 180) / Math.PI;

describe('Kitchen doors and drawers (MuJoCo)', () => {
  it('reads every moving part from the glb, and its colliders are not also static', async () => {
    const scene = kitchen.clone(true);
    const meta = readSceneMeta(scene);
    let cols = 0;
    scene.traverse((o) => {
      if (o.name.startsWith('COL_')) cols++;
    });
    const partShapes = meta.parts.reduce((a, p) => a + p.shapes.length, 0);
    const propShapes = meta.props.reduce((a, p) => a + p.shapes.length, 0);
    expect(meta.parts.length).toBeGreaterThanOrEqual(25);
    expect(meta.statics.length + propShapes + partShapes).toBe(cols);
    for (const p of meta.parts) {
      expect(p.shapes.length, p.name).toBeGreaterThan(0);
      expect(['hinge', 'slide']).toContain(p.joint);
      expect(p.range[1], p.name).toBeGreaterThan(0);
    }
    expect(meta.parts.map((p) => p.label)).toEqual(expect.arrayContaining(['Cupboard door', 'Drawer', 'Fridge door', 'Freezer drawer', 'Oven door']));
  });

  it('every door and drawer left alone stays shut', async () => {
    const { w, parts } = await setup();
    run(w, 3);
    for (const p of parts) expect(Math.abs(p.q), `${p.name} moved to ${p.q.toFixed(4)}`).toBeLessThan(p.joint === 'hinge' ? 0.01 : 0.002);
  });

  it('a firm pull on a cupboard handle swings the door open past 60 degrees and it stops at its limit', async () => {
    const { w, parts } = await setup();
    const door = part(parts, 'Back1_Door');
    run(w, 0.3, () => pullHandle(w, door, 15));
    release(w, door);
    run(w, 3);
    expect(deg(door.q)).toBeGreaterThan(60);
    expect(door.q).toBeLessThanOrEqual(door.range[1] + 0.02);
    expect(Math.abs(door.qd)).toBeLessThan(0.05); // settled, not bouncing
  });

  it('a gentle nudge does not beat the catch: the door falls back shut', async () => {
    const { w, parts } = await setup();
    const door = part(parts, 'Back1_Door');
    run(w, 0.05, () => pullHandle(w, door, 4));
    release(w, door);
    run(w, 2);
    expect(Math.abs(door.q)).toBeLessThan(0.02);
  });

  it('a drawer pulled out slides to its stop and no further', async () => {
    const { w, parts } = await setup();
    const d = part(parts, 'Back1_Drawer');
    run(w, 1.0, () => pullHandle(w, d, 20));
    release(w, d);
    run(w, 0.5);
    expect(d.q).toBeGreaterThan(d.range[1] - 0.01);
    expect(d.q).toBeLessThanOrEqual(d.range[1] + 0.003);
  });

  it('the fridge door, freezer and oven door open too', async () => {
    const { w, parts } = await setup();
    const fridge = parts.find((p) => p.label === 'Fridge door')!;
    const freezer = parts.find((p) => p.label === 'Freezer drawer')!;
    const oven = parts.find((p) => p.label === 'Oven door')!;
    run(w, 0.5, () => {
      pullHandle(w, fridge, 25);
      pullHandle(w, freezer, 30);
      pullHandle(w, oven, 20);
    });
    for (const p of [fridge, freezer, oven]) release(w, p);
    run(w, 2);
    expect(deg(fridge.q)).toBeGreaterThan(60);
    expect(freezer.q).toBeGreaterThan(0.2);
    expect(deg(oven.q)).toBeGreaterThan(60); // the oven door drops open under its own weight once past the catch
    expect(oven.q).toBeLessThanOrEqual(oven.range[1] + 0.02);
  });

  it('things on the shelves stay put for 5 s, also while their cupboard is opened', async () => {
    const { w, parts, props } = await setup();
    const items = props.filter((p) => p.kind === 'item');
    expect(items.length).toBeGreaterThanOrEqual(35);
    const doors = parts.filter((p) => p.name.startsWith('PART_WallCab'));
    run(w, 0.3, () => doors.forEach((d) => pullHandle(w, d, 12)));
    doors.forEach((d) => release(w, d));
    run(w, 4.7);
    for (const d of doors) expect(deg(d.q), d.name).toBeGreaterThan(45);
    for (const p of items) {
      const t = p.body.translation();
      const drift = new THREE.Vector3(t.x, t.y, t.z).distanceTo(p.start.pos);
      expect(drift, `${p.label} (${p.name}) drifted ${drift.toFixed(3)} m`).toBeLessThan(0.02);
    }
  });

  it('a part reports its pose so the headset can draw it', async () => {
    const { w, parts } = await setup();
    const door = part(parts, 'Back1_Door');
    const before = door.handleWorld(new THREE.Vector3());
    door.set(1.0);
    w.forward();
    const after = door.handleWorld(new THREE.Vector3());
    expect(after.distanceTo(before)).toBeGreaterThan(0.2);
    const pose = door.pose(new THREE.Vector3(), new THREE.Quaternion());
    expect(pose.quat.angleTo(door.closed.quat)).toBeCloseTo(1.0, 3);
  });
});
