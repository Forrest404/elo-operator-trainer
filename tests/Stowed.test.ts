import { describe, it, expect, beforeAll, afterEach } from 'vitest';
import * as THREE from 'three';
import { loadGlb } from './helpers/assets';
import { readSceneMeta } from '../src/physics/sceneMeta';
import { buildWorldXml } from '../src/physics/mujoco/buildWorldXml';
import { MjWorld } from '../src/physics/mujoco/MjWorld';
import { mjProps } from '../src/physics/mujoco/mjProps';
import { showPart, shutParts, viewParts } from '../src/physics/parts';
import { initRapier, createWorld } from '../src/physics/Physics';
import { loadPhysicsFromScene } from '../src/physics/ColliderLoader';
import { stowedItems } from '../src/render/stowed';

/** Things shut away in cupboards are not drawn: nobody can see them, and the Quest has a draw-call budget. */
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
  const root = new THREE.Group();
  const props = mjProps(w, meta, scene, root);
  const views = viewParts(meta, root);
  const stowed = stowedItems(views, props);
  return { props, views, stowed };
}

describe('stowed items', () => {
  it('hides what is behind shut doors, and nothing on the counters', async () => {
    const { props, stowed } = await setup();
    stowed.update();
    const hidden = props.filter((p) => !p.object.visible);
    expect(hidden.length).toBeGreaterThan(30);
    expect(hidden.every((p) => p.kind === 'item')).toBe(true); // the drill's trash and dishes are always out
    for (const label of ['Dinner plate', 'Coffee mug', 'Cooking pot', 'Milk']) {
      expect(hidden.some((p) => p.label === label), label).toBe(true);
    }
    expect(props.find((p) => p.label === 'Apple')!.object.visible).toBe(true); // on the counter
  });

  it('hides them for good where the doors never open (the standalone engine)', async () => {
    await initRapier();
    const scene = kitchen.clone(true);
    const shut = shutParts(readSceneMeta(scene));
    const { props } = loadPhysicsFromScene(createWorld(), scene, new THREE.Group());
    const stowed = stowedItems(shut, props);
    stowed.update();
    const hidden = props.filter((p) => !p.object.visible);
    expect(hidden.length).toBeGreaterThan(30);
    expect(hidden.every((p) => p.kind === 'item')).toBe(true);
    expect(props.find((p) => p.label === 'Apple')!.object.visible).toBe(true);
    expect(shut.every((v) => v.object.parent !== null && v.object.visible)).toBe(true); // the doors stay in the kitchen, drawn
  });

  it('shows a cupboard\'s contents when its door opens', async () => {
    const { props, views, stowed } = await setup();
    stowed.update();
    const plate = props.find((p) => p.label === 'Dinner plate')!;
    expect(plate.object.visible).toBe(false);
    for (const v of views) showPart(v, v.def.range[1]); // everything open
    stowed.update();
    expect(plate.object.visible).toBe(true);
    for (const v of views) showPart(v, 0);
    stowed.update();
    expect(plate.object.visible).toBe(false);
  });

  it('casts no live shadow inside a cupboard (the shelves only take baked light), and does once taken out', async () => {
    const { props, views, stowed } = await setup();
    const mug = props.find((p) => p.label === 'Coffee mug')!;
    for (const p of props) p.object.traverse((m) => ((m as THREE.Mesh).isMesh ? (m.castShadow = true) : 0)); // as the app sets up props
    for (const v of views) showPart(v, v.def.range[1]);
    stowed.update();
    const casts = (o: THREE.Object3D) => {
      let c = false;
      o.traverse((m) => ((m as THREE.Mesh).isMesh && m.castShadow ? (c = true) : 0));
      return c;
    };
    expect(mug.object.visible).toBe(true);
    expect(casts(mug.object)).toBe(false);
    mug.object.position.add(new THREE.Vector3(0, 0, 1));
    stowed.update();
    expect(casts(mug.object)).toBe(true);
  });

  it('shows an item taken out of its cupboard', async () => {
    const { props, stowed } = await setup();
    stowed.update();
    const mug = props.find((p) => p.label === 'Coffee mug' && !p.object.visible)!;
    mug.object.position.add(new THREE.Vector3(0, 0, 1)); // a metre out into the room
    stowed.update();
    expect(mug.object.visible).toBe(true);
  });
});
