import { describe, it, expect, beforeAll } from 'vitest';
import * as THREE from 'three';
import { existsSync, statSync } from 'node:fs';
import { resolve } from 'node:path';
import { loadGlb } from './helpers/assets';
import { readPng } from './helpers/png';
import { fixedCastNoShadows } from '../src/render/shadows';

/** The baked lighting written by blender/bake_kitchen.py, and the Quest budget for the kitchen and the robot in it. */
const ASSETS = resolve(__dirname, '../public/assets');
let kitchen: THREE.Group;
let robot: THREE.Group;
beforeAll(async () => {
  kitchen = await loadGlb('kitchen.glb');
  robot = await loadGlb('robot.glb');
});
const inProp = (o: THREE.Object3D | null): boolean => !!o && (o.userData?.body === 'dynamic' || inProp(o.parent));
const atlasOf = (o: THREE.Object3D | null): number | undefined => {
  for (; o; o = o.parent) if (typeof o.userData?.lightmap === 'number') return o.userData.lightmap;
  return undefined;
};

describe('baked kitchen lighting', () => {
  it('lists its lightmaps, and they and the environment image are there', () => {
    const atlases = JSON.parse(kitchen.userData.lightmaps) as { file: string; scale: number }[];
    expect(atlases.length).toBeGreaterThanOrEqual(3);
    for (const a of atlases) {
      expect(existsSync(resolve(ASSETS, 'lightmaps', a.file)), a.file).toBe(true);
      expect(a.scale).toBeGreaterThan(0);
    }
    expect(existsSync(resolve(ASSETS, 'lightmaps', 'env.hdr'))).toBe(true);
  });

  it('every lightmap has light in it (a bake that fails on the GPU leaves an atlas black)', () => {
    const atlases = JSON.parse(kitchen.userData.lightmaps) as { file: string }[];
    const dark = atlases.map((a) => {
      const { data, channels } = readPng(resolve(ASSETS, 'lightmaps', a.file));
      let black = 0;
      for (let i = 0; i < data.length; i += channels) if (data[i] < 8 && data[i + 1] < 8 && data[i + 2] < 8) black++;
      return `${a.file} ${Math.round((100 * black * channels) / data.length)}% black`;
    });
    expect(dark.filter((d) => parseInt(d.split(' ')[1]) > 95)).toEqual([]);
  });

  it('every fixed surface has a lightmap and its second UV set; loose items have none', () => {
    const atlases = JSON.parse(kitchen.userData.lightmaps) as unknown[];
    let baked = 0;
    const missing: string[] = [];
    kitchen.traverse((o) => {
      const m = o as THREE.Mesh;
      if (!m.isMesh) return;
      const i = atlasOf(m);
      if (inProp(m)) {
        expect(i, `${m.name} is a loose item`).toBeUndefined();
        return;
      }
      if (i === undefined) {
        const mat = m.material as THREE.MeshStandardMaterial;
        // glass and lamps are not baked
        if (!(mat.transparent || mat.emissiveIntensity > 1 || /Glass|Light|Window|PET/.test(mat.name))) missing.push(m.name);
        return;
      }
      expect(i).toBeLessThan(atlases.length);
      expect(m.geometry.attributes.uv1, `${m.name} has no lightmap UVs`).toBeDefined();
      baked++;
    });
    expect(missing).toEqual([]);
    expect(baked).toBeGreaterThan(300);
  });

  it('nothing fixed casts a live shadow (its shadows are baked): not even unbaked glass, such as the fridge shelves', () => {
    const scene = kitchen.clone(true);
    scene.traverse((o) => ((o as THREE.Mesh).isMesh ? (o.castShadow = true) : 0)); // as the app loads it
    fixedCastNoShadows(scene);
    const fixedCasters: string[] = [];
    let glassShelves = 0;
    let loose = 0;
    scene.traverse((o) => {
      const m = o as THREE.Mesh;
      if (!m.isMesh) return;
      if (inProp(m)) {
        if (m.castShadow) loose++;
        return;
      }
      if ((m.material as THREE.Material).name === 'Shelf_Glass') glassShelves++;
      if (m.castShadow) fixedCasters.push(m.name);
    });
    expect(glassShelves).toBeGreaterThan(0);
    expect(fixedCasters).toEqual([]);
    expect(loose).toBeGreaterThan(50); // loose things still cast
  });

  it('fits the Quest budget, the robot included: under 500k triangles and under 40 MB to download', () => {
    let tris = 0;
    for (const model of [kitchen, robot]) {
      model.traverse((o) => {
        const g = (o as THREE.Mesh).geometry;
        if ((o as THREE.Mesh).isMesh) tris += (g.index ? g.index.count : g.attributes.position.count) / 3;
      });
    }
    expect(tris).toBeLessThan(500_000);
    const mb = (file: string) => statSync(resolve(ASSETS, file)).size / 1e6;
    expect(mb('kitchen.glb') + mb('robot.glb')).toBeLessThan(40);
  });
});
