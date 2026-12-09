import { describe, it, expect } from 'vitest';
import * as THREE from 'three';
import { shadowProxy } from '../src/render/merge';

/**
 * A loose item drawn with several meshes (a row of wine bottles: 12, one per material) cast its live
 * shadow once per mesh, one draw call each. It casts it once instead, through a single shadow-only
 * copy of its shape that only the shadow camera sees.
 */
const SHADOW_ONLY = 5;
const tris = (m: THREE.Mesh) => (m.geometry.index ? m.geometry.index.count : m.geometry.attributes.position.count) / 3;
const casting = (o: THREE.Object3D) => {
  const out: THREE.Mesh[] = [];
  o.traverse((m) => ((m as THREE.Mesh).isMesh && m.castShadow ? out.push(m as THREE.Mesh) : 0));
  return out;
};

function bottles() {
  const item = new THREE.Group();
  item.position.set(1, 0.9, -2);
  item.rotation.y = 0.7;
  const row = new THREE.Group();
  row.position.set(0.1, 0, 0);
  item.add(row);
  for (let i = 0; i < 3; i++) {
    const m = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.04, 0.3, 12), new THREE.MeshStandardMaterial({ name: `label${i}` }));
    m.position.set(i * 0.1, 0.15, 0);
    m.castShadow = true;
    row.add(m);
  }
  item.updateMatrixWorld(true);
  return item;
}

describe('one live shadow per loose item', () => {
  it('casts through one shadow-only copy of all its meshes, in the same place', () => {
    const item = bottles();
    const meshes = casting(item);
    const want = new THREE.Box3().setFromObject(item);
    const total = meshes.reduce((s, m) => s + tris(m), 0);

    const proxy = shadowProxy(item, SHADOW_ONLY)!;

    expect(casting(item)).toEqual([proxy]);
    expect(proxy.layers.mask).toBe(1 << SHADOW_ONLY);
    expect(tris(proxy)).toBe(total);
    for (const m of meshes) expect(m.userData.shadowFromProxy).toBe(true);
    item.updateMatrixWorld(true);
    const got = new THREE.Box3().setFromObject(proxy);
    expect(got.min.distanceTo(want.min)).toBeLessThan(1e-5);
    expect(got.max.distanceTo(want.max)).toBeLessThan(1e-5);
  });

  it('moves with the item', () => {
    const item = bottles();
    const proxy = shadowProxy(item, SHADOW_ONLY)!;
    item.position.x += 2;
    item.updateMatrixWorld(true);
    expect(new THREE.Box3().setFromObject(proxy).getCenter(new THREE.Vector3()).x).toBeCloseTo(new THREE.Box3().setFromObject(item).getCenter(new THREE.Vector3()).x, 5);
  });

  it('leaves an item of one mesh as it is', () => {
    const item = new THREE.Group();
    const m = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.1, 0.1), new THREE.MeshStandardMaterial());
    m.castShadow = true;
    item.add(m);
    expect(shadowProxy(item, SHADOW_ONLY)).toBeNull();
    expect(casting(item)).toEqual([m]);
  });
});
