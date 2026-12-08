import { describe, it, expect } from 'vitest';
import * as THREE from 'three';
import { plainGlass } from '../src/render/glass';

const mesh = (mat: THREE.Material) => new THREE.Mesh(new THREE.BoxGeometry(), mat);

describe('glass on the Quest', () => {
  it('turns refractive glass into plain see-through glass (refraction draws the whole scene twice)', () => {
    const glass = new THREE.MeshPhysicalMaterial({ transmission: 1 });
    const root = new THREE.Group().add(mesh(glass));
    plainGlass(root);
    expect(glass.transmission).toBe(0);
    expect(glass.transparent).toBe(true);
    expect(glass.opacity).toBeGreaterThan(0.2);
    expect(glass.opacity).toBeLessThan(0.6);
    expect(glass.depthWrite).toBe(false);
  });

  it('draws that glass a hair further back, so a label printed right on it never shimmers through it', () => {
    const glass = new THREE.MeshPhysicalMaterial({ transmission: 1 });
    const label = new THREE.MeshStandardMaterial({ alphaTest: 0.5 });
    plainGlass(new THREE.Group().add(mesh(glass), mesh(label)));
    expect(glass.polygonOffset).toBe(true);
    expect(glass.polygonOffsetFactor).toBeGreaterThan(0);
    expect(label.polygonOffset).toBe(false);
    expect(label.depthWrite).toBe(true);
  });

  it('leaves solid things alone', () => {
    const wood = new THREE.MeshStandardMaterial();
    plainGlass(new THREE.Group().add(mesh(wood)));
    expect(wood.transparent).toBe(false);
    expect(wood.depthWrite).toBe(true);
  });
});
