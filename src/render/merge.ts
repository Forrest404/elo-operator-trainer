import * as THREE from 'three';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';

/**
 * Draw-call reduction for Quest. Meshes that never move relative to each other are baked into
 * one geometry per material (+shadow flags). Only position/normal/uv/uv1 (baked lightmap) are kept.
 */
function normalized(g: THREE.BufferGeometry, m: THREE.Matrix4, withUv1: boolean) {
  const out = new THREE.BufferGeometry();
  const src = g.index ? g : g.clone().setIndex([...Array(g.attributes.position.count).keys()]);
  out.setAttribute('position', src.attributes.position.clone());
  if (src.attributes.normal) out.setAttribute('normal', src.attributes.normal.clone());
  else out.computeVertexNormals();
  const n = src.attributes.position.count;
  out.setAttribute('uv', src.attributes.uv ? src.attributes.uv.clone() : new THREE.BufferAttribute(new Float32Array(n * 2), 2));
  if (withUv1) out.setAttribute('uv1', src.attributes.uv1 ? src.attributes.uv1.clone() : new THREE.BufferAttribute(new Float32Array(n * 2), 2));
  out.setIndex(src.index!.clone());
  out.applyMatrix4(m);
  return out;
}

function mergeInto(target: THREE.Object3D, meshes: THREE.Mesh[], toLocal: THREE.Matrix4) {
  const groups = new Map<string, { mat: THREE.Material; cast: boolean; recv: boolean; meshes: THREE.Mesh[]; geos: THREE.BufferGeometry[]; names: string[] }>();
  for (const m of meshes) {
    if (Array.isArray(m.material)) continue;
    const key = `${m.material.uuid}|${m.castShadow}|${m.receiveShadow}`;
    let g = groups.get(key);
    if (!g) groups.set(key, (g = { mat: m.material, cast: m.castShadow, recv: m.receiveShadow, meshes: [], geos: [], names: [] }));
    g.meshes.push(m);
    g.names.push(m.name);
  }
  for (const g of groups.values()) {
    const uv1 = g.meshes.some((m) => m.geometry.attributes.uv1);
    g.geos = g.meshes.map((m) => normalized(m.geometry, new THREE.Matrix4().multiplyMatrices(toLocal, m.matrixWorld), uv1));
  }
  let made = 0;
  for (const g of groups.values()) {
    const merged = g.geos.length === 1 ? g.geos[0] : mergeGeometries(g.geos, false);
    if (!merged) continue;
    const mesh = new THREE.Mesh(merged, g.mat);
    mesh.name = `MERGED_${g.mat.name || 'mat'}_${made}`;
    if ((g.mat as THREE.ShadowMaterial).isShadowMaterial) mesh.renderOrder = 1; // shadow overlays (baked lighting) after the surface under them
    mesh.castShadow = g.cast;
    mesh.receiveShadow = g.recv;
    mesh.userData.mergedFrom = g.names;
    target.add(mesh);
    made++;
  }
  return made;
}

/** Bake every visible static mesh under `root` (in world space) into `target`. */
export function mergeStatic(root: THREE.Object3D, target: THREE.Object3D) {
  root.updateMatrixWorld(true);
  const meshes: THREE.Mesh[] = [];
  root.traverse((o) => {
    const m = o as THREE.Mesh;
    if (m.isMesh && m.visible) meshes.push(m);
  });
  target.updateMatrixWorld(true);
  const made = mergeInto(target, meshes, target.matrixWorld.clone().invert());
  for (const m of meshes) m.removeFromParent();
  return { before: meshes.length, after: made };
}

/**
 * Merge the meshes of an articulated model per moving part: each node accepted by `isPart`
 * keeps one mesh per material containing all of its rigidly attached descendant meshes.
 */
export function mergeRigid(root: THREE.Object3D, isPart: (o: THREE.Object3D) => boolean) {
  root.updateMatrixWorld(true);
  let before = 0;
  let after = 0;
  const parts: THREE.Object3D[] = [];
  root.traverse((o) => {
    if (o === root || isPart(o)) parts.push(o);
  });
  for (const part of parts) {
    const meshes: THREE.Mesh[] = [];
    const walk = (o: THREE.Object3D) => {
      for (const c of o.children) {
        if (isPart(c)) continue;
        if ((c as THREE.Mesh).isMesh) meshes.push(c as THREE.Mesh);
        walk(c);
      }
    };
    walk(part);
    if (meshes.length < 2) continue;
    before += meshes.length;
    after += mergeInto(part, meshes, part.matrixWorld.clone().invert());
    for (const m of meshes) {
      // keep any non-mesh children (e.g. joints) attached to the part
      for (const c of [...m.children]) if (!(c as THREE.Mesh).isMesh) part.attach(c);
      m.removeFromParent();
    }
  }
  return { before, after };
}
