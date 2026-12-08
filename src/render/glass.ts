import * as THREE from 'three';

/**
 * Glass the Quest can afford. Refractive glass (the scanned wine bottles, the tumblers) makes
 * three.js draw the whole scene twice a frame; plain see-through glass looks the same at arm's length.
 * The glass is also drawn a hair further back than it is: a scanned bottle's label lies exactly on
 * its glass, and at the same depth the two take turns being in front, which shimmers.
 */
export function plainGlass(root: THREE.Object3D) {
  root.traverse((o) => {
    const m = o as THREE.Mesh;
    if (!m.isMesh) return;
    for (const mat of [m.material].flat() as THREE.MeshPhysicalMaterial[]) {
      if (mat?.transmission > 0) {
        mat.opacity = 0.35 + 0.4 * (1 - mat.transmission);
        mat.transmission = 0;
        mat.transparent = true;
        mat.polygonOffset = true;
        mat.polygonOffsetFactor = 1;
        mat.polygonOffsetUnits = 1;
      }
      if (mat?.transparent) mat.depthWrite = false;
    }
  });
}
