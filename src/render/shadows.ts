import * as THREE from 'three';

/**
 * With baked lighting, nothing fixed casts a live shadow: its shadows are already in the lightmaps.
 * That includes the few fixed things without a lightmap (glass): left casting, the fridge's glass
 * shelves threw a shadow through the fridge's side onto the worktop. Loose things (dishes, trash,
 * chairs: extras.body = 'dynamic') are left as they are.
 */
export function fixedCastNoShadows(kitchen: THREE.Object3D) {
  const visit = (o: THREE.Object3D) => {
    if (o.userData?.body === 'dynamic') return;
    if ((o as THREE.Mesh).isMesh) o.castShadow = false;
    o.children.forEach(visit);
  };
  visit(kitchen);
}
