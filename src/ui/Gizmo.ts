import * as THREE from 'three';

/**
 * X/Y/Z axis arrows (X red, Y green, Z blue), drawn as solid meshes so they're clearly visible in
 * VR (WebGL lines are only 1 px wide). Used to line up the operator's hands with the robot's hands.
 */
export function makeAxes(length = 0.12, radius = 0.005, opacity = 1) {
  const g = new THREE.Group();
  const colors = ['#ff3b30', '#34c759', '#0a84ff'];
  const dirs = [new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 1)];
  const shaft = new THREE.CylinderGeometry(radius, radius, length * 0.8, 10);
  shaft.translate(0, length * 0.4, 0);
  const tip = new THREE.ConeGeometry(radius * 2.6, length * 0.2, 12);
  tip.translate(0, length * 0.9, 0);
  for (let i = 0; i < 3; i++) {
    const mat = new THREE.MeshBasicMaterial({ color: colors[i], transparent: opacity < 1, opacity, depthWrite: opacity >= 1 });
    const arrow = new THREE.Group();
    arrow.add(new THREE.Mesh(shaft, mat), new THREE.Mesh(tip, mat));
    arrow.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dirs[i]);
    g.add(arrow);
  }
  const hub = new THREE.Mesh(new THREE.SphereGeometry(radius * 2, 12, 8), new THREE.MeshBasicMaterial({ color: '#ffffff', transparent: opacity < 1, opacity }));
  g.add(hub);
  g.traverse((o) => (o.renderOrder = 5));
  return g;
}

/** The operator's hand marker: a small controller-sized block plus its X/Y/Z axes. */
export function makeHandMarker() {
  const g = new THREE.Group();
  const body = new THREE.Mesh(
    new THREE.BoxGeometry(0.035, 0.04, 0.1),
    new THREE.MeshStandardMaterial({ color: '#e9eef2', roughness: 0.6, transparent: true, opacity: 0.85 }),
  );
  g.add(body, makeAxes(0.13, 0.006, 1));
  return g;
}
