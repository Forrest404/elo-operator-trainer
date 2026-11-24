import * as THREE from 'three';

/**
 * The robot hand expressed in the same convention as a Quest controller's grip pose:
 *   -Z = the direction the claw points (like the controller handle points),
 *   +Y = up, +X = right.
 * Returns M such that (robot wrist orientation) * M = that controller-style frame.
 * It's computed from the rest pose, where "up" is taken as straight up.
 */
export function handToControllerFrame(wristRestQuat: THREE.Quaternion) {
  const pointing = new THREE.Vector3(0, -1, 0).applyQuaternion(wristRestQuat).normalize(); // claw direction
  const z = pointing.clone().negate();
  const y = new THREE.Vector3(0, 1, 0).addScaledVector(z, -z.y).normalize(); // up, made perpendicular to the claw
  const x = new THREE.Vector3().crossVectors(y, z).normalize();
  const frame = new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().makeBasis(x, y, z));
  return wristRestQuat.clone().invert().multiply(frame);
}
