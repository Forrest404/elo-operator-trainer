import * as THREE from 'three';
import { ROBOT } from '../config';

/**
 * Analytic IK for one ELO arm: shoulder pitch (X), shoulder abduction (Z), elbow (X),
 * then a 3-axis wrist: roll (Y), pitch (X), yaw (Z). Joint frames match robot.glb:
 * at zero, the arm hangs straight down (-Y) and the hand faces forward (-Z).
 *
 * Inputs are expressed in the torso frame with the origin at the shoulder (abduction) joint.
 * The left arm is solved as a mirror of the right arm.
 */
export interface ArmAngles {
  pitch: number;
  abd: number;
  elbow: number;
  roll: number;
  wristPitch: number;
  wristYaw: number;
}

export type Side = 'L' | 'R';
type Limits = typeof ROBOT.arm;

const clamp = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v));
const _qA = new THREE.Quaternion();
const _qB = new THREE.Quaternion();
const _qC = new THREE.Quaternion();
const _e = new THREE.Euler();
const X = new THREE.Vector3(1, 0, 0);
const Z = new THREE.Vector3(0, 0, 1);

/** Rotation of the forearm frame relative to the torso, for the right arm. */
export function forearmRotation(pitch: number, abd: number, elbow: number, out = new THREE.Quaternion()) {
  return out
    .setFromAxisAngle(X, pitch)
    .multiply(_qB.setFromAxisAngle(Z, abd))
    .multiply(_qC.setFromAxisAngle(X, elbow));
}

/** Forward kinematics (right-arm convention): wrist centre position and hand orientation. */
export function armFK(a: ArmAngles, L1 = ROBOT.upperArm, L2 = ROBOT.forearm) {
  const shoulder = new THREE.Quaternion().setFromAxisAngle(X, a.pitch).multiply(new THREE.Quaternion().setFromAxisAngle(Z, a.abd));
  const elbowPos = new THREE.Vector3(0, -L1, 0).applyQuaternion(shoulder);
  const fore = forearmRotation(a.pitch, a.abd, a.elbow);
  const wrist = elbowPos.clone().add(new THREE.Vector3(0, -L2, 0).applyQuaternion(fore));
  const hand = fore.clone().multiply(new THREE.Quaternion().setFromEuler(new THREE.Euler(a.wristPitch, a.roll, a.wristYaw, 'YXZ')));
  return { wrist, hand, elbow: elbowPos };
}

/** Mirror a right-arm pose problem to the left arm (reflection across the YZ plane). */
export function mirrorVec(v: THREE.Vector3) {
  return v.set(-v.x, v.y, v.z);
}
export function mirrorQuat(q: THREE.Quaternion) {
  return q.set(q.x, -q.y, -q.z, q.w);
}

/**
 * Solve joint angles so the wrist centre reaches `target` and the hand matches `targetQuat`.
 * Unreachable targets are pulled to the nearest reachable point; all angles are clamped.
 * Returns `reached = false` when clamping moved the wrist noticeably.
 */
export function solveArm(
  target: THREE.Vector3,
  targetQuat: THREE.Quaternion,
  side: Side,
  out: ArmAngles,
  L1 = ROBOT.upperArm,
  L2 = ROBOT.forearm,
  lim: Limits = ROBOT.arm,
): { reached: boolean } {
  const t = target.clone();
  const q = targetQuat.clone();
  if (side === 'L') {
    mirrorVec(t);
    mirrorQuat(q);
  }

  // Elbow from the shoulder-wrist distance (law of cosines). e = 0 is a straight arm.
  const dMax = L1 + L2 - 1e-4;
  const dMin = Math.abs(L1 - L2) + 1e-3;
  let d = t.length();
  if (d < 1e-6) t.set(0, -1, 0), (d = 1);
  const dc = clamp(d, dMin, dMax);
  if (dc !== d) t.multiplyScalar(dc / d);
  const cosE = clamp((dc * dc - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1, 1);
  let elbow = Math.acos(cosE);

  // Wrist position in the frame after the shoulder rotations: w = (0, -L1 - L2 cos e, -L2 sin e)
  const k = L1 + L2 * Math.cos(elbow);
  let abd = Math.asin(clamp(t.x / k, -1, 1));
  const c = -k * Math.cos(abd);
  const wz = -L2 * Math.sin(elbow);
  let pitch = Math.atan2(t.z, t.y) - Math.atan2(wz, c);
  pitch = Math.atan2(Math.sin(pitch), Math.cos(pitch));
  // Keep pitch continuous near the back of the range (arm raised overhead).
  if (pitch < lim.pitch.min - 0.5) pitch += Math.PI * 2;

  pitch = clamp(pitch, lim.pitch.min, lim.pitch.max);
  abd = clamp(abd, lim.abd.min, lim.abd.max);
  elbow = clamp(elbow, lim.elbow.min, lim.elbow.max);

  // Wrist: relative rotation between forearm and desired hand, decomposed as roll-pitch-yaw.
  forearmRotation(pitch, abd, elbow, _qA);
  _qA.invert().multiply(q);
  _e.setFromQuaternion(_qA, 'YXZ');
  out.pitch = pitch;
  out.abd = abd;
  out.elbow = elbow;
  out.roll = clamp(_e.y, lim.roll.min, lim.roll.max);
  out.wristPitch = clamp(_e.x, lim.wristPitch.min, lim.wristPitch.max);
  out.wristYaw = clamp(_e.z, lim.wristYaw.min, lim.wristYaw.max);

  const reachedPos = armFK(out, L1, L2).wrist.distanceTo(t) < 0.01;
  if (side === 'L') {
    out.abd = -out.abd;
    out.roll = -out.roll;
    out.wristYaw = -out.wristYaw;
  }
  return { reached: reachedPos && dc === d };
}

/** Fill `out` with the mirrored-for-side version of a right-arm pose. */
export function sidedAngles(a: ArmAngles, side: Side, out: ArmAngles = { ...a }): ArmAngles {
  const s = side === 'L' ? -1 : 1;
  out.pitch = a.pitch;
  out.abd = a.abd * s;
  out.elbow = a.elbow;
  out.roll = a.roll * s;
  out.wristPitch = a.wristPitch;
  out.wristYaw = a.wristYaw * s;
  return out;
}
