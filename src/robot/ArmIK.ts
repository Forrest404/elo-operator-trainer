import * as THREE from 'three';
import { ROBOT } from '../config';

/**
 * Analytic IK for one ELO arm. Shoulder: out/in (abduction, about the forward axis Z), then
 * up/down (pitch, about X), then the elbow (X), then a 3-axis wrist: roll (Y), pitch (X), yaw (Z).
 * Joint frames match robot.glb: at zero, the arm hangs straight down (-Y) and the hand faces
 * forward (-Z).
 *
 * Because out/in comes first, the arm has two postures for most hand positions:
 *  - "elbow down": the usual posture,
 *  - "elbow out": the upper arm is rolled outward, so the elbow sticks out and the forearm comes
 *    back in. This is what lets the two hands meet in the middle in front of the chest without
 *    the upper arms hitting the torso.
 * The solver picks the posture closest to the arm's current pose, so it never flips suddenly.
 *
 * Inputs are in the torso frame with the origin at the shoulder joint. The left arm is solved as
 * a mirror of the right arm.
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
const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));
const _qA = new THREE.Quaternion();
const _qB = new THREE.Quaternion();
const _qC = new THREE.Quaternion();
const _e = new THREE.Euler();
const X = new THREE.Vector3(1, 0, 0);
const Z = new THREE.Vector3(0, 0, 1);

/** Shoulder rotation (upper-arm frame relative to the torso), right-arm convention. */
export function shoulderRotation(pitch: number, abd: number, out = new THREE.Quaternion()) {
  return out.setFromAxisAngle(Z, abd).multiply(_qB.setFromAxisAngle(X, pitch));
}

/** Rotation of the forearm frame relative to the torso, for the right arm. */
export function forearmRotation(pitch: number, abd: number, elbow: number, out = new THREE.Quaternion()) {
  return shoulderRotation(pitch, abd, out).multiply(_qC.setFromAxisAngle(X, elbow));
}

/** Forward kinematics (right-arm convention): wrist centre position and hand orientation. */
export function armFK(a: ArmAngles, L1 = ROBOT.upperArm, L2 = ROBOT.forearm) {
  const shoulder = shoulderRotation(a.pitch, a.abd, new THREE.Quaternion());
  const elbowPos = new THREE.Vector3(0, -L1, 0).applyQuaternion(shoulder);
  const fore = forearmRotation(a.pitch, a.abd, a.elbow, new THREE.Quaternion());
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

/** One posture: branch = -1 ("elbow down", usual) or +1 ("elbow out"). Right-arm convention. */
function solveBranch(t: THREE.Vector3, q: THREE.Quaternion, branch: number, L1: number, L2: number, lim: Limits, abdHint: number, out: ArmAngles) {
  const cosE = clamp((t.lengthSq() - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1, 1);
  let elbow = Math.acos(cosE);
  // After Rz(abd), the arm moves in a plane: wrist = Rz(abd) * (0, Y, Zc) with Y = branch * r
  const r = Math.hypot(t.x, t.y);
  let abd: number;
  if (r < 1e-5) abd = abdHint;
  else abd = branch < 0 ? Math.atan2(t.x, -t.y) : Math.atan2(-t.x, t.y);
  const Y = branch < 0 ? -r : r;
  // planar 2-link: (Y, Zc) = Rx(pitch) * (vy, vz), (vy, vz) = (-L1 - L2 cos e, -L2 sin e)
  const vy = -L1 - L2 * Math.cos(elbow);
  const vz = -L2 * Math.sin(elbow);
  let pitch = wrap(Math.atan2(t.z, Y) - Math.atan2(vz, vy));
  if (pitch < lim.pitch.min - 0.5) pitch += Math.PI * 2; // keep continuous with the arm raised overhead
  abd = wrap(abd);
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
  return armFK(out, L1, L2).wrist.distanceTo(t);
}

/** Hand this far (m) inside the shoulder line switches to the elbow-out posture; back out past RELEASE. */
const ELBOW_OUT_ENTER = -0.08;
const ELBOW_OUT_RELEASE = -0.03;
/** Shoulder rolled out more than this (rad) means the arm is currently in the elbow-out posture. */
const ELBOW_OUT_ABD = 0.6;

const _a1: ArmAngles = { pitch: 0, abd: 0, elbow: 0, roll: 0, wristPitch: 0, wristYaw: 0 };
const _a2: ArmAngles = { ..._a1 };

/**
 * Solve joint angles so the wrist centre reaches `target` and the hand matches `targetQuat`.
 * Unreachable targets are pulled to the nearest reachable point; all angles are clamped.
 * `current` (same side's convention) picks the posture closest to where the arm already is.
 */
export function solveArm(
  target: THREE.Vector3,
  targetQuat: THREE.Quaternion,
  side: Side,
  out: ArmAngles,
  L1 = ROBOT.upperArm,
  L2 = ROBOT.forearm,
  lim: Limits = ROBOT.arm,
  current?: ArmAngles,
): { reached: boolean; elbowOut: boolean } {
  const t = target.clone();
  const q = targetQuat.clone();
  if (side === 'L') {
    mirrorVec(t);
    mirrorQuat(q);
  }
  const cur = current ? sidedAngles(current, side, { ...current }) : undefined; // to right-arm convention

  // Elbow from the shoulder-wrist distance (law of cosines). e = 0 is a straight arm.
  const dMax = L1 + L2 - 1e-4;
  const dMin = Math.abs(L1 - L2) + 1e-3;
  let d = t.length();
  if (d < 1e-6) t.set(0, -1, 0), (d = 1);
  const dc = clamp(d, dMin, dMax);
  if (dc !== d) t.multiplyScalar(dc / d);

  const hint = cur?.abd ?? 0;
  const errDown = solveBranch(t, q, -1, L1, L2, lim, hint, _a1);
  const errOut = solveBranch(t, q, +1, L1, L2, lim, hint, _a2);
  const okDown = errDown < 1e-3;
  const okOut = errOut < 1e-3;
  let useOut: boolean;
  if (okDown && okOut) {
    // Both postures reach. When the hand comes inside the shoulder line (toward the middle), stick
    // the elbow out, like a person bringing their hands together; otherwise keep the elbow down.
    // Hysteresis around the switch point so the arm doesn't keep changing posture.
    const wasOut = !!cur && cur.abd > ELBOW_OUT_ABD;
    useOut = t.x < (wasOut ? ELBOW_OUT_RELEASE : ELBOW_OUT_ENTER);
  } else if (okDown || okOut) useOut = okOut;
  else useOut = errOut < errDown;
  Object.assign(out, useOut ? _a2 : _a1);

  const reachedPos = (useOut ? errOut : errDown) < 0.01;
  if (side === 'L') sidedAngles(out, 'L', out);
  return { reached: reachedPos && dc === d, elbowOut: useOut };
}

/** Fill `out` with the mirrored-for-side version of a right-arm pose (it is its own inverse). */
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
