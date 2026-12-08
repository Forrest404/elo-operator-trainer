import * as THREE from 'three';
import { ROBOT } from '../config';

/**
 * Analytic IK for one ELO arm. Shoulder: out/in (abduction, about the forward axis Z), then
 * up/down (pitch, about X), then the elbow (X), then a 3-axis wrist: roll (Y), pitch (X), yaw (Z).
 * Joint frames match robot.glb: at zero, the arm hangs straight down (-Y) and the hand faces
 * forward (-Z).
 *
 * Because out/in comes first, the arm has two postures for most hand positions: the usual
 * "elbow down" one, and "elbow out" (upper arm rolled outward, forearm coming back in). The solver
 * stays in whichever posture the arm is already in and only changes when that one can't reach,
 * so the arm never swings around to swap posture mid-move.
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
    // Both postures reach: stay in the one the arm is already in (never swap mid-move). Starting
    // fresh, use the usual elbow-down posture.
    const dist = (x: ArmAngles) => Math.abs(x.abd - cur!.abd) + Math.abs(x.pitch - cur!.pitch) + 0.5 * Math.abs(x.elbow - cur!.elbow);
    useOut = cur ? dist(_a2) < dist(_a1) : false;
  } else if (okDown || okOut) useOut = okOut;
  else useOut = errOut < errDown;
  Object.assign(out, useOut ? _a2 : _a1);

  const reachedPos = (useOut ? errOut : errDown) < 0.01;
  if (side === 'L') sidedAngles(out, 'L', out);
  return { reached: reachedPos && dc === d, elbowOut: useOut };
}

/**
 * Solve the other five joints for a given shoulder out/in (abduction) angle `abd` (in `side`'s own
 * convention). With that angle fixed the arm moves in one plane through the shoulder's forward axis,
 * so the wrist goes to the point of that plane nearest the target: it is off sideways by at most the
 * target's distance from the axis, and exact when `abd` is the exact angle.
 *
 * Used for a hand straight in front of the shoulder. There the exact out/in angle swings through up
 * to 180 degrees for a hand move of a centimetre or two, and waiting for that swing would stall the hand.
 */
export function solveArmAtAbd(
  target: THREE.Vector3,
  targetQuat: THREE.Quaternion,
  side: Side,
  abd: number,
  out: ArmAngles,
  L1 = ROBOT.upperArm,
  L2 = ROBOT.forearm,
  lim: Limits = ROBOT.arm,
): { reached: boolean } {
  const t = target.clone();
  const q = targetQuat.clone();
  let a = abd;
  if (side === 'L') {
    mirrorVec(t);
    mirrorQuat(q);
    a = -abd;
  }
  // wrist = Rz(a) * (0, Y, Zc): Y is the target's (signed) distance from the axis within the plane
  let Y = -t.x * Math.sin(a) + t.y * Math.cos(a);
  let Zc = t.z;
  let d = Math.hypot(Y, Zc);
  if (d < 1e-6) (Y = -1), (Zc = 0), (d = 1);
  const dc = clamp(d, Math.abs(L1 - L2) + 1e-3, L1 + L2 - 1e-4);
  Y *= dc / d;
  Zc *= dc / d;
  const elbow = clamp(Math.acos(clamp((dc * dc - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1, 1)), lim.elbow.min, lim.elbow.max);
  const vy = -L1 - L2 * Math.cos(elbow);
  const vz = -L2 * Math.sin(elbow);
  let pitch = wrap(Math.atan2(Zc, Y) - Math.atan2(vz, vy));
  if (pitch < lim.pitch.min - 0.5) pitch += Math.PI * 2; // keep continuous with the arm raised overhead
  pitch = clamp(pitch, lim.pitch.min, lim.pitch.max);

  forearmRotation(pitch, a, elbow, _qA);
  _qA.invert().multiply(q);
  _e.setFromQuaternion(_qA, 'YXZ');
  out.pitch = pitch;
  out.abd = a;
  out.elbow = elbow;
  out.roll = clamp(_e.y, lim.roll.min, lim.roll.max);
  out.wristPitch = clamp(_e.x, lim.wristPitch.min, lim.wristPitch.max);
  out.wristYaw = clamp(_e.z, lim.wristYaw.min, lim.wristYaw.max);
  const reached = armFK(out, L1, L2).wrist.distanceTo(t) < 0.01;
  if (side === 'L') {
    sidedAngles(out, 'L', out);
    out.abd = abd;
  }
  return { reached };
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
