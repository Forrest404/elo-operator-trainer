import * as THREE from 'three';
import { headAngles } from './Calibration';

export interface HeadLimits {
  panMin: number;
  panMax: number;
  tiltMin: number;
  tiltMax: number;
}

/**
 * First-person view correction, in the robot's carriage frame.
 *
 * The operator's tracked head (pos `head`, orientation `headQ`) is mapped onto the robot's eye:
 *  - position: the camera sits exactly at the robot's eye `eye` (so leaning or stepping can't
 *    push the view into a counter; it only goes where the collision-checked head goes);
 *  - orientation: pan (neck) and tilt (head) are clamped to the robot's limits, so turning
 *    further makes the view stop at the limit instead of looking through the robot.
 * `stop` optionally overrides pan/tilt (e.g. the robot's actual angles when its head is blocked).
 * Returns K such that K * (head pose) = displayed camera pose.
 */
export function firstPersonCorrection(
  head: THREE.Vector3,
  headQ: THREE.Quaternion,
  eye: THREE.Vector3,
  lim: HeadLimits,
  stop: { pan?: number; tilt?: number } = {},
  out = new THREE.Matrix4(),
) {
  const a = headAngles(headQ);
  const pan = stop.pan ?? THREE.MathUtils.clamp(a.pan, lim.panMin, lim.panMax);
  const tilt = stop.tilt ?? THREE.MathUtils.clamp(a.tilt, lim.tiltMin, lim.tiltMax);
  // shown = Ry(pan') * Rx(tilt' - tilt) * Ry(-pan) * headQ: only the clamped part changes
  const shown = _q1
    .setFromAxisAngle(_Y, pan)
    .multiply(_q4.setFromAxisAngle(_X, tilt - a.tilt))
    .multiply(_q5.setFromAxisAngle(_Y, -a.pan))
    .multiply(headQ);
  const delta = _q2.copy(shown).multiply(_q3.copy(headQ).invert());
  out.makeTranslation(eye.x, eye.y, eye.z)
    .multiply(_m.makeRotationFromQuaternion(delta))
    .multiply(_m2.makeTranslation(-head.x, -head.y, -head.z));
  return out;
}

/** Blend two rigid transforms (position lerp, rotation slerp). */
export function blendRigid(a: THREE.Matrix4, b: THREE.Matrix4, t: number, out = new THREE.Matrix4()) {
  a.decompose(_pa, _qa, _s);
  b.decompose(_pb, _qb, _s);
  return out.compose(_pa.lerp(_pb, t), _qa.slerp(_qb, t), _one);
}

/** Smooth 0..1 easing for the camera fly-in/out. */
export const ease = (t: number) => {
  const x = THREE.MathUtils.clamp(t, 0, 1);
  return x * x * (3 - 2 * x);
};

const _X = new THREE.Vector3(1, 0, 0);
const _Y = new THREE.Vector3(0, 1, 0);
const _q4 = new THREE.Quaternion();
const _q5 = new THREE.Quaternion();
const _q1 = new THREE.Quaternion();
const _q2 = new THREE.Quaternion();
const _q3 = new THREE.Quaternion();
const _m = new THREE.Matrix4();
const _m2 = new THREE.Matrix4();
const _pa = new THREE.Vector3();
const _pb = new THREE.Vector3();
const _qa = new THREE.Quaternion();
const _qb = new THREE.Quaternion();
const _s = new THREE.Vector3();
const _one = new THREE.Vector3(1, 1, 1);
