import * as THREE from 'three';

/**
 * Maps the operator's tracked space (XR rig local) onto the robot's carriage frame
 * (the frame that rides on top of the shaft and turns with the base).
 *
 *   carriage = O * rigLocal
 *
 * O puts the operator's head exactly at the robot's eye and turns the operator's facing
 * direction (yaw only) into the robot's forward (-Z). The rig itself is then placed at
 * carriageWorld * O^-1, so the headset camera sees through the robot's eyes.
 */
export function computeOffset(headPos: THREE.Vector3, headQuat: THREE.Quaternion, eye: THREE.Vector3, out = new THREE.Matrix4(), yawOverride?: number) {
  const yaw = yawOverride ?? headYaw(headQuat);
  const t1 = new THREE.Matrix4().makeTranslation(eye.x, eye.y, eye.z);
  const r = new THREE.Matrix4().makeRotationY(-yaw);
  const t2 = new THREE.Matrix4().makeTranslation(-headPos.x, -headPos.y, -headPos.z);
  return out.multiplyMatrices(t1, r).multiply(t2);
}

/** Heading of a head/controller orientation about +Y (0 = facing -Z). */
export function headYaw(q: THREE.Quaternion) {
  const fwd = new THREE.Vector3(0, 0, -1).applyQuaternion(q);
  return Math.atan2(-fwd.x, -fwd.z);
}

/**
 * Neck pan and head tilt of an orientation in the carriage frame, via swing-twist decomposition:
 * q = Ry(pan) * Rx(tilt) * Rz(roll). Unlike Euler angles this stays continuous when looking
 * straight down (or past it, e.g. bent over and looking back), so the neck never "flips" 90-180 deg.
 */
export function headAngles(q: THREE.Quaternion) {
  const tw = Math.hypot(q.y, q.w) || 1;
  const pan = 2 * Math.atan2(q.y / tw, q.w / tw);
  // swing = Ry(-pan) * q
  const sw = _qa.set(0, -q.y / tw, 0, q.w / tw).multiply(q);
  if (sw.w < 0) sw.set(-sw.x, -sw.y, -sw.z, -sw.w);
  const tilt = 2 * Math.atan2(sw.x, sw.w);
  const roll = 2 * Math.atan2(sw.z, sw.w);
  return { pan: Math.atan2(Math.sin(pan), Math.cos(pan)), tilt, roll };
}
const _qa = new THREE.Quaternion();

/** Head pan/tilt of a pose already expressed in the carriage frame. */
export function panTilt(qCarriage: THREE.Quaternion) {
  const a = headAngles(qCarriage);
  return { pan: a.pan, tilt: a.tilt };
}

/**
 * How far the operator is leaning forward at the hips (rad, + = forward). Leaning moves the head
 * forward AND down around the hips, so the angle comes from the head position relative to a hip
 * pivot `hipToEye` metres below where the head was at calibration. Looking down without leaning
 * barely moves the head, so it doesn't count.
 */
export function humanLean(headCarriage: THREE.Vector3, eyeRest: THREE.Vector3, hipToEye: number) {
  const fwd = eyeRest.z - headCarriage.z; // forward is -Z
  const up = headCarriage.y - (eyeRest.y - hipToEye);
  return Math.atan2(fwd, Math.max(0.05, up));
}

/** Robot hip lean target from the operator's lean: small sways are ignored, then 1:1, clamped. */
export function robotLean(humanAngle: number, deadzone: number, max: number) {
  return Math.min(max, Math.max(0, humanAngle - deadzone));
}

/** Position of point `p` on a body that leans forward by `angle` about `pivot` (rotation about X). */
export function leanPoint(p: THREE.Vector3, pivot: THREE.Vector3, angle: number, out = new THREE.Vector3()) {
  return out.copy(p).sub(pivot).applyAxisAngle(_X, -angle).add(pivot);
}
const _X = new THREE.Vector3(1, 0, 0);

export class Calibration {
  /** Operator rig-local -> carriage frame. */
  readonly O = new THREE.Matrix4();
  readonly Oinv = new THREE.Matrix4();
  locked = false;
  /** Operator heading that maps to robot forward; set once when entering a screen so looking around still works. */
  yaw = 0;

  setYaw(headQuat: THREE.Quaternion) {
    this.yaw = headYaw(headQuat);
  }

  /** Keep the operator's head on the robot eye while aligning; freeze when the operator presses A. */
  update(headPos: THREE.Vector3, headQuat: THREE.Quaternion, eye: THREE.Vector3) {
    if (this.locked) return;
    computeOffset(headPos, headQuat, eye, this.O, this.yaw);
    this.Oinv.copy(this.O).invert();
  }

  get rotation() {
    return new THREE.Quaternion().setFromRotationMatrix(this.O);
  }

  lock() {
    this.locked = true;
  }
  unlock() {
    this.locked = false;
  }

  toCarriage(pos: THREE.Vector3, quat: THREE.Quaternion | null, outPos: THREE.Vector3, outQuat?: THREE.Quaternion) {
    outPos.copy(pos).applyMatrix4(this.O);
    if (quat && outQuat) {
      const r = new THREE.Quaternion().setFromRotationMatrix(this.O);
      outQuat.copy(r).multiply(quat);
    }
  }
}

/** True when both controllers are within `tol` metres of their ghost-hand targets. */
export function handsAligned(l: THREE.Vector3, r: THREE.Vector3, ghostL: THREE.Vector3, ghostR: THREE.Vector3, tol: number) {
  return l.distanceTo(ghostL) < tol && r.distanceTo(ghostR) < tol;
}
