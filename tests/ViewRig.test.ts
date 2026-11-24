import { describe, it, expect } from 'vitest';
import * as THREE from 'three';
import { firstPersonCorrection, blendRigid, ease } from '../src/app/ViewRig';
import { headAngles } from '../src/app/Calibration';

const D = Math.PI / 180;
const LIM = { panMin: -90 * D, panMax: 90 * D, tiltMin: -40 * D, tiltMax: 35 * D };
const eye = new THREE.Vector3(0, 0.6, -0.09);
const shownPose = (K: THREE.Matrix4, head: THREE.Vector3, q: THREE.Quaternion) => {
  const p = new THREE.Vector3();
  const r = new THREE.Quaternion();
  new THREE.Matrix4().compose(head, q, new THREE.Vector3(1, 1, 1)).premultiply(K).decompose(p, r, new THREE.Vector3());
  return { p, e: new THREE.Euler().setFromQuaternion(r, 'YXZ') };
};

describe('first-person view', () => {
  it('puts the camera exactly at the robot eye wherever the operator’s head is', () => {
    const head = new THREE.Vector3(0.3, 0.45, -0.4); // operator stepped and ducked
    const q = new THREE.Quaternion().setFromEuler(new THREE.Euler(-0.2, 0.5, 0, 'YXZ'));
    const { p, e } = shownPose(firstPersonCorrection(head, q, eye, LIM), head, q);
    expect(p.distanceTo(eye)).toBeLessThan(1e-9);
    expect(e.y).toBeCloseTo(0.5, 6); // within limits: view follows the head exactly
    expect(e.x).toBeCloseTo(-0.2, 6);
  });

  it('stops turning at the neck limit and stops tilting at the head limits', () => {
    const head = new THREE.Vector3();
    const q = new THREE.Quaternion().setFromEuler(new THREE.Euler(-70 * D, 150 * D, 0, 'YXZ'));
    const { e } = shownPose(firstPersonCorrection(head, q, eye, LIM), head, q);
    expect(e.y).toBeCloseTo(90 * D, 5);
    expect(e.x).toBeCloseTo(-40 * D, 5);
    const up = new THREE.Quaternion().setFromEuler(new THREE.Euler(60 * D, -120 * D, 0, 'YXZ'));
    const r = shownPose(firstPersonCorrection(head, up, eye, LIM), head, up).e;
    expect(r.y).toBeCloseTo(-90 * D, 5);
    expect(r.x).toBeCloseTo(35 * D, 5);
  });

  it('can be held at the robot’s actual angles when its head is blocked', () => {
    const head = new THREE.Vector3();
    const q = new THREE.Quaternion().setFromEuler(new THREE.Euler(0, 60 * D, 0, 'YXZ'));
    const { e } = shownPose(firstPersonCorrection(head, q, eye, LIM, { pan: 20 * D }), head, q);
    expect(e.y).toBeCloseTo(20 * D, 5);
  });

  it('blends smoothly between chase and first-person rigs', () => {
    const a = new THREE.Matrix4().makeTranslation(0, 0, 0);
    const b = new THREE.Matrix4().makeTranslation(0, 1, 2);
    const p = new THREE.Vector3().setFromMatrixPosition(blendRigid(a, b, ease(0.5)));
    expect(p.y).toBeCloseTo(0.5);
    expect(ease(0)).toBe(0);
    expect(ease(1)).toBe(1);
  });

  it('looking straight down or past it (bent over) never flips the neck', () => {
    for (const pitchDeg of [-80, -89.9, -90, -95, -110]) {
      const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), pitchDeg * D);
      const a = headAngles(q);
      expect(Math.abs(a.pan)).toBeLessThan(1e-6);
      expect(a.tilt).toBeCloseTo(pitchDeg * D, 6);
    }
    // turned 30 deg and looking 100 deg down: pan stays 30
    const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), 30 * D)
      .multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -100 * D));
    expect(headAngles(q).pan).toBeCloseTo(30 * D, 6);
    expect(headAngles(q).tilt).toBeCloseTo(-100 * D, 6);
  });
});
