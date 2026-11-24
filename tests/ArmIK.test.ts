import { describe, it, expect } from 'vitest';
import * as THREE from 'three';
import { armFK, solveArm, mirrorQuat, mirrorVec, sidedAngles, type ArmAngles } from '../src/robot/ArmIK';
import { ROBOT } from '../src/config';

// deterministic PRNG
let seed = 1234;
const rnd = (lo: number, hi: number) => {
  seed = (seed * 16807) % 2147483647;
  return lo + ((seed - 1) / 2147483646) * (hi - lo);
};

function randomPose(): ArmAngles {
  return {
    pitch: rnd(-0.6, 2.2),
    abd: rnd(-0.2, 1.4),
    elbow: rnd(0.3, 2.2),
    roll: rnd(-2.5, 2.5),
    wristPitch: rnd(-1.3, 1.3),
    wristYaw: rnd(-0.9, 0.9),
  };
}

const blank = (): ArmAngles => ({ pitch: 0, abd: 0, elbow: 0, roll: 0, wristPitch: 0, wristYaw: 0 });

describe('ArmIK', () => {
  it('reproduces reachable right-arm poses (position and orientation)', () => {
    for (let i = 0; i < 300; i++) {
      const pose = randomPose();
      const { wrist, hand } = armFK(pose);
      const out = blank();
      const r = solveArm(wrist, hand, 'R', out);
      expect(r.reached).toBe(true);
      const fk = armFK(out);
      expect(fk.wrist.distanceTo(wrist)).toBeLessThan(1e-3);
      expect(fk.hand.angleTo(hand)).toBeLessThan(1e-3);
    }
  });

  it('mirrors correctly for the left arm', () => {
    for (let i = 0; i < 100; i++) {
      const pose = randomPose();
      const { wrist, hand } = armFK(pose);
      // the same pose on the left arm is the mirror image
      const lw = mirrorVec(wrist.clone());
      const lq = mirrorQuat(hand.clone());
      const out = blank();
      solveArm(lw, lq, 'L', out);
      const asRight = sidedAngles(out, 'L');
      const fk = armFK(asRight);
      expect(fk.wrist.distanceTo(wrist)).toBeLessThan(1e-3);
      expect(fk.hand.angleTo(hand)).toBeLessThan(1e-3);
      expect(out.abd).toBeCloseTo(-pose.abd, 3);
    }
  });

  it('stretches toward unreachable targets and reports not reached', () => {
    const out = blank();
    const far = new THREE.Vector3(0, -0.2, -2);
    const r = solveArm(far, new THREE.Quaternion(), 'R', out);
    expect(r.reached).toBe(false);
    expect(out.elbow).toBeLessThan(0.06); // near-straight (tiny bend kept to avoid the singularity)
    const dir = armFK(out).wrist.normalize();
    expect(dir.angleTo(far.clone().normalize())).toBeLessThan(0.01);
  });

  it('never exceeds joint limits', () => {
    const lim = ROBOT.arm;
    for (let i = 0; i < 300; i++) {
      const out = blank();
      const t = new THREE.Vector3(rnd(-1, 1), rnd(-1, 1), rnd(-1, 1));
      const q = new THREE.Quaternion().setFromEuler(new THREE.Euler(rnd(-3, 3), rnd(-3, 3), rnd(-3, 3)));
      solveArm(t, q, i % 2 ? 'L' : 'R', out);
      const r = sidedAngles(out, i % 2 ? 'L' : 'R');
      expect(r.pitch).toBeGreaterThanOrEqual(lim.pitch.min - 1e-9);
      expect(r.pitch).toBeLessThanOrEqual(lim.pitch.max + 1e-9);
      expect(r.abd).toBeGreaterThanOrEqual(lim.abd.min - 1e-9);
      expect(r.abd).toBeLessThanOrEqual(lim.abd.max + 1e-9);
      expect(r.elbow).toBeGreaterThanOrEqual(lim.elbow.min - 1e-9);
      expect(r.elbow).toBeLessThanOrEqual(lim.elbow.max + 1e-9);
      expect(Math.abs(r.wristPitch)).toBeLessThanOrEqual(lim.wristPitch.max + 1e-9);
      expect(Math.abs(r.wristYaw)).toBeLessThanOrEqual(lim.wristYaw.max + 1e-9);
    }
  });

  it('rest pose: jaws close side to side (left/right), mirrored on the two arms', () => {
    // jaw A opens along the hand's -Z axis; at rest that axis must be horizontal and sideways
    for (const side of ['R', 'L'] as const) {
      const a = sidedAngles(ROBOT.restArm, side);
      const { hand } = armFK(side === 'R' ? a : sidedAngles(a, 'L'));
      // FK is in right-arm convention, where +X is "outward" for either arm once mirrored
      const jaw = new THREE.Vector3(0, 0, -1).applyQuaternion(hand);
      expect(Math.abs(jaw.x)).toBeGreaterThan(0.99);
      expect(jaw.x).toBeGreaterThan(0); // camera / jaw A towards the outside
    }
  });

  it('rest pose puts the hands in front of the robot at waist height', () => {
    const { wrist } = armFK(ROBOT.restArm);
    expect(wrist.z).toBeLessThan(-0.15); // forward
    expect(wrist.y).toBeLessThan(-0.15); // below shoulder
  });
});
