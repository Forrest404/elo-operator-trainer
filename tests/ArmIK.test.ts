import { describe, it, expect } from 'vitest';
import * as THREE from 'three';
import { armFK, solveArm, solveArmAtAbd, mirrorQuat, mirrorVec, sidedAngles, type ArmAngles } from '../src/robot/ArmIK';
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

  // The shoulder's out/in joint turns about the forward axis. For a hand close to that axis (straight
  // in front of the shoulder) a tiny hand move needs a huge out/in swing, so the robot solves the
  // other joints for whatever out/in angle the shoulder really has.
  describe('solving the other joints for a given out/in angle', () => {
    it('with the exact out/in angle it reaches the same pose as the full solver', () => {
      for (let i = 0; i < 200; i++) {
        const pose = randomPose();
        const { wrist, hand } = armFK(pose);
        const out = blank();
        solveArmAtAbd(wrist, hand, 'R', pose.abd, out);
        const fk = armFK(out);
        expect(fk.wrist.distanceTo(wrist)).toBeLessThan(1e-4);
        expect(fk.hand.angleTo(hand)).toBeLessThan(1e-3);
        expect(out.abd).toBeCloseTo(pose.abd, 9);
      }
    });

    it('with another out/in angle the hand is off only sideways, never by more than its distance from the axis', () => {
      const q = new THREE.Quaternion();
      for (let i = 0; i < 200; i++) {
        // a hand a few centimetres from the shoulder's forward axis, 20 to 40 cm ahead
        const r = rnd(0.002, 0.06);
        const ang = rnd(-Math.PI, Math.PI);
        const target = new THREE.Vector3(r * Math.cos(ang), r * Math.sin(ang), -rnd(0.2, 0.4));
        const abd = rnd(-0.5, 0.5);
        const out = blank();
        solveArmAtAbd(target, q, 'R', abd, out);
        const fk = armFK(out);
        expect(out.abd).toBe(abd);
        expect(fk.wrist.distanceTo(target)).toBeLessThan(r + 1e-4);
        expect(Math.abs(fk.wrist.z - target.z)).toBeLessThan(0.01);
      }
    });

    it('a hand passing 1 cm from the axis is followed with the out/in joint held still', () => {
      const q = new THREE.Quaternion();
      const out = blank();
      let prev: ArmAngles | null = null;
      for (let y = -0.15; y <= 0.15 + 1e-9; y += 0.005) {
        const target = new THREE.Vector3(0.01, y, -0.31);
        solveArmAtAbd(target, q, 'R', 0.05, out);
        expect(armFK(out).wrist.distanceTo(target)).toBeLessThan(Math.hypot(0.01, y) + 1e-4); // never further off than the hand is from the axis
        if (Math.abs(y) < 0.05) expect(armFK(out).wrist.distanceTo(target)).toBeLessThan(0.013);
        // no joint jumps between neighbouring points on the way through
        if (prev) for (const k of ['pitch', 'elbow'] as const) expect(Math.abs(out[k] - prev[k]), `${k} at y=${y.toFixed(3)}`).toBeLessThan(0.05);
        prev = { ...out };
      }
    });

    it('the left arm is the mirror of the right', () => {
      const pose = randomPose();
      const { wrist, hand } = armFK(pose);
      const r = blank();
      const l = blank();
      solveArmAtAbd(wrist, hand, 'R', pose.abd, r);
      solveArmAtAbd(mirrorVec(wrist.clone()), mirrorQuat(hand.clone()), 'L', -pose.abd, l);
      const back = sidedAngles(l, 'L');
      for (const k of Object.keys(r) as (keyof ArmAngles)[]) expect(back[k]).toBeCloseTo(r[k], 6);
    });
  });
});
