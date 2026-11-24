import { describe, it, expect } from 'vitest';
import * as THREE from 'three';
import { handToControllerFrame } from '../src/robot/HandFrame';
import { armFK, sidedAngles, mirrorQuat } from '../src/robot/ArmIK';
import { ROBOT } from '../src/config';

describe('robot hand axes in controller convention', () => {
  it('blue (Z) runs back along the claw, green (Y) is up, red (X) is to the right', () => {
    for (const side of ['R', 'L'] as const) {
      let { hand } = armFK(sidedAngles(sidedAngles(ROBOT.restArm, side), side)); // right-arm convention FK
      if (side === 'L') hand = mirrorQuat(hand.clone());
      const M = handToControllerFrame(hand);
      const axes = hand.clone().multiply(M);
      const claw = new THREE.Vector3(0, -1, 0).applyQuaternion(hand); // direction the claw points
      const z = new THREE.Vector3(0, 0, 1).applyQuaternion(axes);
      const y = new THREE.Vector3(0, 1, 0).applyQuaternion(axes);
      const x = new THREE.Vector3(1, 0, 0).applyQuaternion(axes);
      expect(z.dot(claw)).toBeCloseTo(-1, 5); // -Z points along the claw, like a controller's -Z
      expect(y.y).toBeGreaterThan(0.9); // up
      expect(x.x).toBeGreaterThan(0.9); // right
    }
  });
});
