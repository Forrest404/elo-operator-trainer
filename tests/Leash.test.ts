import { describe, it, expect } from 'vitest';
import * as THREE from 'three';
import { leashed } from '../src/app/leash';

const v = (x: number, y: number, z: number) => new THREE.Vector3(x, y, z);

describe('the keyboard hand stays near the robot hand', () => {
  it('a hand within reach of the leash is left where it is', () => {
    expect(leashed(v(0.03, 0, 0), v(0, 0, 0), 0.08)).toBeNull();
  });
  it('a hand that ran on past a stopped robot hand is pulled back to the end of the leash, same direction', () => {
    const p = leashed(v(0, -0.5, 0), v(0, -0.1, 0), 0.08)!;
    expect(p.x).toBeCloseTo(0);
    expect(p.y).toBeCloseTo(-0.18);
    expect(p.z).toBeCloseTo(0);
  });
  it('does not change the vectors it is given', () => {
    const hand = v(1, 0, 0);
    const robot = v(0, 0, 0);
    leashed(hand, robot, 0.08);
    expect(hand.x).toBe(1);
    expect(robot.x).toBe(0);
  });
});
