import { describe, it, expect } from 'vitest';
import * as THREE from 'three';
import { reaches, reachPastBase, BASE_RADIUS } from '../src/robot/elo/reach';

/**
 * Where the claw can get to, worked out with the arm's own solver. The kitchen's sizes are set
 * from these numbers (tests/KitchenFit.test.ts), so they are pinned here: a change to the arm, the
 * lift or the lean that moves them shows up as a failure with the old and the new figure.
 */
describe('how far the claw reaches', () => {
  it('measures from the front of the base, which is 0.274 m from its centre', () => {
    expect(BASE_RADIUS).toBeCloseTo(0.274, 3);
  });

  it('claw pointing forward: 0.43 m past the base between worktop and head height', () => {
    for (const h of [0.9, 1.2, 1.5]) expect(reachPastBase(h, 'forward'), `at ${h} m`).toBeGreaterThan(0.4);
    expect(reachPastBase(0.9, 'forward')).toBeLessThan(0.48);
  });

  it('claw pointing forward: nothing below 0.5 m standing upright, nor at 1.85 m and above', () => {
    expect(reachPastBase(0.45, 'forward')).toBeLessThan(0);
    expect(reachPastBase(0.55, 'forward')).toBeGreaterThan(0.2);
    expect(reachPastBase(1.7, 'forward')).toBeGreaterThan(0.3);
    expect(reachPastBase(1.85, 'forward')).toBeLessThan(0);
  });

  it('claw pointing down: 0.21 m past the base from 0.6 to 1.25 m, and no higher than 1.4 m', () => {
    for (const h of [0.6, 0.9, 1.25]) {
      expect(reachPastBase(h, 'down'), `at ${h} m`).toBeGreaterThan(0.18);
      expect(reachPastBase(h, 'down'), `at ${h} m`).toBeLessThan(0.26);
    }
    expect(reachPastBase(1.4, 'down')).toBeGreaterThan(0.1);
    expect(reachPastBase(1.45, 'down')).toBeLessThan(0);
    expect(reachPastBase(0.3, 'down')).toBeLessThan(0);
  });

  it('leaning forward reaches further and lower, and not as high', () => {
    expect(reachPastBase(1.0, 'forward', true)).toBeGreaterThan(reachPastBase(1.0, 'forward') + 0.08);
    expect(reachPastBase(0.45, 'forward', true)).toBeGreaterThan(0.25);
    expect(reachPastBase(0.9, 'down', true)).toBeGreaterThan(reachPastBase(0.9, 'down') + 0.08);
    expect(reachPastBase(0.25, 'down', true)).toBeGreaterThan(0);
    expect(reachPastBase(1.75, 'forward', true)).toBeLessThan(0);
  });

  it('claw pointing forward and turned flat, to grip a level bar: as far as upright, at drawer height', () => {
    for (const h of [0.62, 0.75, 0.9]) expect(reachPastBase(h, 'flat'), `at ${h} m`).toBeGreaterThan(reachPastBase(h, 'forward') - 0.06);
    expect(reachPastBase(0.75, 'flat')).toBeGreaterThan(0.3);
  });

  it('answers for one point, one lift height and one lean', () => {
    const p = new THREE.Vector3(0.19, 1.0, -0.6);
    expect(reaches('R', p, 'forward', 0.25, 0)).toBe(true);
    expect(reaches('R', new THREE.Vector3(0.19, 1.0, -1.2), 'forward', 0.25, 0)).toBe(false);
    // 1.75 m is reached with the lift up, not with it down
    const high = new THREE.Vector3(0.19, 1.75, -0.5);
    expect(reaches('R', high, 'forward', 0.6, 0)).toBe(true);
    expect(reaches('R', high, 'forward', 0, 0)).toBe(false);
    // the left arm mirrors the right
    expect(reaches('L', new THREE.Vector3(-0.19, 1.0, -0.6), 'forward', 0.25, 0)).toBe(true);
  });

});
