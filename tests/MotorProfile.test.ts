import { describe, it, expect } from 'vitest';
import { stepAxis, type Axis } from '../src/robot/MotorProfile';

const lim = { vmax: 1.5, amax: 6 };
const dt = 1 / 120;

describe('motor profile', () => {
  it('never exceeds the speed or acceleration limit, even for a huge sudden target jump', () => {
    const a: Axis = { pos: 0, vel: 0 };
    let maxV = 0;
    let maxA = 0;
    for (let i = 0; i < 600; i++) {
      const v0 = a.vel;
      stepAxis(a, 3, lim, dt);
      maxV = Math.max(maxV, Math.abs(a.vel));
      maxA = Math.max(maxA, Math.abs(a.vel - v0) / dt);
    }
    expect(maxV).toBeLessThanOrEqual(lim.vmax + 1e-9);
    expect(maxA).toBeLessThanOrEqual(lim.amax + 1e-6);
    expect(a.pos).toBeCloseTo(3, 6);
    expect(a.vel).toBe(0);
  });

  it('arrives without overshooting', () => {
    const a: Axis = { pos: 0, vel: 0 };
    let max = 0;
    for (let i = 0; i < 400; i++) {
      stepAxis(a, 0.8, lim, dt);
      max = Math.max(max, a.pos);
    }
    expect(max).toBeLessThanOrEqual(0.8 + 1e-6);
  });

  it('a target that reverses mid-move is followed smoothly (decelerates first)', () => {
    const a: Axis = { pos: 0, vel: 0 };
    for (let i = 0; i < 60; i++) stepAxis(a, 2, lim, dt);
    const vBefore = a.vel;
    stepAxis(a, -2, lim, dt);
    expect(Math.abs(a.vel - vBefore)).toBeLessThanOrEqual(lim.amax * dt + 1e-9);
  });
});
