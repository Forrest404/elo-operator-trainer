import { describe, it, expect } from 'vitest';
// @ts-expect-error plain JS tool module
import { fitBox, fitCapsule, fitCylinder, supportPoints, fitCircleRadius } from '../tools/cad/lib/fit.mjs';

/** Points on the surface of a capsule along `axis` (0/1/2), radius r, half-length h, centred at c. */
function capsuleCloud(axis: number, r: number, h: number, c: number[]) {
  const pts: number[][] = [];
  for (let i = 0; i < 4000; i++) {
    // two unrelated low-discrepancy sequences, so position along the axis and angle around it
    // are independent (the golden ratio and the golden angle are the same sequence)
    const u = ((i * 0.7548776662466927) % 1) * 2 - 1; // along the axis, -1..1
    const a = ((i * 0.5698402909980532) % 1) * 2 * Math.PI;
    const s = u * (h + r);
    let rad = r;
    let ax = s;
    if (Math.abs(s) > h) {
      const d = Math.abs(s) - h; // into the cap
      rad = Math.sqrt(Math.max(0, r * r - d * d));
      ax = Math.sign(s) * (h + d);
    }
    const p = [0, 0, 0];
    p[axis] = ax;
    p[(axis + 1) % 3] = rad * Math.cos(a);
    p[(axis + 2) % 3] = rad * Math.sin(a);
    pts.push(p.map((v, k) => v + c[k]));
  }
  return pts;
}

describe('fitting simple shapes to a cloud of CAD vertices', () => {
  it('a box cloud gives back its centre and half sizes', () => {
    const pts: number[][] = [];
    for (let i = 0; i < 500; i++) pts.push([1 + ((i * 7) % 11) / 10, -2 + ((i * 3) % 5) / 4, ((i * 13) % 17) / 16]);
    const b = fitBox(pts);
    expect(b.center[0]).toBeCloseTo(1.5, 9);
    expect(b.center[1]).toBeCloseTo(-1.5, 9);
    expect(b.center[2]).toBeCloseTo(0.5, 9);
    expect(b.half).toEqual([0.5, 0.5, 0.5]);
  });

  it('a capsule cloud along Y gives back its axis, radius, half-length and centre', () => {
    const c = fitCapsule(capsuleCloud(1, 0.03, 0.1, [0.2, -0.5, 0.1]));
    expect(c.axis).toBe(1);
    expect(c.radius).toBeCloseTo(0.03, 3);
    expect(c.halfLength).toBeCloseTo(0.1, 2);
    expect(c.center[0]).toBeCloseTo(0.2, 3);
    expect(c.center[1]).toBeCloseTo(-0.5, 2);
    expect(c.center[2]).toBeCloseTo(0.1, 3);
  });

  it('a few stray points (a cable clip) do not fatten the capsule', () => {
    const pts = capsuleCloud(2, 0.03, 0.1, [0, 0, 0]);
    for (let i = 0; i < 20; i++) pts.push([0.08, 0, 0.01 * i]);
    expect(fitCapsule(pts).radius).toBeLessThan(0.035);
  });

  it('a disc cloud gives a cylinder about the asked axis', () => {
    const pts: number[][] = [];
    for (let i = 0; i < 3000; i++) {
      const a = i * 2.399963229728653;
      pts.push([0.27 * Math.cos(a) + 1, 0.27 * Math.sin(a) - 1, -0.05 + 0.15 * ((i * 0.618) % 1)]);
    }
    const c = fitCylinder(pts, 2);
    expect(c.radius).toBeCloseTo(0.27, 3);
    expect(c.center[0]).toBeCloseTo(1, 2);
    expect(c.center[1]).toBeCloseTo(-1, 2);
    expect(c.halfLength).toBeCloseTo(0.075, 2);
    expect(c.center[2]).toBeCloseTo(0.025, 2);
  });

  it('support points are few, come from the cloud, and reach every extreme', () => {
    const pts: number[][] = [];
    for (let i = 0; i < 5000; i++) pts.push([Math.sin(i) * 0.1, Math.cos(i * 1.3) * 0.2, Math.sin(i * 0.7) * 0.3]);
    const s = supportPoints(pts, 32);
    expect(s.length).toBeLessThanOrEqual(32);
    expect(s.length).toBeGreaterThan(8);
    for (const p of s) expect(pts).toContain(p);
    for (let k = 0; k < 3; k++) {
      const hi = Math.max(...pts.map((p) => p[k]));
      expect(Math.max(...s.map((p: number[]) => p[k]))).toBeGreaterThan(hi * 0.9);
    }
  });

  it('the radius of a wheel is the farthest its tread gets from the axle', () => {
    const pts: number[][] = [];
    // axle along (1, 0, 0) through (0, 0.5, 0.2); tread at 0.076
    for (let i = 0; i < 2000; i++) {
      const a = i * 0.37;
      const r = 0.03 + 0.046 * ((i * 0.618) % 1);
      pts.push([0.02 * Math.sin(i), 0.5 + r * Math.cos(a), 0.2 + r * Math.sin(a)]);
    }
    pts.push([0, 0.5 + 0.076, 0.2]);
    expect(fitCircleRadius(pts, [0, 0.5, 0.2], [1, 0, 0])).toBeCloseTo(0.076, 6);
  });
});
