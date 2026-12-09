import { describe, it, expect } from 'vitest';
// @ts-expect-error plain JS tool module
import { fitShape } from '../tools/cad/lib/shapes.mjs';

type V3 = [number, number, number];
/** Points on the surface of a box from lo to hi. */
function boxCloud(lo: V3, hi: V3, n = 9): V3[] {
  const out: V3[] = [];
  for (let i = 0; i <= n; i++)
    for (let j = 0; j <= n; j++)
      for (let k = 0; k <= n; k++) {
        if (i % n && j % n && k % n) continue;
        out.push([lo[0] + ((hi[0] - lo[0]) * i) / n, lo[1] + ((hi[1] - lo[1]) * j) / n, lo[2] + ((hi[2] - lo[2]) * k) / n]);
      }
  return out;
}
/** Points on a cylinder about the y axis. */
function tubeCloud(r: number, y0: number, y1: number, cx = 0, cz = 0): V3[] {
  const out: V3[] = [];
  for (let i = 0; i < 48; i++) for (let k = 0; k <= 10; k++) out.push([cx + r * Math.cos((i * Math.PI) / 24), y0 + ((y1 - y0) * k) / 10, cz + r * Math.sin((i * Math.PI) / 24)]);
  return out;
}

describe('collision shapes fitted to CAD points', () => {
  it('a box takes the extent of the points', () => {
    const s = fitShape({ type: 'box' }, boxCloud([-0.1, 0.2, 0.3], [0.3, 0.4, 0.9]));
    expect(s.type).toBe('box');
    [0.1, 0.3, 0.6].forEach((v, k) => expect(s.pos[k]).toBeCloseTo(v, 9));
    expect(s.half[0]).toBeCloseTo(0.2, 9);
    expect(s.half[1]).toBeCloseTo(0.1, 9);
    expect(s.half[2]).toBeCloseTo(0.3, 9);
  });

  it('a cylinder about y runs the full height at the radius of the points', () => {
    const s = fitShape({ type: 'cylinder', axis: 'y' }, tubeCloud(0.27, 0.02, 0.15, 0.01, -0.02));
    expect(s.type).toBe('cylinder');
    expect(s.radius).toBeCloseTo(0.27, 3);
    expect(s.from[0]).toBeCloseTo(0.01, 3);
    expect(s.from[1]).toBeCloseTo(0.02, 9);
    expect(s.to[1]).toBeCloseTo(0.15, 9);
    expect(s.to[2]).toBeCloseTo(-0.02, 3);
  });

  it('a capsule stays inside the length of the points: its round ends stop where they do', () => {
    const s = fitShape({ type: 'capsule', axis: 'y' }, tubeCloud(0.04, -0.2, 0.0));
    expect(s.type).toBe('capsule');
    expect(s.radius).toBeCloseTo(0.04, 3);
    expect(Math.min(s.from[1], s.to[1]) - s.radius).toBeCloseTo(-0.2, 6);
    expect(Math.max(s.from[1], s.to[1]) + s.radius).toBeCloseTo(0.0, 6);
  });

  it('a capsule is as thick as the outer skin, however many points lie inside it or stick out in one place', () => {
    const cloud = tubeCloud(0.04, -0.2, 0.0);
    // a motor inside: many more points than the shell has, all near the middle
    for (let i = 0; i < 40000; i++) cloud.push([0.012 * Math.cos(i), -0.1 + 0.05 * Math.sin(i * 0.7), 0.012 * Math.sin(i)]);
    // one clip sticking out
    for (let i = 0; i < 20; i++) cloud.push([0.06, -0.1 + i * 0.0005, 0]);
    const s = fitShape({ type: 'capsule', axis: 'y' }, cloud);
    expect(s.radius).toBeGreaterThan(0.039);
    expect(s.radius).toBeLessThan(0.043);
  });

  it('a box can be turned about one axis to lie along a slanted part, and is then no bigger than the part', () => {
    // a bar 60 x 10 x 8 mm, 25 degrees off the y axis (turned about z), away from the origin
    const a = (25 * Math.PI) / 180;
    const at: V3 = [0.15, 0.3, -0.07];
    const cloud = boxCloud([-0.005, -0.03, -0.004], [0.005, 0.03, 0.004]).map(([x, y, z]): V3 => [at[0] + x * Math.cos(a) - y * Math.sin(a), at[1] + x * Math.sin(a) + y * Math.cos(a), at[2] + z]);
    const plain = fitShape({ type: 'box' }, cloud);
    const s = fitShape({ type: 'box', turn: 'z' }, cloud);
    expect(s.type).toBe('box');
    at.forEach((v, k) => expect(s.pos[k]).toBeCloseTo(v, 4));
    // the box's own axes: at right angles, the third along z
    const dot = (p: V3, q: V3) => p[0] * q[0] + p[1] * q[1] + p[2] * q[2];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) expect(dot(s.axes[i], s.axes[j])).toBeCloseTo(i === j ? 1 : 0, 9);
    expect(s.axes[2]).toEqual([0, 0, 1]);
    // as long, wide and thick as the bar
    const [short, long] = [s.half[0], s.half[1]].sort((p: number, q: number) => p - q);
    expect(long).toBeCloseTo(0.03, 4);
    expect(short).toBeCloseTo(0.005, 4);
    expect(s.half[2]).toBeCloseTo(0.004, 9);
    // every point is inside it
    for (const p of cloud) {
      const rel: V3 = [p[0] - s.pos[0], p[1] - s.pos[1], p[2] - s.pos[2]];
      for (let k = 0; k < 3; k++) expect(Math.abs(dot(rel, s.axes[k]))).toBeLessThanOrEqual(s.half[k] + 1e-9);
    }
    // the box with its sides along the frame's axes is far bigger across
    expect(plain.half[0]).toBeGreaterThan(0.017);
    expect(plain.axes).toBeUndefined();
  });

  it('a hull keeps a few of the outermost points and never invents one', () => {
    const cloud = boxCloud([-0.1, -0.1, -0.1], [0.1, 0.1, 0.1]);
    const s = fitShape({ type: 'hull', points: 24 }, cloud);
    expect(s.type).toBe('hull');
    expect(s.points.length).toBeGreaterThanOrEqual(8); // the corners at least
    expect(s.points.length).toBeLessThanOrEqual(24);
    const key = (p: V3) => p.map((v) => v.toFixed(6)).join(',');
    const have = new Set(cloud.map(key));
    for (const p of s.points) expect(have.has(key(p))).toBe(true);
    for (const corner of [[-0.1, -0.1, -0.1], [0.1, 0.1, 0.1], [0.1, -0.1, 0.1]] as V3[]) expect(s.points.map(key)).toContain(key(corner));
  });

  it('refuses a shape with nothing to fit', () => {
    expect(() => fitShape({ type: 'box' }, [])).toThrow(/no points/);
    expect(() => fitShape({ type: 'blob' }, boxCloud([0, 0, 0], [1, 1, 1]))).toThrow(/blob/);
  });
});
