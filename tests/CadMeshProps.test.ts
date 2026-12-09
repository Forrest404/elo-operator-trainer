import { describe, it, expect } from 'vitest';
// @ts-expect-error plain JS tool module
import { meshProps, placed, combine, boxMesh, principal } from '../tools/cad/lib/meshprops.mjs';

const close = (a: number[], b: number[], tol = 1e-9) => a.forEach((v, i) => expect(v).toBeCloseTo(b[i], -Math.log10(tol)));

/** A UV sphere, outward-facing triangles. */
function sphereMesh(r: number, n = 48) {
  const p: number[] = [];
  const idx: number[] = [];
  for (let i = 0; i <= n; i++) {
    const th = (Math.PI * i) / n;
    for (let j = 0; j < 2 * n; j++) {
      const ph = (Math.PI * j) / n;
      p.push(r * Math.sin(th) * Math.cos(ph), r * Math.sin(th) * Math.sin(ph), r * Math.cos(th));
    }
  }
  const at = (i: number, j: number) => i * 2 * n + (j % (2 * n));
  for (let i = 0; i < n; i++)
    for (let j = 0; j < 2 * n; j++) {
      idx.push(at(i, j), at(i + 1, j), at(i + 1, j + 1));
      idx.push(at(i, j), at(i + 1, j + 1), at(i, j + 1));
    }
  return { positions: p, indices: idx };
}

describe('mass properties of a closed triangle mesh', () => {
  it('a 2 x 1 x 0.5 box away from the origin: volume, centre and inertia about its centre', () => {
    const { positions, indices } = boxMesh([3, -1, 2], [5, 0, 2.5]);
    const m = meshProps(positions, indices);
    expect(m.volume).toBeCloseTo(1, 12);
    close(m.com, [4, -0.5, 2.25]);
    // unit density: I = V/12 * (b^2 + c^2) per axis; no products for an axis-aligned box
    close(m.inertia, [(1 / 12) * (1 + 0.25), (1 / 12) * (4 + 0.25), (1 / 12) * (4 + 1), 0, 0, 0]);
  });

  it('a sphere: volume and inertia within the faceting error', () => {
    const { positions, indices } = sphereMesh(0.1);
    const m = meshProps(positions, indices);
    const V = (4 / 3) * Math.PI * 1e-3;
    expect(m.volume / V).toBeGreaterThan(0.995);
    expect(m.volume / V).toBeLessThan(1);
    const I = 0.4 * V * 0.01;
    for (let k = 0; k < 3; k++) expect(m.inertia[k] / I).toBeCloseTo(1, 1);
  });

  it('an inside-out mesh has negative volume (so a bad mesh is caught, not silently used)', () => {
    const { positions, indices } = boxMesh([0, 0, 0], [1, 1, 1]);
    const flipped: number[] = [];
    for (let i = 0; i < indices.length; i += 3) flipped.push(indices[i], indices[i + 2], indices[i + 1]);
    expect(meshProps(positions, flipped).volume).toBeCloseTo(-1, 12);
  });
});

describe('placing and combining bodies', () => {
  it('a body turned a quarter turn about Z and moved: its inertia axes turn with it', () => {
    const { positions, indices } = boxMesh([-1, -0.5, -0.25], [1, 0.5, 0.25]);
    const m = meshProps(positions, indices);
    // row-major 4x4: x -> y, y -> -x, then translate by (10, 20, 30)
    const T = [0, -1, 0, 10, 1, 0, 0, 20, 0, 0, 1, 30, 0, 0, 0, 1];
    const b = placed(m, T, 2); // mass 2
    expect(b.mass).toBe(2);
    close(b.com, [10, 20, 30]);
    // the long axis now lies along Y, so Iyy is the small one
    close(b.inertia, [(2 / 12) * (4 + 0.25), (2 / 12) * (1 + 0.25), (2 / 12) * (4 + 1), 0, 0, 0]);
  });

  it('two point-like masses 2 m apart combine to the textbook dumbbell', () => {
    const cube = meshProps(...(Object.values(boxMesh([-0.001, -0.001, -0.001], [0.001, 0.001, 0.001])) as [number[], number[]]));
    const I4 = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
    const a = placed(cube, [...I4.slice(0, 3), -1, ...I4.slice(4)], 3);
    const b = placed(cube, [...I4.slice(0, 3), 1, ...I4.slice(4)], 1);
    const c = combine([a, b]);
    expect(c.mass).toBe(4);
    close(c.com, [-0.5, 0, 0]);
    // about the combined centre: 3 * 0.5^2 + 1 * 1.5^2 = 3 about Y and Z, ~0 about X
    expect(c.inertia[0]).toBeLessThan(1e-5);
    expect(c.inertia[1]).toBeCloseTo(3, 4);
    expect(c.inertia[2]).toBeCloseTo(3, 4);
  });

  it('principal moments of a combined body are positive and obey the triangle rule', () => {
    const a = placed(meshProps(...(Object.values(boxMesh([0, 0, 0], [0.3, 0.1, 0.05])) as [number[], number[]])), [0.8, -0.6, 0, 0.1, 0.6, 0.8, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1], 1.5);
    const b = placed(meshProps(...(Object.values(boxMesh([0, 0, 0], [0.1, 0.1, 0.4])) as [number[], number[]])), [1, 0, 0, 0, 0, 1, 0, 0.2, 0, 0, 1, 0, 0, 0, 0, 1], 0.5);
    const p = principal(combine([a, b]).inertia);
    const [x, y, z] = p.moments;
    expect(Math.min(x, y, z)).toBeGreaterThan(0);
    expect(x + y).toBeGreaterThan(z);
    expect(y + z).toBeGreaterThan(x);
    expect(x + z).toBeGreaterThan(y);
    // the axes form a right-handed orthonormal frame
    const [ex, ey, ez] = p.axes;
    const cross = [ex[1] * ey[2] - ex[2] * ey[1], ex[2] * ey[0] - ex[0] * ey[2], ex[0] * ey[1] - ex[1] * ey[0]];
    close(cross, ez, 1e-9);
  });
});
