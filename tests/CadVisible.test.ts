import { describe, it, expect } from 'vitest';
// @ts-expect-error plain JS tool module
import { sphereDirections, visibleTriangles } from '../tools/cad/lib/visible.mjs';

/** A box as 12 triangles facing outwards. `skip` leaves faces out: '+y' is the top. */
function boxMesh(lo: number[], hi: number[], skip: string[] = []) {
  const P = (x: number, y: number, z: number) => [x ? hi[0] : lo[0], y ? hi[1] : lo[1], z ? hi[2] : lo[2]];
  const faces: Record<string, number[][]> = {
    '-x': [P(0, 0, 0), P(0, 0, 1), P(0, 1, 1), P(0, 1, 0)],
    '+x': [P(1, 0, 0), P(1, 1, 0), P(1, 1, 1), P(1, 0, 1)],
    '-y': [P(0, 0, 0), P(1, 0, 0), P(1, 0, 1), P(0, 0, 1)],
    '+y': [P(0, 1, 0), P(0, 1, 1), P(1, 1, 1), P(1, 1, 0)],
    '-z': [P(0, 0, 0), P(0, 1, 0), P(1, 1, 0), P(1, 0, 0)],
    '+z': [P(0, 0, 1), P(1, 0, 1), P(1, 1, 1), P(0, 1, 1)],
  };
  const positions: number[] = [];
  const indices: number[] = [];
  const names: string[] = [];
  for (const [name, q] of Object.entries(faces)) {
    if (skip.includes(name)) continue;
    const at = positions.length / 3;
    for (const p of q) positions.push(...p);
    indices.push(at, at + 1, at + 2, at, at + 2, at + 3);
    names.push(name, name);
  }
  return { positions, indices, names };
}

function join(...meshes: ReturnType<typeof boxMesh>[]) {
  const positions: number[] = [];
  const indices: number[] = [];
  const from: number[] = [];
  meshes.forEach((m, k) => {
    const at = positions.length / 3;
    positions.push(...m.positions);
    for (const i of m.indices) indices.push(at + i);
    for (let i = 0; i < m.indices.length / 3; i++) from.push(k);
  });
  return { positions: new Float32Array(positions), indices: new Uint32Array(indices), from };
}

describe('which triangles of a part can be seen from outside', () => {
  it('looks from directions spread evenly over the whole sphere', () => {
    const dirs = sphereDirections(96);
    expect(dirs.length).toBe(96);
    for (const d of dirs) expect(Math.hypot(d[0], d[1], d[2])).toBeCloseTo(1, 9);
    // every direction has one of them within 20 degrees
    for (const probe of [[1, 0, 0], [0, 1, 0], [0, 0, -1], [0.6, -0.5, 0.62], [-0.7, 0.7, 0.1]]) {
      const n = Math.hypot(probe[0], probe[1], probe[2]);
      const best = Math.max(...dirs.map((d: number[]) => (d[0] * probe[0] + d[1] * probe[1] + d[2] * probe[2]) / n));
      expect(best).toBeGreaterThan(Math.cos((20 * Math.PI) / 180));
    }
  });

  it('keeps the outside of a closed box and drops a box shut inside it', () => {
    const outer = boxMesh([0, 0, 0], [0.1, 0.06, 0.08]);
    const inner = boxMesh([0.03, 0.02, 0.02], [0.06, 0.04, 0.05]);
    const m = join(outer, inner);
    const seen = visibleTriangles(m);
    expect(Array.from(seen.slice(0, 12))).toEqual(new Array(12).fill(1));
    expect(Array.from(seen.slice(12))).toEqual(new Array(12).fill(0));
  });

  it('sees into a box with its lid off: the top of what is inside, not its underside', () => {
    const outer = boxMesh([0, 0, 0], [0.1, 0.06, 0.08], ['+y']);
    const inner = boxMesh([0.03, 0.005, 0.02], [0.06, 0.03, 0.05]);
    const m = join(outer, inner);
    const seen = visibleTriangles(m);
    const innerSeen = inner.names.filter((_, i) => seen[10 + i]);
    expect(innerSeen).toContain('+y');
    expect(innerSeen).toContain('+x');
    expect(innerSeen).not.toContain('-y');
  });

  it('sees both of two surfaces that lie on each other, such as lettering on a shell', () => {
    const outer = boxMesh([0, 0, 0], [0.1, 0.06, 0.08]);
    const label = boxMesh([0.02, 0.06, 0.02], [0.05, 0.06, 0.04], ['-x', '+x', '-y', '-z', '+z']);
    const m = join(outer, label);
    const seen = visibleTriangles(m);
    expect(Array.from(seen)).toEqual(new Array(14).fill(1));
    // the same every time, whichever is drawn first
    const other = join(label, outer);
    expect(Array.from(visibleTriangles(other))).toEqual(new Array(14).fill(1));
    // an exact copy of the lid, lying on the lid
    const copy = boxMesh([0, 0.06, 0], [0.1, 0.06, 0.08], ['-x', '+x', '-y', '-z', '+z']);
    expect(Array.from(visibleTriangles(join(outer, copy)))).toEqual(new Array(14).fill(1));
    // ...and one a hundredth of a millimetre under the lid (two drawings of one curved face differ
    // by about that), but not one a millimetre under it
    const under = (by: number) => boxMesh([0.01, 0.06 - by, 0.01], [0.09, 0.06 - by, 0.07], ['-x', '+x', '-y', '-z', '+z']);
    expect(Array.from(visibleTriangles(join(outer, under(0.00001))))).toEqual(new Array(14).fill(1));
    expect(Array.from(visibleTriangles(join(outer, under(0.001))).slice(12))).toEqual([0, 0]);
  });

  it('a solid is seen from its front only, a loose surface from both sides', () => {
    // one triangle facing up, inside a box with no bottom: seen from below only if it is a loose surface
    const outer = boxMesh([0, 0, 0], [0.1, 0.06, 0.08], ['-y']);
    const tri = { positions: [0.03, 0.03, 0.03, 0.03, 0.03, 0.05, 0.06, 0.03, 0.04], indices: [0, 1, 2], names: ['tri'] };
    const m = join(outer, tri);
    expect(visibleTriangles(m)[10]).toBe(0);
    const twoSided = new Uint8Array(11);
    twoSided[10] = 1;
    expect(visibleTriangles({ ...m, twoSided })[10]).toBe(1);
    // ...and from nowhere once the box is shut
    const shut = join(boxMesh([0, 0, 0], [0.1, 0.06, 0.08]), tri);
    const both = new Uint8Array(13);
    both[12] = 1;
    expect(visibleTriangles({ ...shut, twoSided: both })[12]).toBe(0);
  });

  it('keeps slivers too thin to cover a pixel when they lie on the outside', () => {
    const outer = boxMesh([0, 0, 0], [0.1, 0.06, 0.08]);
    // a sliver 0.1 mm wide just above the lid, and the same one deep inside
    const sliver = (y: number) => ({ positions: [0.02, y, 0.02, 0.02, y, 0.0201, 0.08, y, 0.02], indices: [0, 1, 2], names: ['s'] });
    const m = join(outer, sliver(0.0601), sliver(0.03));
    const seen = visibleTriangles(m);
    expect(seen[12]).toBe(1);
    expect(seen[13]).toBe(0);
  });
});
