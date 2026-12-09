import { describe, it, expect } from 'vitest';
// @ts-expect-error plain JS tool module
import { makeFrame } from '../tools/cad/lib/frame.mjs';
// @ts-expect-error plain JS tool module
import { makeAssigner, fullName, fullPath } from '../tools/cad/lib/assign.mjs';
// @ts-expect-error plain JS tool module
import { printedVolume, weigh } from '../tools/cad/lib/mass.mjs';
// @ts-expect-error plain JS tool module
import { fourBar, polyfit, polyval } from '../tools/cad/lib/linkage.mjs';

describe('CAD frame (cm; X forward, Y left, Z up) to the trainer frame (m; X right, Y up, -Z forward)', () => {
  const frame = makeFrame(-5.7); // the floor is 57 mm under the CAD origin

  it('a point: left becomes -x, up stays up measured from the floor, forward becomes -z', () => {
    const p = frame.point([8.4, 21.5, 59.02]);
    expect(p[0]).toBeCloseTo(-0.215, 9);
    expect(p[1]).toBeCloseTo(0.6472, 9);
    expect(p[2]).toBeCloseTo(-0.084, 9);
  });

  it('a direction keeps its length and ignores the floor offset', () => {
    expect(frame.vector([0, 0, 1])).toEqual([-0, 1, -0]);
    expect(frame.vector([1, 0, 0])).toEqual([-0, 0, -1]);
    expect(frame.vector([0, 1, 0])).toEqual([-1, 0, -0]);
  });

  it('a placement matrix followed by the frame equals the frame applied to the placed point', () => {
    // quarter turn about Z then a shift, row-major
    const T = [0, -1, 0, 10, 1, 0, 0, 20, 0, 0, 1, 30, 0, 0, 0, 1];
    const M = frame.matrix(T);
    const local = [1, 2, 3];
    const world = [T[0] * 1 + T[1] * 2 + T[2] * 3 + T[3], T[4] * 1 + T[5] * 2 + T[6] * 3 + T[7], T[8] * 1 + T[9] * 2 + T[10] * 3 + T[11]];
    const want = frame.point(world).map((v: number) => v * 100); // the matrix stays in cm
    const got = [0, 1, 2].map((r) => M[4 * r] * local[0] + M[4 * r + 1] * local[1] + M[4 * r + 2] * local[2] + M[4 * r + 3]);
    got.forEach((v, k) => expect(v).toBeCloseTo(want[k], 9));
    // still a proper rotation: determinant +1
    const d =
      M[0] * (M[5] * M[10] - M[6] * M[9]) - M[1] * (M[4] * M[10] - M[6] * M[8]) + M[2] * (M[4] * M[9] - M[5] * M[8]);
    expect(d).toBeCloseTo(1, 12);
  });
});

describe('which link a CAD part belongs to', () => {
  const assign = makeAssigner([
    { name: 'base', parts: ['base:1'] },
    { name: 'wheel', parts: ['base:1+Wheel:1'] },
    { name: 'arm', parts: ['link 3:1'] },
  ]);

  it('the longest listed path wins', () => {
    expect(assign('base:1+plate:1')).toBe('base');
    expect(assign('base:1+Wheel:1+hub:2')).toBe('wheel');
    expect(assign('base:1+Wheel:1')).toBe('wheel');
  });

  it('a path only matches at a part boundary', () => {
    expect(assign('link 3:1+motor:1')).toBe('arm');
    expect(assign('link 3:10+motor:1')).toBeNull();
    expect(assign('base:12')).toBeNull();
  });
});

describe('a part named by how its name starts ("Gripper*:1"), so the rest of a CAD name need not be written down here', () => {
  const names = ['Gripper_v7_final:1', 'Gripper_v7_final:2', 'base:1', 'Grip tape:1'];

  it('stands for the one name that starts and ends that way', () => {
    expect(fullName('Gripper*:1', names)).toBe('Gripper_v7_final:1');
    expect(fullName('Gripper*:2', names)).toBe('Gripper_v7_final:2');
    expect(fullName('Gripper*', ['Gripper_v7_final', 'Gripper_v7_final', 'base'])).toBe('Gripper_v7_final');
  });

  it('a name with no star is itself, whether or not the CAD has it', () => {
    expect(fullName('base:1', names)).toBe('base:1');
    expect(fullName('lid:1', names)).toBe('lid:1');
  });

  it('refuses a start that fits no name, or more than one', () => {
    expect(() => fullName('Wheel*:1', names)).toThrow(/Wheel\*:1.*0/);
    expect(() => fullName('Grip*:1', names)).toThrow(/Grip\*:1.*2/);
  });

  it('in a path, only the outermost part may be named that way', () => {
    expect(fullPath('Gripper*:2+Cam:1+screw:3', names)).toBe('Gripper_v7_final:2+Cam:1+screw:3');
    expect(fullPath('base:1+Gripper*:1', names)).toBe('base:1+Gripper*:1');
  });
});

describe('weighing parts', () => {
  const materials = {
    densities_g_cm3: { aluminium: 2.7, steel: 7.85, pla: 1.24, plastic: 1.15 },
    print: { wall_mm: 1.2, infill: 0.2, material: 'pla' },
    appearances: { Grey: 'print', Metal: 'aluminium' },
    fallback: 'plastic',
    parts: [
      { match: 'servo', motor: 'S1' },
      { match: 'column', mass_kg: 2 },
      { match: 'hub', material: 'print' },
    ],
  };
  const motors = { motors: { S1: { mass_kg: 0.2 } } };

  it('a thin printed shell is all wall; a chunky print is walls plus infill', () => {
    expect(printedVolume(10, 200, 1.2, 0.2)).toBe(10); // 200 cm2 of 1.2 mm wall would be 24 cm3 > 10
    expect(printedVolume(400, 600, 1.2, 0.2)).toBeCloseTo(72 + 0.2 * 328, 9);
  });

  it('metal by volume, prints by the print rule, unknown colours by the fallback and reported', () => {
    const r = weigh(
      [
        { path: 'a:1', appearance: 'Metal', volume: 100, area: 50 },
        { path: 'b:1', appearance: 'Grey', volume: 400, area: 600 },
        { path: 'c:1', appearance: 'Chrome', volume: 10, area: 5 },
      ],
      materials,
      motors,
    );
    expect(r.masses[0]).toBeCloseTo(0.27, 9);
    expect(r.masses[1]).toBeCloseTo(1.24e-3 * (72 + 65.6), 9);
    expect(r.masses[2]).toBeCloseTo(0.0115, 9);
    expect(r.unknown).toEqual({ Chrome: 10 });
  });

  it("a bought-in part weighs what its maker says, shared between its bodies by volume, one share per copy", () => {
    const r = weigh(
      [
        { path: 'arm:1+servo-x:1+case:1', appearance: 'Metal', volume: 30, area: 1 },
        { path: 'arm:1+servo-x:1+gear:1', appearance: 'Metal', volume: 10, area: 1 },
        { path: 'arm:2+servo-x:1+case:1', appearance: 'Metal', volume: 30, area: 1 },
        { path: 'lift:1+column:1', appearance: 'Grey', volume: 5, area: 1 },
      ],
      materials,
      motors,
    );
    expect(r.masses[0]).toBeCloseTo(0.15, 9);
    expect(r.masses[1]).toBeCloseTo(0.05, 9);
    expect(r.masses[2]).toBeCloseTo(0.2, 9);
    expect(r.masses[3]).toBeCloseTo(2, 9);
  });

  it('a part can be told its material whatever colour it is drawn in', () => {
    const r = weigh([{ path: 'w:1+hub:1', appearance: 'Metal', volume: 10, area: 200 }], materials, motors);
    expect(r.masses[0]).toBeCloseTo(0.0124, 9);
  });
});

describe('the gripper linkage', () => {
  it('a parallelogram turns the follower exactly as much as the crank', () => {
    const f = fourBar({ A: [0, 0], B: [0, 1], C: [3, 1], D: [3, 0] });
    for (const a of [-0.8, -0.3, 0, 0.4, 1.0]) expect(f(a)).toBeCloseTo(a, 9);
  });

  it('keeps the coupler length at every angle, and says when it cannot reach', () => {
    const g = { A: [50.55, 0], B: [59.55, -6.33], C: [48.89, 24.53], D: [68.6, 32.5] };
    const f = fourBar(g);
    const L = Math.hypot(g.C[0] - g.B[0], g.C[1] - g.B[1]);
    for (const a of [-0.6, -0.2, 0.3, 0.7]) {
      const b = f(a);
      expect(Number.isFinite(b)).toBe(true);
      const rot = (p: number[], o: number[], t: number) => [
        o[0] + Math.cos(t) * (p[0] - o[0]) - Math.sin(t) * (p[1] - o[1]),
        o[1] + Math.sin(t) * (p[0] - o[0]) + Math.cos(t) * (p[1] - o[1]),
      ];
      const B = rot(g.B, g.A, a), C = rot(g.C, g.D, b);
      expect(Math.hypot(C[0] - B[0], C[1] - B[1])).toBeCloseTo(L, 9);
    }
    expect(f(0)).toBeCloseTo(0, 12);
    // a long crank swings its pin to 7 from the follower's pivot; a 9.49 rod on a 1 arm needs 8.49
    const stuck = fourBar({ A: [0, 0], B: [0, 10], C: [3, 1], D: [3, 0] });
    expect(Number.isNaN(stuck(-Math.PI / 2))).toBe(true);
  });

  it('fits a polynomial through samples and evaluates it', () => {
    const xs = [-1, -0.5, 0, 0.5, 1, 1.5, 2];
    const want = [0.1, -1.2, 0.3, 0.05, -0.02];
    const c = polyfit(xs, xs.map((x) => polyval(want, x)), 4);
    c.forEach((v: number, k: number) => expect(v).toBeCloseTo(want[k], 8));
  });
});
