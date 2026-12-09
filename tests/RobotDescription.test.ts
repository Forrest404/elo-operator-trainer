import { describe, it, expect } from 'vitest';
import description from '../src/robot/elo/description.json';
// @ts-expect-error plain JS tool module
import { principal } from '../tools/cad/lib/meshprops.mjs';
// @ts-expect-error plain JS tool module
import { polyval } from '../tools/cad/lib/linkage.mjs';

type V3 = [number, number, number];
interface Link { name: string; parent: string | null; mass: number; com: V3; inertia: number[] }
interface Joint { name: string; type: string; parent: string; child: string; pos: V3; axis: V3; range: [number, number] | null; motor: string | null }
const d = description as unknown as {
  cad: { document: string; version: number; groundZ_mm: number };
  mass: number;
  links: Link[];
  joints: Joint[];
  couplings: { joint: string; driver: string; poly: number[] }[];
  wheels: { radius: number };
  motors: Record<string, { drive: string; volts: number; stall: number; rated: number | null; no_load: number; armature: number; friction: number; estimated: string[] }>;
  lift: { force: number; speed: number; armature: number; friction: number };
};
const link = (n: string) => d.links.find((l) => l.name === n)!;
const joint = (n: string) => d.joints.find((j) => j.name === n)!;

/** Joint positions and axes as the CAD lists them (mm; X forward, Y left, Z up). */
const CAD: Record<string, { p: V3; a: V3 }> = {
  L_j1: { p: [84.64, 130.65, 833.67], a: [0, -1, 0] },
  R_j1: { p: [84.64, -130.35, 833.67], a: [0, 1, 0] },
  L_j2: { p: [109.1, 190.4, 833.59], a: [1, 0, 0] },
  R_j2: { p: [60.0, -190.1, 833.65], a: [-1, 0, 0] },
  L_j3: { p: [84.22, 190.4, 684.25], a: [0, 0, 1] },
  R_j3: { p: [84.88, -190.1, 684.3], a: [0, 0, 1] },
  L_j4: { p: [84.01, 215.0, 590.25], a: [0, 1, 0] },
  R_j4: { p: [85.09, -214.6, 590.3], a: [0, -1, 0] },
  L_j5: { p: [83.39, 190.45, 481.77], a: [0, 0, -1] },
  R_j5: { p: [84.94, -190.05, 481.83], a: [0, 0, -1] },
  L_j6: { p: [83.31, 171.8, 416.32], a: [0, -1, 0] },
  R_j6: { p: [85.02, -171.4, 416.37], a: [0, 1, 0] },
  L_j7: { p: [66.39, 189.97, 355.75], a: [1, 0, 0] },
  R_j7: { p: [68.09, -190.58, 355.8], a: [1, 0, 0] },
  hip: { p: [84.5, 4.5, 633.08], a: [0, -1, 0] },
  pan: { p: [84.67, 0.15, 848.44], a: [0, 0, 1] },
  tilt: { p: [84.67, 50.4, 996.74], a: [0, -1, 0] },
  wheel_front: { p: [219.4, 0, 19.15], a: [1, 0, 0] },
  wheel_right: { p: [-109.7, -190.01, 19.15], a: [-0.5, -0.866, 0] },
  wheel_left: { p: [-109.7, 190.0, 19.15], a: [-0.5, 0.866, 0] },
};
const toTrainer = ([x, y, z]: V3): V3 => [-y / 1000, (z - d.cad.groundZ_mm) / 1000, -x / 1000];
const toTrainerDir = ([x, y, z]: V3): V3 => [-y, z, -x];
const dist = (a: V3, b: V3) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);

describe('the robot description generated from the CAD', () => {
  it('comes from version 53 of the master assembly', () => {
    expect(d.cad.document).toBe('master_assembly');
    expect(d.cad.version).toBe(53);
  });

  it('has every joint the CAD has, each on the CAD axis line (0.5 mm) and turning the CAD way', () => {
    for (const [name, cad] of Object.entries(CAD)) {
      const j = joint(name);
      expect(j, name).toBeDefined();
      // hinges sit exactly on the CAD point; a wheel sits further out along its axle, at its tread
      const p = toTrainer(cad.p);
      const w: V3 = [p[0] - j.pos[0], p[1] - j.pos[1], p[2] - j.pos[2]];
      const along = w[0] * j.axis[0] + w[1] * j.axis[1] + w[2] * j.axis[2];
      const off = Math.hypot(w[0] - along * j.axis[0], w[1] - along * j.axis[1], w[2] - along * j.axis[2]);
      expect(off, `${name} axis line`).toBeLessThan(0.0005);
      if (j.type !== 'ball') expect(dist(j.pos, p), `${name} position`).toBeLessThan(0.0005);
      const want = toTrainerDir(cad.a);
      const n = Math.hypot(...want);
      want.forEach((v, k) => expect(j.axis[k], `${name} axis`).toBeCloseTo(v / n, 2));
      expect(Math.hypot(...j.axis)).toBeCloseTo(1, 6);
    }
  });

  it('is one tree: every link but the base hangs from its parent by exactly one joint, parents first', () => {
    const seen = new Set<string>();
    for (const l of d.links) {
      if (l.parent === null) expect(l.name).toBe('base');
      else {
        expect(seen.has(l.parent), `${l.name} after ${l.parent}`).toBe(true);
        const js = d.joints.filter((j) => j.child === l.name);
        expect(js.length, l.name).toBe(1);
        expect(js[0].parent).toBe(l.parent);
      }
      seen.add(l.name);
    }
    expect(d.joints.length).toBe(d.links.length - 1);
  });

  it('gives every link a weight and a physically possible inertia', () => {
    for (const l of d.links) {
      expect(l.mass, l.name).toBeGreaterThan(0.001);
      const [a, b, c] = principal(l.inertia).moments as number[];
      expect(Math.min(a, b, c), l.name).toBeGreaterThan(0);
      expect(a + b, l.name).toBeGreaterThanOrEqual(c * 0.999);
      expect(b + c, l.name).toBeGreaterThanOrEqual(a * 0.999);
      expect(a + c, l.name).toBeGreaterThanOrEqual(b * 0.999);
    }
    const total = d.links.reduce((s, l) => s + l.mass, 0);
    expect(d.mass).toBeCloseTo(total, 6);
    // PLA shells, aluminium structure, real motor weights: tens of kilograms, not the old 58
    expect(total).toBeGreaterThan(12);
    expect(total).toBeLessThan(35);
  });

  it('the two arms match: same weights (3%), joint lines mirrored (2 mm)', () => {
    for (let n = 1; n <= 7; n++) {
      const L = link(`L_link${n}`), R = link(`R_link${n}`);
      expect(Math.abs(L.mass - R.mass) / R.mass, `link ${n} mass`).toBeLessThan(0.03);
      const jl = joint(`L_j${n}`), jr = joint(`R_j${n}`);
      // distance from the mirrored left joint point to the right joint's axis line
      const p: V3 = [-jl.pos[0] - jr.pos[0], jl.pos[1] - jr.pos[1], jl.pos[2] - jr.pos[2]];
      const along = p[0] * jr.axis[0] + p[1] * jr.axis[1] + p[2] * jr.axis[2];
      const off = Math.hypot(p[0] - along * jr.axis[0], p[1] - along * jr.axis[1], p[2] - along * jr.axis[2]);
      expect(off, `joint ${n}`).toBeLessThan(0.002);
    }
  });

  it('each arm link hangs below the one before it, with its centre of mass near its own joints', () => {
    for (const S of ['L', 'R']) {
      for (let n = 2; n <= 6; n++) {
        const l = link(`${S}_link${n}`);
        const top = joint(`${S}_j${n}`).pos, bottom = joint(`${S}_j${n + 1}`).pos;
        expect(l.com[1], `${S} link ${n}`).toBeLessThan(top[1] + 0.06);
        expect(l.com[1], `${S} link ${n}`).toBeGreaterThan(bottom[1] - 0.06);
      }
    }
  });

  it('stands on three wheels 120 degrees apart, their centres one radius above the floor', () => {
    // measured off the rollers of the rough wheels: 137 mm across
    expect(d.wheels.radius).toBeGreaterThan(0.066);
    expect(d.wheels.radius).toBeLessThan(0.071);
    const names = ['wheel_front', 'wheel_right', 'wheel_left'];
    for (const n of names) {
      const j = joint(n);
      expect(j.type).toBe('ball');
      expect(j.parent).toBe('base');
      expect(j.pos[1]).toBeCloseTo(d.wheels.radius, 3);
      // the tread is outboard of the 219 mm bearing the CAD joint sits on
      expect(Math.hypot(j.pos[0], j.pos[2])).toBeGreaterThan(0.2194);
      expect(Math.hypot(j.pos[0], j.pos[2])).toBeLessThan(0.3);
      expect(j.motor).toBe('SM8512BL');
    }
    expect(joint('wheel_front').pos[2]).toBeLessThan(-0.2); // ahead of the centre
    expect(joint('wheel_right').pos[0]).toBeGreaterThan(0.15);
    expect(joint('wheel_left').pos[0]).toBeLessThan(-0.15);
  });

  it('lifts on two stages of 300 mm each, straight up', () => {
    for (const n of ['lift_a', 'lift_b']) {
      const j = joint(n);
      expect(j.type).toBe('slide');
      expect(j.axis).toEqual([0, 1, 0]);
      expect(j.range).toEqual([0, 0.3]);
    }
    expect(d.couplings.find((c) => c.joint === 'lift_b')).toEqual({ joint: 'lift_b', driver: 'lift_a', poly: [0, 1] });
  });

  it('puts the right motor at every joint', () => {
    const want: Record<string, string> = { hip: 'DM-J8009P-2EC', pan: 'STS3215', tilt: 'STS3032', L_grip: 'STS3215', R_grip: 'STS3215' };
    ['GIM8108-8', 'SM-105BL', 'SM8512BL', 'SM-105BL', 'STS3250', 'STS3250', 'STS3250'].forEach((m, i) => {
      want[`L_j${i + 1}`] = m;
      want[`R_j${i + 1}`] = m;
    });
    for (const [n, m] of Object.entries(want)) expect(joint(n).motor, n).toBe(m);
  });

  it('carries the numbers of every motor it names: torque in N m, speed in rad/s, at the voltage it is run on', () => {
    for (const j of d.joints) if (j.motor) expect(d.motors[j.motor], j.motor).toBeDefined();
    expect(Object.keys(d.motors).sort()).toEqual(['DM-J8009P-2EC', 'GIM8108-8', 'SM-105BL', 'SM8512BL', 'STS3032', 'STS3215', 'STS3250']);
    const rpm = (v: number) => (v * 2 * Math.PI) / 60;
    expect(d.motors['STS3250']).toMatchObject({ drive: 'voltage', volts: 12, stall: 4.9, rated: 1.6 });
    expect(d.motors['STS3250'].no_load).toBeCloseTo(rpm(75), 3);
    expect(d.motors['SM-105BL']).toMatchObject({ drive: 'voltage', volts: 12, stall: 14.7 });
    expect(d.motors['STS3032']).toMatchObject({ drive: 'voltage', volts: 6, stall: 0.44 });
    expect(d.motors['DM-J8009P-2EC']).toMatchObject({ drive: 'current', volts: 24, stall: 40, rated: 20 });
    expect(d.motors['DM-J8009P-2EC'].no_load).toBeCloseTo(rpm(160), 3);
    expect(d.motors['GIM8108-8']).toMatchObject({ drive: 'current', volts: 12, stall: 22 });
    for (const [k, m] of Object.entries(d.motors)) {
      // what the gears add at the joint is never published: it is there, and marked as an estimate
      expect(m.armature, k).toBeGreaterThan(0);
      expect(m.friction, k).toBeGreaterThan(0);
      expect(m.estimated, k).toEqual(expect.arrayContaining(['armature_kgm2', 'friction_nm']));
    }
    expect(d.lift).toMatchObject({ force: 800, speed: 0.035 });
    expect(d.lift.armature).toBeGreaterThan(0);
    expect(d.lift.friction).toBeGreaterThan(0);
  });

  it('gives every motor-driven hinge a range that holds the CAD pose and stays within half a turn', () => {
    const D = Math.PI / 180;
    const names = ['hip', 'pan', 'tilt', ...['L', 'R'].flatMap((S) => [1, 2, 3, 4, 5, 6, 7].map((i) => `${S}_j${i}`))];
    for (const n of names) {
      const r = joint(n).range;
      expect(r, n).not.toBeNull();
      expect(r![0], n).toBeLessThanOrEqual(0);
      expect(r![1], n).toBeGreaterThanOrEqual(0);
      expect(r![0], n).toBeGreaterThanOrEqual(-Math.PI - 1e-4);
      expect(r![1], n).toBeLessThanOrEqual(Math.PI + 1e-4);
      expect(r![1] - r![0], n).toBeGreaterThan(60 * D); // no joint is boxed in by a stray screw
    }
    // the right shoulder: the CAD's own limit is 160 degrees each way; the sweep stops 2 degrees short
    for (const v of joint('R_j1').range!) expect(Math.abs(v) / D).toBeGreaterThan(155);
    for (const v of joint('R_j1').range!) expect(Math.abs(v) / D).toBeLessThanOrEqual(160);
    // the arm lifts out sideways well past level and hardly swings in past the shoulder
    expect(joint('R_j2').range![1] / D).toBeGreaterThan(100);
    expect(joint('R_j2').range![0] / D).toBeGreaterThan(-10);
    // the elbow bends past a right angle
    expect(joint('R_j4').range![1] / D).toBeGreaterThan(100);
    // the hip leans forward (negative about +x) further than it leans back
    expect(joint('hip').range![0] / D).toBeLessThan(-90);
    expect(joint('hip').range![1] / D).toBeGreaterThan(45);
  });

  it('gives the left arm the same travel as the right, mirrored', () => {
    // a joint whose two axes point the same way turns the opposite way for the mirrored motion
    for (let i = 1; i <= 7; i++) {
      const L = joint(`L_j${i}`);
      const R = joint(`R_j${i}`);
      const mirroredAxis = [-R.axis[0], R.axis[1], R.axis[2]];
      const sense = -Math.sign(L.axis[0] * mirroredAxis[0] + L.axis[1] * mirroredAxis[1] + L.axis[2] * mirroredAxis[2]);
      // joint 3 is the exception: both upper arms are the same module, with its stop tab on the same
      // side, so the right arm twists in as far as the left twists out
      const want = i === 3 || sense > 0 ? R.range! : [-R.range![1], -R.range![0]];
      // the arms are built from the same modules, not mirrored ones, so they differ by a few degrees
      expect(Math.abs(L.range![0] - want[0]), `j${i} low`).toBeLessThan(5 * (Math.PI / 180));
      expect(Math.abs(L.range![1] - want[1]), `j${i} high`).toBeLessThan(5 * (Math.PI / 180));
    }
  });

  it('ties each finger to its gripper motor through the cam, and keeps the pads parallel', () => {
    for (const S of ['L', 'R']) {
      const grip = joint(`${S}_grip`);
      expect(grip.range).not.toBeNull();
      for (const k of ['u', 'l']) {
        const rod = d.couplings.find((c) => c.joint === `${S}_rod_${k}`)!;
        expect(rod.driver).toBe(`${S}_grip`);
        expect(rod.poly[0]).toBeCloseTo(0, 9); // the CAD pose is zero for both
        // the finger keeps moving one way across the whole stroke of the motor
        const [lo, hi] = grip.range!;
        let last = polyval(rod.poly, lo);
        const sense = Math.sign(polyval(rod.poly, hi) - last);
        for (let i = 1; i <= 20; i++) {
          const v = polyval(rod.poly, lo + ((hi - lo) * i) / 20);
          expect(Math.sign(v - last), `${S} ${k} step ${i}`).toBe(sense);
          last = v;
        }
        const pad = d.couplings.find((c) => c.joint === `${S}_pad_${k}`)!;
        expect(pad).toEqual({ joint: `${S}_pad_${k}`, driver: `${S}_rod_${k}`, poly: [0, -1] });
      }
      // the two fingers move against each other
      const u = d.couplings.find((c) => c.joint === `${S}_rod_u`)!.poly[1];
      const l = d.couplings.find((c) => c.joint === `${S}_rod_l`)!.poly[1];
      expect(Math.sign(u)).toBe(-Math.sign(l));
    }
  });
});
