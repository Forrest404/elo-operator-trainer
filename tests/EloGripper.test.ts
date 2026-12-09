import { describe, it, expect, afterEach } from 'vitest';
import { HAPTICS, SERVO } from '../src/config';
import type { MjWorld } from '../src/physics/mujoco/MjWorld';
import { ELO, SIDES, joint } from '../src/robot/elo/model';
import { GRIPPERS, squeezeOf } from '../src/robot/elo/gripper';
import { motorOf, motorSlots, peakTorque } from '../src/robot/elo/motors';
import { box, eloWorld, geomName, run } from './helpers/eloWorld';

const worlds: MjWorld[] = [];
afterEach(() => {
  while (worlds.length) worlds.pop()!.dispose();
});

const polyval = (c: number[], x: number) => c.reduceRight((acc, k) => acc * x + k, 0);

describe('the gripper: one motor turns a cam that swings both fingers', () => {
  it('opens to 79 mm, stands at 67.5 mm in the CAD pose, and shuts until the pads meet', () => {
    for (const S of SIDES) {
      const g = GRIPPERS[S];
      const [lo, hi] = joint(`${S}_grip`).range!;
      expect([g.open, g.closed]).toEqual([lo, hi]);
      expect(g.gap(0)).toBeCloseTo(ELO.arms[S].opening.cad, 6);
      expect(g.gap(g.open)).toBeCloseTo(ELO.arms[S].opening.max, 4);
      expect(g.widest).toBeCloseTo(ELO.arms[S].opening.max, 4);
      expect(Math.abs(g.gap(g.closed))).toBeLessThan(0.0006);
    }
  });

  it('closes steadily all the way: more cam is always less gap', () => {
    const g = GRIPPERS.R;
    let last = g.gap(g.open);
    for (let i = 1; i <= 50; i++) {
      const gap = g.gap(g.open + ((g.closed - g.open) * i) / 50);
      expect(gap).toBeLessThan(last);
      last = gap;
    }
  });

  it('works the fingers out from the linkage itself: the curve the physics ties them with is within a degree and a half of it', () => {
    for (const S of SIDES) {
      const g = GRIPPERS[S];
      for (const k of ['u', 'l'] as const) {
        const tie = ELO.couplings.find((c) => c.joint === `${S}_rod_${k}`)!;
        for (let i = 0; i <= 40; i++) {
          const cam = g.open + ((g.closed - g.open) * i) / 40;
          expect(Math.abs(g.finger(k, cam) - polyval(tie.poly, cam)), `${S} ${k} at ${cam}`).toBeLessThan(0.026);
        }
        const [lo, hi] = joint(`${S}_rod_${k}`).range!;
        const ends = [g.finger(k, g.open), g.finger(k, g.closed)].sort((a, b) => a - b);
        expect(ends[0]).toBeCloseTo(lo, 3);
        expect(ends[1]).toBeCloseTo(hi, 3);
      }
      // the two fingers swing against each other
      expect(Math.sign(g.finger('u', 0.3))).toBe(-Math.sign(g.finger('l', 0.3)));
    }
  });

  it('gives the same gap from the finger angles as from the cam that set them', () => {
    const g = GRIPPERS.L;
    for (const cam of [g.open, -0.3, 0, 0.5, 1.2, g.closed]) expect(g.gapOfFingers(g.finger('u', cam), g.finger('l', cam))).toBeCloseTo(g.gap(cam), 9);
  });

  it('finds the cam angle for a gap, and the trigger sets the gap evenly: half pressed is half open', () => {
    const g = GRIPPERS.R;
    for (const gap of [0, 0.01, 0.04, 0.0675, g.widest]) expect(g.gap(g.camForGap(gap))).toBeCloseTo(gap, 6);
    expect(g.camFor(0)).toBeCloseTo(g.open, 6);
    expect(g.gap(g.camFor(1))).toBeCloseTo(0, 6);
    expect(g.camFor(1)).toBeLessThanOrEqual(g.closed);
    expect(g.gap(g.camFor(0.5))).toBeCloseTo(g.widest / 2, 6);
    expect(g.gap(g.camFor(0.25))).toBeCloseTo(g.widest * 0.75, 6);
    // out of range presses are held to the ends
    expect(g.camFor(-1)).toBeCloseTo(g.open, 6);
    expect(g.camFor(2)).toBeCloseTo(g.camFor(1), 9);
  });

  it('the grip is held to half the motor\'s peak torque, which is 35 to 50 N at the pads', () => {
    for (const S of SIDES) {
      const name = `${S}_grip`;
      expect(peakTorque(name)).toBeCloseTo(motorOf(name).stall * SERVO.gripTorqueShare, 9);
      expect(peakTorque(`${S}_j5`)).toBe(motorOf(`${S}_j5`).stall);
      const g = GRIPPERS[S];
      // on a can 65 mm wide
      const force = g.forceAt(g.camForGap(0.065), peakTorque(name));
      expect(force).toBeGreaterThan(30);
      expect(force).toBeLessThan(70);
    }
  });
});

describe('the gripper in the physics', () => {
  const q = (w: MjWorld, name: string) => w.qpos[w.jointQposAdr(w.jointId(name))];
  /** the distance between the two pads' gripping faces, measured on the shapes themselves */
  const padGap = (w: MjWorld, S: string) =>
    w.mj.mj_geomDistance(w.model, w.data, w.geomId(`rg_${S}_pad_u_0`), w.geomId(`rg_${S}_pad_l_0`), 1, null) as number;

  it('the fingers follow the cam as the linkage says, and the pads stay square to each other', async () => {
    const w = await eloWorld();
    worlds.push(w);
    for (const S of SIDES) {
      const g = GRIPPERS[S];
      const slot = motorSlots(w, `${S}_grip`).adr;
      for (const cam of [g.open, 0, 0.8, 1.5]) {
        w.ctrl[slot] = cam;
        run(w, 1.2);
        const at = q(w, `${S}_grip`);
        expect(Math.abs(at - cam), `${S} cam ${cam}`).toBeLessThan(0.02);
        const u = q(w, `${S}_rod_u`);
        const l = q(w, `${S}_rod_l`);
        // the opening the fingers give is the one the cam should give (the tie is a fitted curve: 2 mm)
        expect(Math.abs(g.gapOfFingers(u, l) - g.gap(at)), `${S} cam ${cam}`).toBeLessThan(0.002);
        // ...and it is the opening between the pad shapes themselves
        expect(Math.abs(padGap(w, S) - g.gapOfFingers(u, l)), `${S} cam ${cam} shapes`).toBeLessThan(0.0006);
        // each pad turns back by as much as its finger has swung
        expect(Math.abs(q(w, `${S}_pad_u`) + u), `${S} cam ${cam} pad u`).toBeLessThan(0.02);
        expect(Math.abs(q(w, `${S}_pad_l`) + l), `${S} cam ${cam} pad l`).toBeLessThan(0.02);
      }
    }
  });

  it('shuts from wide open in well under a second', async () => {
    const w = await eloWorld();
    worlds.push(w);
    const g = GRIPPERS.R;
    const slot = motorSlots(w, 'R_grip').adr;
    w.ctrl[slot] = g.open;
    run(w, 1);
    expect(padGap(w, 'R')).toBeGreaterThan(0.078);
    w.ctrl[slot] = g.camFor(1);
    let shutAt = -1;
    run(w, 1.5, (t) => {
      if (shutAt < 0 && padGap(w, 'R') < 0.001) shutAt = t;
    });
    expect(shutAt).toBeGreaterThan(0.4);
    expect(shutAt).toBeLessThan(0.9);
    // shut on nothing, the pads rest on each other without sinking in
    expect(padGap(w, 'R')).toBeGreaterThan(-0.0015);
  });

  it('closing on a block it stops on it and presses with what its torque limit gives through the cam', async () => {
    // a block 40 mm wide between the right gripper's pads, with the arm hanging in the CAD pose
    const pads = ELO.arms.R.pads;
    const mid = [(pads.u.pos[0] + pads.l.pos[0]) / 2, (pads.u.pos[1] + pads.l.pos[1]) / 2 - 0.004, (pads.u.pos[2] + pads.l.pos[2]) / 2] as [number, number, number];
    const w = await eloWorld({ statics: [box('block', [0.02, 0.012, 0.02], mid)] });
    worlds.push(w);
    const g = GRIPPERS.R;
    const slot = motorSlots(w, 'R_grip');
    w.ctrl[slot.adr] = g.camFor(1);
    run(w, 1.5);
    // (the rubber pads give a little: under a millimetre each at this force)
    expect(padGap(w, 'R')).toBeGreaterThan(0.038);
    expect(padGap(w, 'R')).toBeLessThan(0.0405);
    // the motor is at its limit...
    expect(w.actuatorForce[slot.id]).toBeCloseTo(peakTorque('R_grip'), 2);
    // ...and each pad presses the block with the force that gives
    const press: Record<string, number> = { u: 0, l: 0 };
    let n = 0;
    run(w, 0.2, () => {
      const cs = w.contacts();
      for (let i = 0; i < cs.length; i++) {
        const names = [geomName(w, cs[i].geom1), geomName(w, cs[i].geom2)];
        if (!names.some((x) => x.endsWith('block'))) continue;
        for (const k of ['u', 'l']) if (names.includes(`rg_R_pad_${k}_0`)) press[k] += Math.max(0, w.contactNormalForce(i));
      }
      n++;
    });
    const expected = g.forceAt(q(w, 'R_grip'), peakTorque('R_grip'));
    expect(expected).toBeGreaterThan(30);
    for (const k of ['u', 'l']) {
      expect(press[k] / n / expected, `pad ${k}`).toBeGreaterThan(0.7);
      expect(press[k] / n / expected, `pad ${k}`).toBeLessThan(1.1);
    }
    // the claw reads as fully squeezed, and as not squeezing once it lets go
    const now = g.gapOfFingers(q(w, 'R_rod_u'), q(w, 'R_rod_l'));
    expect(squeezeOf(now, g.gap(g.camFor(1)))).toBeCloseTo(1, 1);
    w.ctrl[slot.adr] = g.camFor(0.2);
    run(w, 1);
    expect(squeezeOf(g.gapOfFingers(q(w, 'R_rod_u'), q(w, 'R_rod_l')), g.gap(g.camFor(0.2)))).toBe(0);
  });
});

describe('how far into a grip the claw is, for the trigger motor', () => {
  const T = HAPTICS.touch;
  it('is nothing while the fingers are where the trigger wants them, or only trailing it as they move', () => {
    expect(squeezeOf(0.05, 0.05)).toBe(0);
    expect(squeezeOf(0.05, 0.05 - 1.5 * T)).toBe(0);
    // shut on nothing: the pads have met, which is where the trigger wants them
    expect(squeezeOf(0, 0)).toBe(0);
  });

  it('starts at first touch and reaches 1 at a full press, whatever the size of the thing held', () => {
    for (const held of [0.065, 0.03, 0.012]) {
      expect(squeezeOf(held, held - 2 * T), `${held} first touch`).toBeCloseTo(0, 6);
      expect(squeezeOf(held, 0), `${held} full press`).toBeCloseTo(1, 6);
      const half = squeezeOf(held, (held - 2 * T) / 2);
      expect(half, `${held} halfway`).toBeGreaterThan(0.4);
      expect(half, `${held} halfway`).toBeLessThan(0.6);
    }
  });

  it('on a very thin thing it still rises over a few millimetres of trigger instead of jumping to full', () => {
    expect(squeezeOf(0.004, 0)).toBeLessThan(1);
    expect(squeezeOf(0.004, 0)).toBeGreaterThan(0);
  });
});
