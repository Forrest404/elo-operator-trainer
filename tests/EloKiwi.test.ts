import { describe, it, expect, afterEach } from 'vitest';
import type { MjWorld } from '../src/physics/mujoco/MjWorld';
import { BASE } from '../src/config';
import { ELO, WHEELS, bodyName } from '../src/robot/elo/model';
import { motorOf } from '../src/robot/elo/motors';
import { KiwiDrive, TOP, WHEEL_TOP, limitTwist, twistOf, wheelSpeeds, type Twist } from '../src/robot/elo/kiwi';
import { basePose, box, eloWorld, geomName, run } from './helpers/eloWorld';

const worlds: MjWorld[] = [];
afterEach(() => {
  while (worlds.length) worlds.pop()!.dispose();
});
async function driven(o: Parameters<typeof eloWorld>[0] = {}) {
  const w = await eloWorld(o);
  worlds.push(w);
  const kiwi = new KiwiDrive(w);
  return { w, kiwi };
}
/** keep asking for a motion for a while (null: whatever was asked last) */
const NOW = null;
let asked: Twist = { forward: 0, right: 0, turn: 0 };
function go(w: MjWorld, kiwi: KiwiDrive, t: Twist | null, seconds: number, each?: () => void) {
  if (t) asked = t;
  run(w, seconds, () => {
    kiwi.drive(asked, w.timestep);
    each?.();
  });
}
const R = ELO.wheels.radius;
const [FRONT, RIGHT, LEFT] = [0, 1, 2];
const D = Math.PI / 180;

describe('three omni wheels: what each wheel does for a given motion of the base', () => {
  it('names the wheels front, right, left', () => {
    expect([...WHEELS]).toEqual(['wheel_front', 'wheel_right', 'wheel_left']);
  });

  it('going straight ahead the front wheel does not turn; the two rear wheels turn opposite ways at the same speed', () => {
    const s = wheelSpeeds({ forward: 0.3, right: 0, turn: 0 });
    expect(s[FRONT]).toBeCloseTo(0, 6);
    expect(s[RIGHT]).toBeCloseTo(-s[LEFT], 6);
    // each rear wheel sits 30 degrees off the direction of travel
    expect(Math.abs(s[RIGHT])).toBeCloseTo((0.3 * Math.cos(30 * D)) / R, 2);
  });

  it('going sideways the front wheel does most of the work', () => {
    const s = wheelSpeeds({ forward: 0, right: 0.3, turn: 0 });
    expect(Math.abs(s[FRONT])).toBeCloseTo(0.3 / R, 2);
    expect(s[RIGHT]).toBeCloseTo(s[LEFT], 6);
    expect(s[RIGHT] / s[FRONT]).toBeCloseTo(-0.5, 2);
  });

  it('turning on the spot all three turn the same way at the same speed', () => {
    const s = wheelSpeeds({ forward: 0, right: 0, turn: 1 });
    expect(s[RIGHT]).toBeCloseTo(s[FRONT], 2);
    expect(s[LEFT]).toBeCloseTo(s[FRONT], 2);
    // the wheels are 246 mm from the centre
    expect(Math.abs(s[FRONT])).toBeCloseTo(0.246 / R, 1);
  });

  it('works back from wheel speeds to the motion of the base', () => {
    const t: Twist = { forward: 0.21, right: -0.13, turn: 0.7 };
    const back = twistOf(wheelSpeeds(t));
    expect(back.forward).toBeCloseTo(t.forward, 9);
    expect(back.right).toBeCloseTo(t.right, 9);
    expect(back.turn).toBeCloseTo(t.turn, 9);
  });

  it('knows how fast the base can go: what the wheel motors reach against their own gear friction, less a margin to steer with', () => {
    const m = motorOf('wheel_front');
    expect(WHEEL_TOP).toBeLessThan(m.no_load * (1 - m.friction / m.stall));
    expect(WHEEL_TOP).toBeGreaterThan(0.9 * m.no_load);
    expect(TOP.forward).toBeCloseTo((WHEEL_TOP * R) / Math.cos(30 * D), 3);
    expect(TOP.sideways).toBeCloseTo(WHEEL_TOP * R, 3);
    expect(TOP.turn).toBeCloseTo((WHEEL_TOP * R) / 0.246, 1);
    // about 0.46 m/s ahead, 0.40 sideways, 93 degrees a second
    expect(TOP.forward).toBeGreaterThan(0.44);
    expect(TOP.forward).toBeLessThan(0.5);
  });

  it('picks up speed gradually, so the robot is not jerked: no faster than the acceleration it is allowed', async () => {
    const { w, kiwi } = await driven();
    let last = 0;
    let most = 0;
    go(w, kiwi, { forward: 0.4, right: 0, turn: 0 }, 1, () => {
      const v = kiwi.asked().forward;
      most = Math.max(most, (v - last) / w.timestep);
      last = v;
    });
    expect(most).toBeLessThan(BASE.accel * 1.001);
    expect(most).toBeGreaterThan(BASE.accel * 0.99);
    expect(kiwi.asked().forward).toBeCloseTo(0.4, 6);
  });

  it('scales a command no wheel can keep up with, keeping its direction', () => {
    const ok: Twist = { forward: 0.2, right: 0.1, turn: 0.3 };
    expect(limitTwist(ok)).toEqual(ok);
    const tooFast = limitTwist({ forward: 2, right: 1, turn: 3 });
    expect(Math.max(...wheelSpeeds(tooFast).map(Math.abs))).toBeCloseTo(WHEEL_TOP, 6);
    expect(tooFast.right / tooFast.forward).toBeCloseTo(0.5, 9);
    expect(tooFast.turn / tooFast.forward).toBeCloseTo(1.5, 9);
    expect(limitTwist({ forward: 5, right: 0, turn: 0 }).forward).toBeCloseTo(TOP.forward, 6);
  });
});

describe('the base driving on its three wheels', () => {
  it('each wheel carries its motor: rotor inertia and gear friction about the axle only, free to roll across it', async () => {
    const { w } = await driven();
    for (const name of WHEELS) {
      const dof = w.jointDofAdr(w.jointId(name));
      const m = motorOf(name);
      expect(Array.from(w.model.dof_armature.slice(dof, dof + 3)), name).toEqual([m.armature, 0, 0]);
      expect(Array.from(w.model.dof_frictionloss.slice(dof, dof + 3)), name).toEqual([m.friction, 0, 0]);
    }
  });

  it('drives straight ahead at the speed asked for', async () => {
    const { w, kiwi } = await driven();
    go(w, kiwi, { forward: 0.3, right: 0, turn: 0 }, 3);
    const a = basePose(w);
    go(w, kiwi, NOW, 1);
    const b = basePose(w);
    expect(a.z - b.z).toBeGreaterThan(0.29);
    expect(a.z - b.z).toBeLessThan(0.305);
    expect(Math.abs(b.x)).toBeLessThan(0.01);
    expect(Math.abs(b.yaw)).toBeLessThan(1 * D);
    const t = kiwi.twist();
    expect(t.forward).toBeCloseTo(0.3, 1);
    expect(Math.abs(t.right)).toBeLessThan(0.01);
  });

  it('drives sideways at the speed asked for, without turning', async () => {
    const { w, kiwi } = await driven();
    go(w, kiwi, { forward: 0, right: 0.3, turn: 0 }, 3);
    const a = basePose(w);
    go(w, kiwi, NOW, 1);
    const b = basePose(w);
    expect(b.x - a.x).toBeGreaterThan(0.29);
    expect(b.x - a.x).toBeLessThan(0.305);
    expect(Math.abs(b.z)).toBeLessThan(0.01);
    expect(Math.abs(b.yaw)).toBeLessThan(1 * D);
  });

  it('turns on the spot at the rate asked for: positive is to the left', async () => {
    const { w, kiwi } = await driven();
    go(w, kiwi, { forward: 0, right: 0, turn: 1 }, 1);
    const a = basePose(w);
    go(w, kiwi, NOW, 1);
    const b = basePose(w);
    expect(b.yaw - a.yaw).toBeGreaterThan(0.95);
    expect(b.yaw - a.yaw).toBeLessThan(1.02);
    expect(Math.hypot(b.x, b.z)).toBeLessThan(0.01);
  });

  it('drives where it is facing, wherever that is', async () => {
    const { w, kiwi } = await driven({ pos: { x: 1, z: 2 }, yaw: Math.PI / 2 });
    // facing left (towards -x)
    go(w, kiwi, { forward: 0.3, right: 0, turn: 0 }, 3);
    const p = basePose(w);
    expect(p.x).toBeLessThan(1 - 0.8);
    expect(Math.abs(p.z - 2)).toBeLessThan(0.01);
    expect(p.yaw).toBeCloseTo(Math.PI / 2, 1);
  });

  it('flat out, tops out at its top speed and no faster', async () => {
    const { w, kiwi } = await driven();
    go(w, kiwi, { forward: 5, right: 0, turn: 0 }, 4);
    const a = basePose(w);
    go(w, kiwi, NOW, 1);
    const b = basePose(w);
    expect((a.z - b.z) / TOP.forward).toBeGreaterThan(0.97);
    expect((a.z - b.z) / TOP.forward).toBeLessThan(1.01);
    expect(Math.abs(b.x)).toBeLessThan(0.02);
  });

  it('stops within a hand-width when told to stop, and stays there', async () => {
    const { w, kiwi } = await driven();
    go(w, kiwi, { forward: 0.4, right: 0, turn: 0 }, 2);
    const a = basePose(w);
    go(w, kiwi, { forward: 0, right: 0, turn: 0 }, 1);
    const b = basePose(w);
    expect(a.z - b.z).toBeLessThan(0.1);
    go(w, kiwi, NOW, 2);
    const c = basePose(w);
    expect(Math.hypot(c.x - b.x, c.z - b.z)).toBeLessThan(0.002);
  });

  it('keeps count of how far each wheel has turned, and keeps each wheel upright on its axle as it rolls across', async () => {
    const { w, kiwi } = await driven();
    go(w, kiwi, { forward: 0, right: 0.3, turn: 0 }, 3);
    const p = basePose(w);
    expect(p.x).toBeGreaterThan(0.7);
    // the front wheel rolls the whole way, the rear wheels half as far the other way
    expect(Math.abs(kiwi.angle[FRONT])).toBeCloseTo(p.x / R, 0);
    expect(kiwi.angle[RIGHT] / kiwi.angle[FRONT]).toBeCloseTo(-0.5, 1);
    for (const name of WHEELS) {
      const adr = w.jointQposAdr(w.jointId(name));
      // never more than one step's turn away from its mount
      expect(Math.abs(w.qpos[adr]), name).toBeGreaterThan(0.9999);
    }
  });

  it('standing still it holds its ground: pushed with 30 N it gives a few millimetres, and comes back when let go', async () => {
    const { w, kiwi } = await driven();
    const still: Twist = { forward: 0, right: 0, turn: 0 };
    go(w, kiwi, still, 0.5);
    const b = w.bodyId(bodyName('base'));
    for (const [fx, fz] of [[30, 0], [0, 30], [-21, 21]]) {
      const from = basePose(w);
      w.xfrc[6 * b] = fx;
      w.xfrc[6 * b + 2] = fz;
      go(w, kiwi, still, 2);
      const pushed = basePose(w);
      expect(Math.hypot(pushed.x - from.x, pushed.z - from.z), `push ${fx} ${fz}`).toBeLessThan(0.004);
      w.xfrc[6 * b] = 0;
      w.xfrc[6 * b + 2] = 0;
      go(w, kiwi, still, 1);
      const back = basePose(w);
      expect(Math.hypot(back.x - from.x, back.z - from.z), `after push ${fx} ${fz}`).toBeLessThan(0.001);
      expect(Math.abs(back.yaw - from.yaw)).toBeLessThan(0.2 * D);
    }
  });

  it('driven into a wall it stops there, pushing no harder than its wheels can grip', async () => {
    const { w, kiwi } = await driven({ statics: [box('wall', [1, 0.3, 0.05], [0, 0.3, -0.624])] });
    // the wall's face is 300 mm in front of the shell
    go(w, kiwi, { forward: 0.4, right: 0, turn: 0 }, 4);
    const a = basePose(w);
    let push = 0;
    let n = 0;
    go(w, kiwi, NOW, 0.5, () => {
      const cs = w.contacts();
      let f = 0;
      for (let i = 0; i < cs.length; i++) {
        const names = [geomName(w, cs[i].geom1), geomName(w, cs[i].geom2)];
        if (names.some((x) => x.endsWith('wall')) && names.some((x) => x.startsWith('rg_base'))) f += Math.max(0, w.contactNormalForce(i));
      }
      push += f;
      n++;
    });
    const b = basePose(w);
    expect(a.z).toBeGreaterThan(-0.305);
    expect(a.z).toBeLessThan(-0.295);
    expect(Math.abs(a.z - b.z)).toBeLessThan(0.002);
    expect(push / n).toBeGreaterThan(20);
    expect(push / n).toBeLessThan(BASE.wheelMu * ELO.mass * 9.81);
  });
});

describe('putting the base back at a standstill', () => {
  it('stop() forgets the motion being asked for and stills the wheels at once', async () => {
    const { w, kiwi } = await driven();
    go(w, kiwi, { forward: 0.3, right: 0.1, turn: 0.5 }, 1);
    expect(Math.max(...kiwi.speeds().map(Math.abs))).toBeGreaterThan(1);
    kiwi.stop();
    expect(kiwi.asked()).toEqual({ forward: 0, right: 0, turn: 0 });
    expect(kiwi.speeds()).toEqual([0, 0, 0]);
    for (const n of WHEELS) {
      const a = w.jointQposAdr(w.jointId(n));
      expect(Array.from(w.qpos.slice(a, a + 4)), `${n} stands on its axle`).toEqual([1, 0, 0, 0]);
    }
    // asked to stand still from here, it holds where it now is instead of going back to an older stop
    const body = w.freeBody(bodyName('base'));
    body.setLinvel({ x: 0, y: 0, z: 0 });
    body.setAngvel({ x: 0, y: 0, z: 0 });
    const from = basePose(w);
    go(w, kiwi, { forward: 0, right: 0, turn: 0 }, 1);
    const to = basePose(w);
    expect(Math.hypot(to.x - from.x, to.z - from.z)).toBeLessThan(0.002);
  });
});
