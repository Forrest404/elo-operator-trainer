import { describe, it, expect, afterEach } from 'vitest';
import * as THREE from 'three';
import { BODY } from '../src/config';
import type { MjWorld } from '../src/physics/mujoco/MjWorld';
import { ELO, bodyName, joint } from '../src/robot/elo/model';
import { BODY_RANGE, BODY_REST, BODY_SPEED, BodyDrive, heldBack, type BodyPose } from '../src/robot/elo/body';
import { LIFT_ACTUATOR, LIFT_LEAD, motorOf, motorSlots } from '../src/robot/elo/motors';
import { box, eloWorld, geomName } from './helpers/eloWorld';

const D = Math.PI / 180;
const worlds: MjWorld[] = [];
afterEach(() => {
  while (worlds.length) worlds.pop()!.dispose();
});

async function robot(statics: Parameters<typeof eloWorld>[0] = {}) {
  const w = await eloWorld(statics);
  worlds.push(w);
  return { w, body: new BodyDrive(w) };
}
const q = (w: MjWorld, name: string) => w.qpos[w.jointQposAdr(w.jointId(name))];
/** Run the robot's body towards a pose for a while; `each` sees the time and the body as it really is. */
function drive(w: MjWorld, body: BodyDrive, want: BodyPose, seconds: number, each?: (t: number, at: BodyPose) => void) {
  const n = Math.round(seconds / w.timestep);
  const at = { ...BODY_REST };
  for (let i = 0; i < n; i++) {
    body.step(want, w.timestep);
    w.step();
    if (each) each((i + 1) * w.timestep, body.read(at));
  }
}
/** Push down on the torso with this many newtons. */
function load(w: MjWorld, newtons: number) {
  w.xfrc[6 * w.bodyId(bodyName('torso')) + 1] = -newtons;
}
const DOWN: BodyPose = { lift: 0, lean: 0, pan: 0, tilt: 0 };

describe('ranges and speeds of the body, from the CAD and the motors', () => {
  it('the lift goes 600 mm at 35 mm/s; the hip leans forward only, to the operator limit; the neck to its stops', () => {
    expect(BODY_RANGE.lift).toEqual([0, 0.6]);
    expect(BODY_SPEED.lift).toBe(ELO.lift.speed);
    expect(BODY_RANGE.lean).toEqual([0, BODY.lean.max]);
    // the hip itself could go further than the operator is allowed to take it
    expect(-joint('hip').range![0]).toBeGreaterThan(BODY.lean.max);
    expect(BODY_RANGE.pan).toEqual(joint('pan').range);
    expect(BODY_RANGE.tilt).toEqual(joint('tilt').range);
    // no set-point is moved faster than its motor turns with nothing on it
    expect(BODY_SPEED.lean).toBeLessThan(motorOf('hip').no_load);
    expect(BODY_SPEED.pan).toBeLessThan(motorOf('pan').no_load);
    expect(BODY_SPEED.tilt).toBeLessThan(motorOf('tilt').no_load);
    expect(BODY_SPEED.pan).toBeGreaterThan(150 * D);
    expect(BODY_REST.lift).toBeGreaterThan(0);
    expect(BODY_REST.lift).toBeLessThan(0.6);
  });
});

describe('the lift', () => {
  it('rises 600 mm in about 17 seconds, the two stages sharing it equally, and stops there', async () => {
    const { w, body } = await robot();
    drive(w, body, DOWN, 0.5);
    expect(Math.abs(body.read().lift)).toBeLessThan(0.001);
    let arrived = -1;
    let fastest = 0;
    let last = body.read().lift;
    drive(w, body, { ...DOWN, lift: 0.6 }, 19, (t, at) => {
      fastest = Math.max(fastest, (at.lift - last) / w.timestep);
      last = at.lift;
      if (arrived < 0 && at.lift > 0.598) arrived = t;
    });
    expect(arrived).toBeGreaterThan(17);
    expect(arrived).toBeLessThan(18);
    expect(fastest).toBeLessThan(ELO.lift.speed * 1.05);
    expect(Math.abs(body.read().lift - 0.6)).toBeLessThan(0.001);
    expect(Math.abs(q(w, 'lift_a') - 0.3)).toBeLessThan(0.001);
    expect(Math.abs(q(w, 'lift_b') - 0.3)).toBeLessThan(0.001);
    // the head is now 600 mm higher than the CAD has it
    expect(w.bodyPos(w.bodyId(bodyName('head'))).y).toBeCloseTo(joint('tilt').pos[1] + 0.6, 2);
  }, 30000);

  it('holds its height with 40 kg more on the shoulders', async () => {
    const { w, body } = await robot();
    body.place({ ...DOWN, lift: 0.3 });
    drive(w, body, { ...DOWN, lift: 0.3 }, 1);
    const before = body.read().lift;
    expect(Math.abs(before - 0.3)).toBeLessThan(0.0015);
    load(w, 400);
    drive(w, body, { ...DOWN, lift: 0.3 }, 2);
    expect(before - body.read().lift).toBeLessThan(0.003);
    expect(before - body.read().lift).toBeGreaterThan(0.0005);
  });

  it('lifts 30 kg at its full speed and 60 kg slowly', async () => {
    const { w, body } = await robot();
    load(w, 300);
    drive(w, body, DOWN, 0.5);
    drive(w, body, { ...DOWN, lift: 0.1 }, 3.4);
    // (there, less the few millimetres the column's position loop gives under the load)
    expect(body.read().lift).toBeGreaterThan(0.096);

    load(w, 600);
    const from = body.read().lift;
    drive(w, body, { ...DOWN, lift: 0.3 }, 3);
    const rate = (body.read().lift - from) / 3;
    expect(rate).toBeGreaterThan(0.004);
    expect(rate).toBeLessThan(0.02);
  });

  it('under 100 kg it does not rise, but it does not sink either: a screw holds more than it can lift', async () => {
    const { w, body } = await robot();
    body.place({ ...DOWN, lift: 0.1 });
    drive(w, body, { ...DOWN, lift: 0.1 }, 0.5);
    load(w, 1000);
    const from = body.read().lift;
    let held = 0;
    let after2s = 0;
    drive(w, body, { ...DOWN, lift: 0.3 }, 3, (t, at) => {
      if (body.held.lift) held++;
      if (Math.abs(t - 2) < w.timestep / 2) after2s = at.lift;
    });
    // it settles a few millimetres lower (the column's position loop gives 4 mm per 800 N) and stays
    expect(body.read().lift).toBeLessThan(from + 0.001);
    expect(body.read().lift).toBeGreaterThan(from - 0.006);
    expect(Math.abs(body.read().lift - after2s)).toBeLessThan(0.0002);
    expect(held).toBeGreaterThan(1000);
    // the screw is holding more than the column could lift
    expect(w.actuatorForce[w.actuatorId(LIFT_ACTUATOR)]).toBeGreaterThan(ELO.lift.force);
    // the set-point has not run off ahead: take the weight away and it carries on from where it is
    expect(body.set.lift - body.read().lift).toBeLessThan(LIFT_LEAD.hold + 1e-6);
    load(w, 0);
    drive(w, body, { ...DOWN, lift: 0.3 }, 1);
    expect(body.read().lift).toBeGreaterThan(from + 0.02);
    expect(body.read().lift).toBeLessThan(from + 0.045);
  });

  it('pushed down by more than the screw holds, it gives way and stays where it is left', async () => {
    const { w, body } = await robot();
    body.place({ ...DOWN, lift: 0.3 });
    drive(w, body, { ...DOWN, lift: 0.3 }, 0.5);
    load(w, 2500);
    drive(w, body, { ...DOWN, lift: 0.3 }, 1);
    const sunk = body.read().lift;
    expect(sunk).toBeLessThan(0.28);
    load(w, 0);
    // it does not spring back to where it was: it takes up the slack and drives on up at its own speed
    drive(w, body, { ...DOWN, lift: 0.3 }, 0.5);
    expect(body.read().lift).toBeGreaterThan(sunk + 0.005);
    expect(body.read().lift).toBeLessThan(sunk + LIFT_LEAD.hold + 0.5 * ELO.lift.speed + 0.002);
  });

  it('stopped by something overhead it presses with no more than its rated force, and comes down at once when told to', async () => {
    // a shelf 60 mm above the top of the head with the lift down
    const top = joint('tilt').pos[1] + 0.09;
    const { w, body } = await robot({ statics: [box('shelf', [0.3, 0.02, 0.3], [0, top + 0.06 + 0.02, -0.08])] });
    drive(w, body, { ...DOWN, lift: 0.4 }, 6);
    const at = body.read().lift;
    expect(at).toBeGreaterThan(0.02);
    expect(at).toBeLessThan(0.2);
    expect(body.held.lift).toBe(true);
    let press = 0;
    const cs = w.contacts();
    for (let i = 0; i < cs.length; i++) {
      if (geomName(w, cs[i].geom1).endsWith('shelf') || geomName(w, cs[i].geom2).endsWith('shelf')) press += Math.max(0, w.contactNormalForce(i));
    }
    expect(press).toBeGreaterThan(400);
    expect(press).toBeLessThan(ELO.lift.force + ELO.lift.friction);
    // the robot is still standing on its three wheels
    expect(w.bodyPos(w.bodyId(bodyName('base'))).y).toBeLessThan(0.002);
    // (it starts gently, like the column does: 35 mm/s after a third of a second)
    drive(w, body, DOWN, 1);
    expect(body.read().lift).toBeLessThan(at - 0.015);
  });
});

describe('the hip', () => {
  it('leans the torso forward 40 degrees in under two seconds and holds it there, the robot staying on its wheels', async () => {
    const { w, body } = await robot();
    drive(w, body, DOWN, 0.3);
    let arrived = -1;
    let fastest = 0;
    let last = 0;
    drive(w, body, { ...DOWN, lean: 40 * D }, 3, (t, at) => {
      fastest = Math.max(fastest, (at.lean - last) / w.timestep);
      last = at.lean;
      if (arrived < 0 && at.lean > 38 * D) arrived = t;
    });
    expect(arrived).toBeGreaterThan(1.2);
    expect(arrived).toBeLessThan(2);
    expect(fastest).toBeLessThan(BODY_SPEED.lean * 1.15);
    // it holds against the weight of the torso and arms, which pull it further over: the servo
    // gives a little, under two degrees
    expect(body.read().lean).toBeGreaterThan(40 * D);
    expect(body.read().lean).toBeLessThan(42 * D);
    // the head has really gone forward and down
    const head = w.bodyPos(w.bodyId(bodyName('head')));
    expect(head.z).toBeLessThan(joint('tilt').pos[2] - 0.2);
    expect(head.y).toBeLessThan(joint('tilt').pos[1] - 0.05);
    // all three wheels still on the floor
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(w.bodyQuat(w.bodyId(bodyName('base'))));
    expect(up.y).toBeGreaterThan(0.9999);
  });

  it('never leans back, or further forward than the operator limit', async () => {
    const { w, body } = await robot();
    drive(w, body, { ...DOWN, lean: -0.5 }, 1);
    expect(Math.abs(body.read().lean)).toBeLessThan(0.01);
    drive(w, body, { ...DOWN, lean: 2 }, 3);
    expect(body.read().lean).toBeLessThan(BODY.lean.max + 2 * D);
    expect(body.set.lean).toBeCloseTo(BODY.lean.max, 6);
  });

  it('stays upright leaning forward with the lift at the top', async () => {
    const { w, body } = await robot();
    body.place({ ...DOWN, lift: 0.6 });
    drive(w, body, { ...DOWN, lift: 0.6, lean: 40 * D }, 4);
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(w.bodyQuat(w.bodyId(bodyName('base'))));
    expect(up.y).toBeGreaterThan(0.9999);
    expect(body.read().lean).toBeGreaterThan(38 * D);
  });
});

describe('the neck', () => {
  it('turns the head a quarter turn to the left in well under a second, and looks up and down to its stops', async () => {
    const { w, body } = await robot();
    drive(w, body, DOWN, 0.2);
    let arrived = -1;
    drive(w, body, { ...DOWN, pan: 90 * D }, 1.5, (t, at) => {
      if (arrived < 0 && at.pan > 88 * D) arrived = t;
    });
    expect(arrived).toBeGreaterThan(0.45);
    expect(arrived).toBeLessThan(0.9);
    // the face looks left (-X)
    const face = new THREE.Vector3(...ELO.eye.forward).applyQuaternion(w.bodyQuat(w.bodyId(bodyName('head'))));
    expect(face.x).toBeLessThan(-0.99);

    drive(w, body, { ...DOWN, tilt: 5 }, 1);
    expect(body.read().tilt).toBeGreaterThan(joint('tilt').range![1] - 0.03);
    expect(body.read().tilt).toBeLessThan(joint('tilt').range![1] + 0.005);
    drive(w, body, { ...DOWN, tilt: -5 }, 1);
    expect(body.read().tilt).toBeLessThan(joint('tilt').range![0] + 0.03);
    const down = new THREE.Vector3(...ELO.eye.forward).applyQuaternion(w.bodyQuat(w.bodyId(bodyName('head'))));
    expect(down.y).toBeLessThan(-0.6);
  });
});

describe('placing the body', () => {
  it('puts the joints and their set-points at a pose, where they stay', async () => {
    const { w, body } = await robot();
    const pose = { lift: 0.25, lean: 0.3, pan: -0.4, tilt: 0.2 };
    body.place(pose);
    const at = body.read();
    for (const k of ['lift', 'lean', 'pan', 'tilt'] as const) expect(at[k], k).toBeCloseTo(pose[k], 6);
    expect(q(w, 'hip')).toBeCloseTo(-0.3, 6);
    drive(w, body, pose, 1);
    const later = body.read();
    expect(Math.abs(later.lift - 0.25)).toBeLessThan(0.0015);
    expect(Math.abs(later.lean - 0.3)).toBeLessThan(0.03);
    expect(Math.abs(later.pan + 0.4)).toBeLessThan(0.01);
    expect(Math.abs(later.tilt - 0.2)).toBeLessThan(0.01);
    expect(motorSlots(w, 'hip').adr).toBeGreaterThanOrEqual(0);
  });
});

describe('how far a set-point may run from its joint', () => {
  it('goes on freely while the joint keeps up, stops a lead ahead of a joint that does not, and gives way to one that is forced', () => {
    // joint keeping up: no change
    expect(heldBack(0.1, 0.11, 0.1, 0.05)).toBe(0.11);
    // joint stuck at 0: the set-point stops 0.05 ahead of it, in either direction
    expect(heldBack(0.04, 0.06, 0, 0.05)).toBe(0.05);
    expect(heldBack(-0.04, -0.06, 0, 0.05)).toBe(-0.05);
    // already further ahead than the lead: going on is refused, coming back is not
    expect(heldBack(0.08, 0.09, 0, 0.1, 0.2)).toBe(0.09);
    expect(heldBack(0.12, 0.13, 0, 0.1, 0.2)).toBe(0.12);
    expect(heldBack(0.12, 0.11, 0, 0.1, 0.2)).toBe(0.11);
    // forced away further than it holds: it goes with the joint
    expect(heldBack(0, 0, 0.3, 0.05)).toBeCloseTo(0.25, 12);
    expect(heldBack(0, 0, 0.3, 0.05, 0.2)).toBeCloseTo(0.1, 12);
  });
});
