import { describe, it, expect, beforeAll, afterEach } from 'vitest';
import * as THREE from 'three';
import { loadGlb } from './helpers/assets';
import { SimHost } from '../server/SimHost';
import { RemoteSim } from '../src/net/RemoteSim';
import type { ClientMsg } from '../src/net/protocol';
import { zeroCommand } from '../src/app/Controls';
import { ROBOT_ID, type Side } from '../src/robot/elo/model';

/**
 * What the computer does with a message it cannot use. One number that is not a number, passed on
 * to a motor, makes the physics drop every motor command: the robot would fold up and stay folded.
 */
let kitchen: THREE.Group;
let robotModel: THREE.Group;
beforeAll(async () => {
  kitchen = await loadGlb('kitchen.glb');
  robotModel = await loadGlb('robot.glb');
});

const hosts: SimHost[] = [];
afterEach(() => {
  while (hosts.length) hosts.pop()!.dispose();
});
async function host() {
  const h = await SimHost.create(kitchen.clone(true), robotModel.clone(true));
  hosts.push(h);
  return h;
}

type Fields = Record<string, unknown>;
/** a good message from a headset whose operator holds the hands at rest */
const input = (h: SimHost, over: Fields = {}): Fields => {
  const pose = (s: Side) => [...h.robot.geo.wristRest[s].toArray(), ...h.robot.geo.wristRestQuat[s].toArray()];
  return { t: 'input', robot: ROBOT_ID, ts: 1, pan: 0, tilt: 0, lean: 0, wrist: { L: pose('L'), R: pose('R') }, grip: { L: 0, R: 0 }, cmd: zeroCommand(), ...over };
};
/** as it arrives: through JSON, like the real link */
const arrive = (h: SimHost, m: Fields) => h.handle(JSON.parse(JSON.stringify(m)) as ClientMsg);
const run = (h: SimHost, seconds: number, m: () => Fields) => {
  for (let i = 0; i < Math.round(seconds * 90); i++) {
    arrive(h, m());
    h.advance(1 / 90);
  }
};
const without = (m: Fields, key: string) => Object.fromEntries(Object.entries(m).filter(([k]) => k !== key));

describe('a message the computer cannot use', () => {
  const broken: [string, (m: Fields) => Fields][] = [
    ['no lean', (m) => without(m, 'lean')],
    ['a gaze that is a word', (m) => ({ ...m, pan: 'left' })],
    ['no lift button in the command', (m) => ({ ...m, cmd: without(m.cmd as Fields, 'shaft') })],
    ['no command', (m) => without(m, 'cmd')],
    ['a hand pose with a number missing', (m) => ({ ...m, wrist: { ...(m.wrist as Fields), R: [0.2, NaN, -0.4, 0, 0, 0, 1] } })],
    ['a hand pose that is too short', (m) => ({ ...m, wrist: { ...(m.wrist as Fields), R: [0.2, 0.7, -0.4] } })],
    ['no hands', (m) => without(m, 'wrist')],
    ['no trigger for one claw', (m) => ({ ...m, grip: { L: 0 } })],
    ['no clock', (m) => without(m, 'ts')],
  ];
  it.each(broken)('%s: it is not used, the robot stays as it was, and the next good message is obeyed', async (_name, damage) => {
    const h = await host();
    run(h, 0.5, () => input(h));
    const lift = h.robot.state.lift;
    const arm = [...h.robot.arm('R')];
    expect(arrive(h, damage(input(h)))).toBe(false);
    run(h, 1, () => input(h));
    expect(h.snapshot().q.every(Number.isFinite)).toBe(true);
    expect(h.robot.state.lift).toBeCloseTo(lift, 2);
    h.robot.arm('R').forEach((a, k) => expect(a, `arm joint ${k + 1}`).toBeCloseTo(arm[k], 1));
    run(h, 1, () => input(h, { cmd: { ...zeroCommand(), shaft: 1 } }));
    expect(h.robot.state.lift).toBeGreaterThan(lift + 0.02);
  });

  it('a good message is used', async () => {
    const h = await host();
    expect(arrive(h, input(h))).toBe(true);
    expect(arrive(h, { t: 'reset', robot: ROBOT_ID, epoch: 3 })).toBe(true);
    expect(h.snapshot().epoch).toBe(3);
  });

  it('a hand with no target (null) is a good message: that arm holds', async () => {
    const h = await host();
    expect(arrive(h, input(h, { wrist: { L: null, R: null } }))).toBe(true);
  });
});

describe('a headset whose page draws another robot', () => {
  it('is not obeyed: its sticks do not drive this robot, and its reset does not reset this world', async () => {
    const h = await host();
    run(h, 0.3, () => input(h));
    const at = h.robot.base.translation();
    const start = { x: at.x, z: at.z };
    const drive = { ...zeroCommand(), forward: 1 };
    expect(arrive(h, input(h, { robot: 'another', cmd: drive }))).toBe(false);
    run(h, 1, () => input(h, { robot: 'another', cmd: drive }));
    // a page from before the robot was rebuilt: no robot name, and the old word for the lean
    run(h, 1, () => ({ ...without(without(input(h, { cmd: drive }), 'robot'), 'lean'), hip: 0 }));
    const now = h.robot.base.translation();
    expect(Math.hypot(now.x - start.x, now.z - start.z)).toBeLessThan(0.01);
    expect(arrive(h, { t: 'reset', robot: 'another', epoch: 7 })).toBe(false);
    expect(arrive(h, { t: 'reset', epoch: 7 })).toBe(false);
    expect(h.snapshot().epoch).toBe(0);
  });

  it('the page, told the computer has another robot, says so and sends nothing: no input, no reset', async () => {
    const h = await host();
    const sent: string[] = [];
    const sim = new RemoteSim(kitchen.clone(true), robotModel.clone(true), new THREE.Group(), (s) => sent.push(s));
    sim.receive(JSON.stringify({ ...h.hello(), robot: 'another' }), 0);
    expect(sim.status(0)).toBe('mismatch');
    sim.send(zeroCommand(), 1);
    sim.robot.reset();
    expect(sent).toEqual([]);
  });

  it('the page says which robot it draws in everything it sends', async () => {
    const h = await host();
    const sent: string[] = [];
    const sim = new RemoteSim(kitchen.clone(true), robotModel.clone(true), new THREE.Group(), (s) => sent.push(s));
    sim.receive(JSON.stringify(h.hello()), 0);
    sim.send(zeroCommand(), 1);
    sim.robot.reset();
    expect(sent.length).toBe(2);
    for (const s of sent) expect(JSON.parse(s).robot).toBe(ROBOT_ID);
    for (const s of sent) expect(h.handle(JSON.parse(s) as ClientMsg)).toBe(true);
  });
});
