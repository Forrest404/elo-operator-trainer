import { describe, it, expect, beforeAll, afterEach } from 'vitest';
import * as THREE from 'three';
import { loadGlb } from './helpers/assets';
import { SimHost } from '../server/SimHost';
import { RemoteSim } from '../src/net/RemoteSim';
import type { ClientMsg, ServerMsg } from '../src/net/protocol';
import { zeroCommand } from '../src/app/Controls';
import { CLUTCH } from '../src/config';
import { GRIPPERS } from '../src/robot/elo/gripper';

let kitchen: THREE.Group;
let robotModel: THREE.Group;
beforeAll(async () => {
  kitchen = await loadGlb('kitchen.glb');
  robotModel = await loadGlb('robot.glb');
});

const hosts: SimHost[] = [];
afterEach(() => {
  CLUTCH.enabled = false; // the default: arms always follow
  while (hosts.length) hosts.pop()!.dispose();
});

/** A headset and a Mac joined by an in-memory "network" that carries real JSON. */
async function pair() {
  const host = await SimHost.create(kitchen.clone(true), robotModel.clone(true));
  hosts.push(host);
  const toMac: string[] = [];
  const view = kitchen.clone(true);
  const sim = new RemoteSim(view, robotModel.clone(true), new THREE.Group(), (s) => toMac.push(s));
  let now = 0;
  const deliver = (m: ServerMsg) => sim.receive(JSON.stringify(m), now);
  deliver(host.hello());
  /** run `seconds` of 90 Hz headset frames */
  const run = (seconds: number, cmd = zeroCommand(), send = true) => {
    for (let i = 0; i < Math.round(seconds * 90); i++) {
      now += 1000 / 90;
      if (send) sim.send(cmd, now);
      for (const s of toMac.splice(0)) host.handle(JSON.parse(s) as ClientMsg);
      host.advance(1 / 90);
      deliver(host.snapshot());
      sim.frame(now);
    }
  };
  return { host, sim, run, deliver, toMac, now: () => now };
}

const forward = () => ({ ...zeroCommand(), forward: 1 });

describe('physics on the Mac, shown on the headset', () => {
  it('drives the robot on the Mac and the headset follows', async () => {
    const { host, sim, run } = await pair();
    run(0.3);
    const start = sim.robot.base.translation().z;
    run(1, forward());
    expect(Math.abs(sim.robot.base.translation().z - start)).toBeGreaterThan(0.15);
    expect(sim.robot.base.translation().z).toBeCloseTo(host.robot.base.translation().z, 1);
    expect(sim.robot.speed).toBeGreaterThan(0.1);
  });

  it('moves an arm to the hand target and poses the headset rig', async () => {
    const { host, sim, run } = await pair();
    const target = sim.robot.geo.wristRest.R.clone().add(new THREE.Vector3(0, 0.1, -0.05));
    sim.robot.targets.wristPos.R = target;
    sim.robot.targets.wristQuat.R = sim.robot.geo.wristRestQuat.R.clone();
    sim.robot.grip = { L: 0, R: 1 };
    run(2);
    expect(sim.robot.wristInCarriage('R').pos.distanceTo(target)).toBeLessThan(0.04);
    expect(sim.robot.opening('R')).toBeLessThan(GRIPPERS.R.widest * 0.5);
    sim.robot.arm('R').forEach((angle, k) => expect(angle).toBeCloseTo(host.robot.arm('R')[k], 2));
  });

  it('shows props where the Mac has them, and reports a broken dish once', async () => {
    const { host, sim, run } = await pair();
    const i = host.props.findIndex((p) => p.kind === 'dish');
    const broke: string[] = [];
    sim.onBreak = (p) => broke.push(p.name);
    host.props[i].body.setTranslation({ x: 0, y: 1.8, z: 1 }, true);
    run(1.5);
    const mac = host.props[i].body.translation();
    expect(sim.props[i].body.translation().y).toBeCloseTo(mac.y, 2);
    expect(sim.props[i].object.position.y).toBeCloseTo(mac.y, 2);
    expect(sim.props[i].broken).toBe(true);
    expect(broke.filter((n) => n === host.props[i].name)).toHaveLength(1);
  });

  it('reset puts the Mac world back and ignores snapshots from before it', async () => {
    const { host, sim, run, deliver } = await pair();
    run(1, forward());
    const stale = host.snapshot();
    sim.robot.reset();
    const z0 = sim.robot.base.translation().z;
    deliver(stale);
    sim.frame(10_000);
    expect(sim.robot.base.translation().z).toBeCloseTo(z0, 5);
    run(0.3);
    expect(host.robot.base.translation().z).toBeCloseTo(z0, 2);
    expect(sim.robot.base.translation().z).toBeCloseTo(z0, 2);
  });

  it('a door opened on the Mac swings open on the headset, and reset shuts it', async () => {
    const { host, sim, run } = await pair();
    const door = host.parts.find((p) => p.name === 'PART_Back1_Door')!;
    const view = sim.parts.find((p) => p.name === 'PART_Back1_Door')!;
    const closed = view.object.quaternion.clone();
    door.set(1.2);
    run(0.2);
    expect(door.q).toBeGreaterThan(1.1);
    expect(view.object.quaternion.angleTo(closed)).toBeCloseTo(door.q, 2);
    // the headset's door is where the Mac's door is
    const mine = new THREE.Vector3();
    view.object.getWorldPosition(mine);
    expect(mine.distanceTo(door.pose().pos)).toBeLessThan(1e-3);
    sim.robot.reset();
    run(0.2);
    expect(Math.abs(door.q)).toBeLessThan(0.01);
    expect(view.object.quaternion.angleTo(closed)).toBeLessThan(0.01);
  });

  it('a Mac running a different kitchen is refused: nothing is drawn from it, and the link says so', async () => {
    const { sim, host, deliver } = await pair();
    const before = sim.props.map((p) => p.object.position.clone());
    const hello = host.hello() as Extract<ServerMsg, { t: 'hello' }>;
    deliver({ ...hello, props: hello.props.slice(0, 14) }); // an older kitchen with fewer things in it
    const snap = host.snapshot();
    const stale = { ...snap, props: snap.props.slice(0, 14 * (snap.props.length / hello.props.length)) };
    deliver(stale);
    deliver(stale);
    sim.frame(100);
    expect(sim.status(100)).toBe('mismatch');
    sim.props.forEach((p, i) => {
      expect(Number.isNaN(p.object.position.x), p.name).toBe(false);
      expect(p.object.position.distanceTo(before[i]), p.name).toBe(0);
    });
    deliver(hello); // the Mac reloaded the right kitchen
    expect(sim.status(100)).not.toBe('mismatch');
  });

  it('holds still when the headset stops sending', async () => {
    const { host, run } = await pair();
    run(1, forward());
    run(1.5, forward(), false);
    expect(host.robot.speed).toBeLessThan(0.05);
  });

  it('knows when the Mac has gone quiet', async () => {
    const { sim, run, now } = await pair();
    run(0.2);
    expect(sim.status(now())).toBe('ok');
    expect(sim.status(now() + 1000)).toBe('lost');
  });

  it('passes bumps and arm pauses (when the pause is turned on) to the headset', async () => {
    CLUTCH.enabled = true;
    const { host, sim, run } = await pair();
    const got: string[] = [];
    sim.onBump = () => got.push('bump');
    sim.robot.onArmPaused = (s, why) => got.push(`pause ${s} ${why}`);
    run(0.2);
    sim.robot.targets.wristPos.L = sim.robot.geo.wristRest.L.clone().add(new THREE.Vector3(0, 0, -2));
    sim.robot.targets.wristQuat.L = sim.robot.geo.wristRestQuat.L.clone();
    host.impacts.onBump(0.5);
    run(0.2);
    expect(got).toContain('bump');
    expect(got).toContain('pause L too far');
    expect(sim.robot.engaged.L).toBe(false);
  });
});
