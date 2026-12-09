import { describe, it, expect, beforeAll, afterEach } from 'vitest';
import * as THREE from 'three';
import { loadGlb } from './helpers/assets';
import { basePose } from './helpers/eloWorld';
import { readSceneMeta, type ShapeDef } from '../src/physics/sceneMeta';
import { buildWorldXml } from '../src/physics/mujoco/buildWorldXml';
import { MjWorld } from '../src/physics/mujoco/MjWorld';
import { mjProps } from '../src/physics/mujoco/mjProps';
import { MjRobot } from '../src/robot/MjRobot';
import { zeroCommand } from '../src/app/Controls';
import { CleanupTask } from '../src/task/CleanupTask';
import { buildRoom, parseLayout, type RoomLayout } from '../src/world/scannedRoom';

/** A 4 x 3.5 m room as the pipeline writes it: walls, a worktop along the back (z = 0), a table. */
const LAYOUT: RoomLayout = {
  version: 1,
  mesh: 'scan.glb',
  photos: 40,
  floor: { min: [0, 0], max: [4, 3.5] },
  bounds: { min: [0, 0, 0], max: [4, 2.4, 3.5] },
  boxes: [
    { name: 'Solid0', centre: [2, 0.45, 0.3], half: [2, 0.45, 0.3] },
    { name: 'Solid1', centre: [3.3, 0.375, 2.4], half: [0.5, 0.375, 0.4] },
    { name: 'Solid2', centre: [-0.05, 1, 1.75], half: [0.05, 1, 1.75] },
    { name: 'Solid3', centre: [4.05, 1, 1.75], half: [0.05, 1, 1.75] },
    { name: 'Solid4', centre: [2, 1, 3.55], half: [2, 1, 0.05] },
    { name: 'High5', centre: [2, 1.8, 0.175], half: [2, 0.3, 0.175] },
  ],
  spawn: [1.5, 1.5],
  bin: [0.6, 2.8],
  props: [
    { label: 'Banana peel', pos: [2.5, 0, 2.9] },
    { label: 'Paper ball', pos: [1.0, 0, 1.2] },
    { label: 'Plastic bottle', pos: [2.4, 0, 1.8] },
    { label: 'Soda can', pos: [1.3, 0.9, 0.3] },
    { label: 'Takeaway box', pos: [2.2, 0.9, 0.3] },
    { label: 'Apple', pos: [3.0, 0.9, 0.3] },
    { label: 'Mug', pos: [3.3, 0.75, 2.4] },
    { label: 'Plate', pos: [1.8, 0.9, 0.35] },
  ],
  scale: { factor: 1.2, guessed: true, phoneHeight: 1.3 },
  notes: [],
};

let kitchen: THREE.Group;
let robotModel: THREE.Group;
beforeAll(async () => {
  kitchen = await loadGlb('kitchen.glb');
  robotModel = await loadGlb('robot.glb');
});
const worlds: MjWorld[] = [];
afterEach(() => {
  while (worlds.length) worlds.pop()!.dispose();
});
const copy = () => JSON.parse(JSON.stringify(LAYOUT));

describe('room layout check', () => {
  it('accepts what the pipeline writes', () => {
    expect(parseLayout(copy()).boxes).toHaveLength(6);
  });
  it('rejects a layout with bad numbers, saying what is wrong', () => {
    const bad = copy();
    bad.boxes[1].half[0] = -1;
    expect(() => parseLayout(bad)).toThrow(/boxes\[1\]/);
    const nan = copy();
    nan.spawn = [Number.NaN, 0];
    expect(() => parseLayout(nan)).toThrow(/spawn/);
    expect(() => parseLayout({ ...copy(), version: 2 })).toThrow(/version/);
    expect(() => parseLayout({ ...copy(), boxes: Array(5001).fill(LAYOUT.boxes[0]) })).toThrow(/boxes/);
    expect(() => parseLayout({ ...copy(), props: [{ label: 'Spaceship', pos: [1, 0, 1] }] })).not.toThrow();
  });
});

describe('a scanned room', () => {
  it('has what the trainer looks for: ground, spawn, bin zone, props with mass and shapes', () => {
    const room = buildRoom(parseLayout(copy()), kitchen);
    const meta = readSceneMeta(room.root);
    const ground = meta.statics.filter((s) => s.kind === 'box' && Math.abs(s.pos.y + s.hy) < 0.02 && s.hx >= 2 && s.hz >= 1.75);
    expect(ground.length).toBe(1);
    expect(meta.spawn.toArray()).toEqual([1.5, 0, 1.5]);
    const bin = meta.zones.find((z) => z.name === 'Bin')!;
    expect(bin.center.x).toBeCloseTo(0.6, 3);
    expect(bin.center.z).toBeCloseTo(2.8, 3);
    expect(meta.props.map((p) => p.label).sort()).toEqual([...LAYOUT.props.map((p) => p.label)].sort());
    expect(meta.props.filter((p) => p.kind === 'trash')).toHaveLength(5);
    expect(meta.props.some((p) => p.kind === 'dish')).toBe(false); // no sink in a scanned room
    for (const p of meta.props) {
      expect(p.mass).toBeGreaterThan(0);
      expect(p.shapes.length).toBeGreaterThan(0);
    }
    expect(new Set(meta.props.map((p) => p.name)).size).toBe(meta.props.length);
    // the room's size, for the camera and the shadows
    expect(room.centre.x).toBeCloseTo(2, 5);
    expect(room.half.z).toBeCloseTo(1.75, 5);
  });

  it('lifts an item that would start inside the box under it onto the box', () => {
    const l = copy();
    l.props = [{ label: 'Soda can', pos: [1.3, 0.86, 0.3] }]; // the worktop's top is 0.9
    const room = buildRoom(parseLayout(l), kitchen);
    const can = readSceneMeta(room.root).props[0];
    const bottom = new THREE.Box3().setFromObject(can.root).min.y;
    expect(bottom).toBeGreaterThanOrEqual(0.9);
    expect(bottom).toBeLessThan(0.91);
  });

  it('is a world MuJoCo builds; the robot stands at the spawn and nothing falls through', async () => {
    const room = buildRoom(parseLayout(copy()), kitchen);
    const meta = readSceneMeta(room.root);
    const robot = new MjRobot(robotModel.clone(true));
    const w = await MjWorld.create(buildWorldXml(meta, robot.buildXml(meta.spawn)));
    worlds.push(w);
    robot.attach(w);
    const props = mjProps(w, meta, room.root, new THREE.Group());
    const cmd = zeroCommand();
    for (let i = 0; i < 1000; i++) {
      robot.preStep(cmd, w.timestep);
      w.step();
      robot.postStep();
    }
    const b = basePose(w);
    expect(Math.hypot(b.x - 1.5, b.z - 1.5)).toBeLessThan(0.05);
    expect(b.y).toBeGreaterThan(-0.01); // the base origin is at floor level: it has not sunk
    expect(b.y).toBeLessThan(0.3);
    for (const p of props) {
      const want = LAYOUT.props.find((q) => q.label === p.label)!.pos[1];
      expect(p.body.translation().y, p.label).toBeGreaterThan(want - 0.02);
      expect(p.body.translation().y, p.label).toBeLessThan(want + 0.25);
    }
  });

  it('the claw grips one of its items, lifts it and carries it', async () => {
    const make = async (stand?: ShapeDef) => {
      const room = buildRoom(parseLayout(copy()), kitchen);
      const meta = readSceneMeta(room.root);
      if (stand) meta.statics.push(stand);
      const robot = new MjRobot(robotModel.clone(true));
      const w = await MjWorld.create(buildWorldXml(meta, robot.buildXml(meta.spawn)));
      worlds.push(w);
      robot.attach(w);
      return { w, robot, props: mjProps(w, meta, room.root, new THREE.Group()) };
    };
    const run = (w: MjWorld, robot: MjRobot, seconds: number, grip = 0) => {
      const cmd = { ...zeroCommand(), gripR: grip };
      for (let i = 0; i < Math.round(seconds / w.timestep); i++) {
        robot.grip = { L: 0, R: grip };
        robot.preStep(cmd, w.timestep);
        w.step();
        robot.postStep();
      }
    };
    // where the open claw is, and how high the can's centre sits above what it stands on
    const probe = await make();
    run(probe.w, probe.robot, 0.3);
    const tcp = probe.robot.tcp('R');
    const pc = probe.props.find((p) => p.label === 'Soda can')!;
    pc.body.setTranslation({ x: 2.5, y: 0.3, z: 2.0 }, true);
    pc.body.setRotation({ x: 0, y: 0, z: 0, w: 1 }, true);
    run(probe.w, probe.robot, 1.0);
    const h = pc.body.translation().y;
    // the can on a small stand, between the open claw's pads
    const stand: ShapeDef = { kind: 'box', hx: 0.12, hy: 0.02, hz: 0.12, r: 0, hh: 0, volume: 1, pos: new THREE.Vector3(tcp.x, tcp.y - h - 0.02, tcp.z - 0.02), quat: new THREE.Quaternion(), friction: 0.5, restitution: 0, name: 'stand' };
    const { w, robot, props } = await make(stand);
    const can = props.find((p) => p.label === 'Soda can')!;
    run(w, robot, 0.3);
    can.body.setTranslation({ x: tcp.x, y: tcp.y + 0.002, z: tcp.z }, true);
    can.body.setRotation({ x: 0, y: 0, z: 0, w: 1 }, true);
    run(w, robot, 1.0);
    run(w, robot, 1.0, 1);
    const wr = robot.wristInCarriage('R');
    robot.targets.wristPos.R = wr.pos.clone().add(new THREE.Vector3(0, 0.12, 0));
    robot.targets.wristQuat.R = wr.quat.clone();
    run(w, robot, 2.5, 1);
    robot.targets.wristPos.R = robot.targets.wristPos.R.clone().add(new THREE.Vector3(-0.08, 0, 0.08));
    run(w, robot, 2.5, 1);
    const t = can.body.translation();
    expect(robot.tcp('R').distanceTo(new THREE.Vector3(t.x, t.y, t.z))).toBeLessThan(0.05);
    expect(t.y).toBeGreaterThan(tcp.y + 0.08); // lifted off the stand
  });

  it('counts trash dropped in the bin', async () => {
    const room = buildRoom(parseLayout(copy()), kitchen);
    const meta = readSceneMeta(room.root);
    const robot = new MjRobot(robotModel.clone(true));
    const w = await MjWorld.create(buildWorldXml(meta, robot.buildXml(meta.spawn)));
    worlds.push(w);
    robot.attach(w);
    const props = mjProps(w, meta, room.root, new THREE.Group());
    const task = new CleanupTask(meta.zones, []);
    const can = props.find((p) => p.label === 'Soda can')!;
    can.body.setTranslation({ x: 0.6, y: 0.9, z: 2.8 }, true);
    const items = () => props.map((p) => {
      const t = p.body.translation();
      const v = p.body.linvel();
      return { name: p.name, label: p.label, kind: p.kind, pos: new THREE.Vector3(t.x, t.y, t.z), speed: Math.hypot(v.x, v.y, v.z), broken: false };
    });
    const t2 = new CleanupTask(meta.zones, items());
    expect(t2.total).toBe(5);
    t2.start();
    for (let i = 0; i < 1500; i++) {
      w.step();
      if (i % 50 === 0) t2.update(0.1, items());
    }
    t2.update(0.1, items());
    expect(t2.status.get(can.name)).toBe('done');
    expect(task.total).toBe(0);
  });
  it("the invisible edge round the scanned floor stops the base, not the arms (they reach over it)", async () => {
    const layout = copy();
    // just in front of the robot, where its hands are at rest (the robot faces -Z from z = 1.5)
    layout.boxes.push({ name: 'Edge6', centre: [1.5, 0.6, 1.1], half: [0.6, 0.6, 0.04] });
    const room = buildRoom(parseLayout(layout), kitchen);
    const meta = readSceneMeta(room.root);
    const robot = new MjRobot(robotModel.clone(true));
    const w = await MjWorld.create(buildWorldXml(meta, robot.buildXml(meta.spawn)));
    worlds.push(w);
    robot.attach(w);
    const cmd = zeroCommand();
    const run = (n: number) => {
      for (let i = 0; i < n; i++) {
        robot.preStep(cmd, w.timestep);
        w.step();
        robot.postStep();
      }
    };
    run(500);
    expect(robot.depth(new Set(['L', 'R'] as const))).toBe(0);
    expect(robot.blocked.L || robot.blocked.R).toBe(false);
    cmd.forward = 1;
    run(3000);
    const b = basePose(w);
    expect(b.z).toBeGreaterThan(1.14); // the base stopped at the edge
    expect(b.z).toBeLessThan(1.45); // but got right up to it: the hands went over
  });
});
