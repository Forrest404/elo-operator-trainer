import { describe, it, expect, beforeAll, afterEach } from 'vitest';
import * as THREE from 'three';
import { loadGlb } from './helpers/assets';
import { readSceneMeta } from '../src/physics/sceneMeta';
import { buildWorldXml } from '../src/physics/mujoco/buildWorldXml';
import { MjWorld } from '../src/physics/mujoco/MjWorld';
import { mjProps } from '../src/physics/mujoco/mjProps';
import { mjParts, type MjPart } from '../src/physics/mujoco/mjParts';
import { MjRobot } from '../src/robot/MjRobot';
import { zeroCommand, type RobotCommand } from '../src/app/Controls';

/** Doors and drawers in the real kitchen.glb, simulated in MuJoCo. */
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

async function setup() {
  const scene = kitchen.clone(true);
  const meta = readSceneMeta(scene);
  const w = await MjWorld.create(buildWorldXml(meta));
  worlds.push(w);
  const props = mjProps(w, meta, scene, new THREE.Group());
  const parts = mjParts(w, meta);
  return { w, meta, props, parts, scene };
}
const run = (w: MjWorld, seconds: number, each?: () => void) => {
  for (let i = 0; i < Math.round(seconds / w.timestep); i++) {
    each?.();
    w.step();
  }
};
const part = (parts: MjPart[], name: string) => {
  const p = parts.find((x) => x.name === `PART_${name}`);
  if (!p) throw new Error(`no part ${name}; have ${parts.map((x) => x.name).join(', ')}`);
  return p;
};
/** Pull on a part's handle bar with a force (N) straight out of the cabinet (along its closed front normal). */
function pullHandle(w: MjWorld, p: MjPart, newtons: number) {
  const b = p.body;
  const handle = p.handleWorld(new THREE.Vector3());
  const out = p.outward(new THREE.Vector3()).multiplyScalar(newtons);
  const com = new THREE.Vector3(w.data.xipos[3 * b], w.data.xipos[3 * b + 1], w.data.xipos[3 * b + 2]);
  const torque = handle.sub(com).cross(out);
  const f = w.xfrc;
  f.set([out.x, out.y, out.z, torque.x, torque.y, torque.z], 6 * b);
}
const release = (w: MjWorld, p: MjPart) => w.xfrc.fill(0, 6 * p.body, 6 * p.body + 6);
const deg = (r: number) => (r * 180) / Math.PI;

describe('Kitchen doors and drawers (MuJoCo)', () => {
  it('reads every moving part from the glb, and its colliders are not also static', async () => {
    const scene = kitchen.clone(true);
    const meta = readSceneMeta(scene);
    let cols = 0;
    scene.traverse((o) => {
      if (o.name.startsWith('COL_')) cols++;
    });
    const partShapes = meta.parts.reduce((a, p) => a + p.shapes.length, 0);
    const propShapes = meta.props.reduce((a, p) => a + p.shapes.length, 0);
    expect(meta.parts.length).toBeGreaterThanOrEqual(25);
    expect(meta.statics.length + propShapes + partShapes).toBe(cols);
    for (const p of meta.parts) {
      expect(p.shapes.length, p.name).toBeGreaterThan(0);
      expect(['hinge', 'slide']).toContain(p.joint);
      expect(p.range[1], p.name).toBeGreaterThan(0);
    }
    expect(meta.parts.map((p) => p.label)).toEqual(expect.arrayContaining(['Cupboard door', 'Drawer', 'Fridge door', 'Freezer drawer', 'Oven door']));
  });

  it('every door and drawer left alone stays shut', async () => {
    const { w, parts } = await setup();
    run(w, 3);
    for (const p of parts) expect(Math.abs(p.q), `${p.name} moved to ${p.q.toFixed(4)}`).toBeLessThan(p.joint === 'hinge' ? 0.01 : 0.002);
  });

  it('a firm pull on a cupboard handle swings the door open past 60 degrees and it stops at its limit', async () => {
    const { w, parts } = await setup();
    const door = part(parts, 'Back1_Door');
    run(w, 0.3, () => pullHandle(w, door, 15));
    release(w, door);
    run(w, 3);
    expect(deg(door.q)).toBeGreaterThan(60);
    expect(door.q).toBeLessThanOrEqual(door.range[1] + 0.02);
    expect(Math.abs(door.qd)).toBeLessThan(0.05); // settled, not bouncing
  });

  it('a gentle nudge does not beat the catch: the door falls back shut', async () => {
    const { w, parts } = await setup();
    const door = part(parts, 'Back1_Door');
    run(w, 0.05, () => pullHandle(w, door, 4));
    release(w, door);
    run(w, 2);
    expect(Math.abs(door.q)).toBeLessThan(0.02);
  });

  it('a drawer pulled out slides to its stop and no further', async () => {
    const { w, parts } = await setup();
    const d = part(parts, 'Back1_Drawer');
    run(w, 1.0, () => pullHandle(w, d, 20));
    release(w, d);
    run(w, 0.5);
    expect(d.q).toBeGreaterThan(d.range[1] - 0.01);
    expect(d.q).toBeLessThanOrEqual(d.range[1] + 0.003);
  });

  it('the fridge door, freezer and oven door open too', async () => {
    const { w, parts } = await setup();
    const fridge = parts.find((p) => p.label === 'Fridge door')!;
    const freezer = parts.find((p) => p.label === 'Freezer drawer')!;
    const oven = parts.find((p) => p.label === 'Oven door')!;
    run(w, 0.5, () => {
      pullHandle(w, fridge, 25);
      pullHandle(w, freezer, 30);
      pullHandle(w, oven, 20);
    });
    for (const p of [fridge, freezer, oven]) release(w, p);
    run(w, 2);
    expect(deg(fridge.q)).toBeGreaterThan(60);
    expect(freezer.q).toBeGreaterThan(0.2);
    expect(deg(oven.q)).toBeGreaterThan(60); // the oven door is hinged at its side and swings open like a cupboard door
    expect(oven.q).toBeLessThanOrEqual(oven.range[1] + 0.02);
  });

  it('a steady pull of 25 N at its handle opens every door and drawer; 2 N opens none of them', async () => {
    // 25 N is about half of what the claw holds on a bar (kitchen design, rule 4)
    let seen = 0;
    // the two runs of cupboards meet in a corner, where both cannot stand open at once: one run at a time
    for (const run_ of [(n: string) => !n.startsWith('PART_Left'), (n: string) => n.startsWith('PART_Left')]) {
      const { w, parts: all } = await setup();
      const parts = all.filter((p) => run_(p.name));
      seen += parts.length;
      run(w, 1.5, () => parts.forEach((p) => pullHandle(w, p, 2)));
      for (const p of parts) expect(p.q, `${p.name} came open at 2 N`).toBeLessThan(p.joint === 'hinge' ? 0.05 : 0.01);
      run(w, 2.5, () => parts.forEach((p) => pullHandle(w, p, 25)));
      const report = parts.map((p) => `${p.name} ${p.joint === 'hinge' ? deg(p.q).toFixed(0) + ' deg' : p.q.toFixed(2) + ' m'}`).join('; ');
      for (const p of parts) {
        if (p.joint === 'hinge') expect(deg(p.q), `${p.name}: ${report}`).toBeGreaterThan(60);
        else expect(p.q, `${p.name}: ${report}`).toBeGreaterThan(p.range[1] * 0.8);
      }
    }
    expect(seen).toBe(27);
  });

  it('things on the shelves stay put for 5 s, also while their cupboard is opened', async () => {
    const { w, parts, props } = await setup();
    const items = props.filter((p) => p.kind === 'item');
    expect(items.length).toBeGreaterThanOrEqual(35);
    const doors = parts.filter((p) => p.name.startsWith('PART_WallCab'));
    run(w, 0.3, () => doors.forEach((d) => pullHandle(w, d, 12)));
    doors.forEach((d) => release(w, d));
    run(w, 4.7);
    for (const d of doors) expect(deg(d.q), d.name).toBeGreaterThan(45);
    for (const p of items) {
      const t = p.body.translation();
      const drift = new THREE.Vector3(t.x, t.y, t.z).distanceTo(p.start.pos);
      expect(drift, `${p.label} (${p.name}) drifted ${drift.toFixed(3)} m`).toBeLessThan(0.02);
    }
  });

  it('cupboard items start asleep (no cost), and wake when moved or knocked', async () => {
    const { w, props } = await setup();
    run(w, 0.5);
    expect(w.data.ncon).toBe(0); // nothing touching anything is being solved
    // the top plate of a stack, lifted 5 cm by hand (there is a shelf 8 cm over it): must fall back
    const plate = props.filter((p) => p.label === 'Dinner plate').reduce((a, b) => (b.body.translation().y > a.body.translation().y ? b : a));
    const t = plate.body.translation();
    plate.body.setTranslation({ x: t.x, y: t.y + 0.05, z: t.z }, true);
    run(w, 1.0);
    expect(plate.body.translation().y).toBeLessThan(t.y + 0.02);
    const mug = props.find((p) => p.label === 'Coffee mug')!;
    mug.body.setLinvel({ x: 0, y: 0, z: 0.5 }, true); // knocked: must move
    run(w, 0.2);
    expect(new THREE.Vector3().copy(mug.body.translation() as THREE.Vector3).distanceTo(mug.start.pos)).toBeGreaterThan(0.02);
  });

  it('a part reports its pose so the headset can draw it', async () => {
    const { w, parts } = await setup();
    const door = part(parts, 'Back1_Door');
    const before = door.handleWorld(new THREE.Vector3());
    door.set(1.0);
    w.forward();
    const after = door.handleWorld(new THREE.Vector3());
    expect(after.distanceTo(before)).toBeGreaterThan(0.2);
    const pose = door.pose(new THREE.Vector3(), new THREE.Quaternion());
    expect(pose.quat.angleTo(door.closed.quat)).toBeCloseTo(1.0, 3);
  });

  it('the robot grips the fridge handle in its claw and backs up: the door opens with it', async () => {
    const scene = kitchen.clone(true);
    const meta = readSceneMeta(scene);
    const robot = new MjRobot(robotModel.clone(true));
    const w = await MjWorld.create(buildWorldXml(meta, robot.buildXml(new THREE.Vector3(1.7, 0, -1.28))));
    worlds.push(w);
    robot.attach(w);
    const door = mjParts(w, meta).find((p) => p.label === 'Fridge door')!;
    const drive = (seconds: number, cmd: Partial<RobotCommand> = {}) => {
      const c = { ...zeroCommand(), ...cmd };
      for (let i = 0; i < Math.round(seconds / w.timestep); i++) {
        robot.grip = { L: c.gripL, R: c.gripR };
        robot.preStep(c, w.timestep);
        w.step();
        robot.postStep();
      }
    };
    drive(0.3);
    /** from the wrist to the point between the fingertips, in the room */
    const clawOffset = robot.tcp('R').sub(robot.wristInCarriage('R').pos.clone().applyMatrix4(robot.carriageMatrix()));
    const quat = robot.wristInCarriage('R').quat.clone();
    /** move the claw's centre to p (world) in a straight line over `seconds`, the hand kept level */
    const clawTo = (p: THREE.Vector3, seconds: number, gripR = 0) => {
      const from = robot.targets.wristPos.R?.clone() ?? robot.wristInCarriage('R').pos.clone();
      const to = p.clone().sub(clawOffset).applyMatrix4(robot.carriageMatrix().invert());
      const n = Math.round(seconds / 0.02);
      for (let k = 1; k <= n; k++) {
        robot.targets.wristPos.R = from.clone().lerp(to, k / n);
        robot.targets.wristQuat.R = quat;
        drive(0.02, { gripR });
      }
    };
    const handle = door.handleWorld();
    clawTo(handle.clone().add(new THREE.Vector3(0, 0, 0.1)), 1.5); // in front of the handle, claw open
    clawTo(handle.clone().add(new THREE.Vector3(0, 0, -0.012)), 0.8); // around it
    drive(1.0, { gripR: 1 }); // squeeze
    drive(2.0, { gripR: 1, forward: -0.35, strafe: 0.12 }); // back up (drifting right with the door's swing)
    expect(deg(door.q)).toBeGreaterThan(20);
    expect(robot.tcp('R').distanceTo(door.handleWorld()), 'the handle slipped out of the claw').toBeLessThan(0.05);
    expect(robot.engaged.R, 'the arm paused (it took the door for an obstacle)').toBe(true);
  });
});
