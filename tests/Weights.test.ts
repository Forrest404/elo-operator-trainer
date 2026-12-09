import { describe, it, expect, beforeAll, afterEach } from 'vitest';
import * as THREE from 'three';
import { loadGlb } from './helpers/assets';
import { readSceneMeta } from '../src/physics/sceneMeta';
import { buildWorldXml } from '../src/physics/mujoco/buildWorldXml';
import { MjWorld } from '../src/physics/mujoco/MjWorld';
import { mjProps } from '../src/physics/mujoco/mjProps';
import type { Prop } from '../src/physics/props';
import { MjRobot } from '../src/robot/MjRobot';
import { zeroCommand } from '../src/app/Controls';

/**
 * The weights in kitchen/objects.json as the robot meets them: light things go where they are
 * pushed, a chair does not, and a chair in the way slows the robot down where a paper ball does not.
 */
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

/** the robot on open floor between the island and the table, facing +x (to its right in the room) */
const START = { x: -1.6, z: 0.8 };
const FACING_X = -Math.PI / 2;

async function setup() {
  const scene = kitchen.clone(true);
  const meta = readSceneMeta(scene);
  const robot = new MjRobot(robotModel.clone(true));
  const w = await MjWorld.create(buildWorldXml(meta, robot.buildXml(START, FACING_X)));
  worlds.push(w);
  robot.attach(w);
  const props = mjProps(w, meta, scene, new THREE.Group());
  const step = (cmd = zeroCommand()) => {
    robot.preStep(cmd, w.timestep);
    w.step();
    robot.postStep();
  };
  return { w, robot, props, step };
}

const posOf = (p: Prop) => new THREE.Vector3().copy(p.body.translation() as THREE.Vector3);

/** Push a loose thing level with a steady force this way, at this height (or through its middle). */
function push(w: MjWorld, p: Prop, way: THREE.Vector3, newtons: number, height?: number) {
  const b = (p.body as unknown as { body: number }).body;
  const com = new THREE.Vector3(w.data.xipos[3 * b], w.data.xipos[3 * b + 1], w.data.xipos[3 * b + 2]);
  const f = way.clone().setY(0).normalize().multiplyScalar(newtons);
  const at = com.clone().setY(height ?? com.y);
  const torque = at.sub(com).cross(f);
  w.xfrc.set([f.x, 0, f.z, torque.x, torque.y, torque.z], 6 * b);
}

describe('what things weigh, as the robot meets them', () => {
  it('a steady 20 N push slides a paper ball, a can and a mug, and does not move a chair', async () => {
    const { w, props, step } = await setup();
    for (let i = 0; i < 500; i++) step(); // let everything settle
    const pick = (label: string) => props.find((p) => p.label === label)!;
    // the chair at the table's near end, with open floor behind it (-x); pushed low, where the robot's base would meet it
    const chair = props.filter((p) => p.label === 'Chair').sort((a, b) => posOf(a).x - posOf(b).x)[0];
    const things = [...['Paper ball', 'Soda can', 'Mug'].map(pick), chair];
    // the small things are on the island: pushed from its middle outwards
    const island = readSceneMeta(kitchen.clone(true)).statics.find((s) => s.name === 'Island_Top')!.pos;
    const ways = things.map((p) => (p === chair ? new THREE.Vector3(-1, 0, 0) : posOf(p).sub(island)));
    const from = things.map(posOf);
    for (let i = 0; i < 250; i++) {
      things.forEach((p, k) => push(w, p, ways[k], 20, p === chair ? 0.1 : undefined));
      step();
    }
    w.xfrc.fill(0);
    const moved = things.map((p, k) => Math.hypot(posOf(p).x - from[k].x, posOf(p).z - from[k].z));
    for (const k of [0, 1, 2]) expect(moved[k], things[k].label).toBeGreaterThan(0.05);
    expect(moved[3], 'Chair').toBeLessThan(0.01);
  });

  it('driving into a chair slows the robot; driving into a paper ball does not', async () => {
    /** how far the robot gets in 3 s at full stick, with this in the way 0.6 m ahead of its middle (or nothing) */
    const run = async (label: string | null) => {
      const { robot, props, step } = await setup();
      if (label) {
        const p = props.find((q) => q.label === label)!;
        const at = posOf(p);
        p.body.setTranslation({ x: START.x + 0.6, y: at.y, z: START.z }, true);
        p.body.setLinvel({ x: 0, y: 0, z: 0 }, true);
      }
      for (let i = 0; i < 250; i++) step();
      const x0 = robot.base.translation().x;
      const cmd = { ...zeroCommand(), forward: 1 };
      for (let i = 0; i < 1500; i++) step(cmd);
      return robot.base.translation().x - x0;
    };
    const free = await run(null);
    const ball = await run('Paper ball');
    const chair = await run('Chair');
    expect(free).toBeGreaterThan(1.0);
    expect(ball).toBeGreaterThan(free * 0.95);
    expect(chair).toBeLessThan(free * 0.8);
  });
});
