import { describe, it, expect, beforeAll, afterEach } from 'vitest';
import * as THREE from 'three';
import { loadGlb } from './helpers/assets';
import { readSceneMeta } from '../src/physics/sceneMeta';
import { buildWorldXml } from '../src/physics/mujoco/buildWorldXml';
import { MjWorld } from '../src/physics/mujoco/MjWorld';
import { mjProps } from '../src/physics/mujoco/mjProps';
import { MjImpactMonitor } from '../src/physics/mujoco/MjImpacts';
import { MjRobot } from '../src/robot/MjRobot';
import { zeroCommand } from '../src/app/Controls';

/**
 * "Bumping into furniture adds time" (README), in the real kitchen: the robot's base slides under
 * the cupboards' toe kicks, so what meets the furniture first is often its column or its arms.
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

/** yaw that makes the robot face along (x, z) (yaw 0 faces -z) */
const facing = (x: number, z: number) => Math.atan2(-x, -z);

/** Drive straight ahead with this much stick for some seconds; how many bumps the game counts. */
async function ram(at: { x: number; z: number }, yaw: number, stick: number, seconds = 4) {
  const scene = kitchen.clone(true);
  const meta = readSceneMeta(scene);
  const robot = new MjRobot(robotModel.clone(true));
  const w = await MjWorld.create(buildWorldXml(meta, robot.buildXml(at, yaw)));
  worlds.push(w);
  robot.attach(w);
  const props = mjProps(w, meta, scene, new THREE.Group());
  const mon = new MjImpactMonitor(w, props, robot.colliderHandles());
  let bumps = 0;
  mon.onBump = () => bumps++;
  const step = (cmd = zeroCommand()) => {
    mon.sample(robot.speed, w.timestep);
    robot.preStep(cmd, w.timestep);
    w.step();
    robot.postStep();
    mon.drain();
  };
  for (let i = 0; i < 250; i++) step();
  const cmd = { ...zeroCommand(), forward: stick };
  for (let i = 0; i < Math.round(seconds / w.timestep); i++) step(cmd);
  return bumps;
}

describe('bumping into the kitchen costs time', () => {
  const island = () => {
    const s = readSceneMeta(kitchen.clone(true)).statics.find((q) => q.name.includes('Island_Top'))!;
    return { x: s.pos.x, z: s.pos.z, hx: s.hx, hz: s.hz };
  };

  it('driving at full speed into the long side of the island is a bump', async () => {
    const i = island();
    expect(await ram({ x: i.x, z: i.z + i.hz + 0.6 }, facing(0, -1), 1)).toBe(1);
  });

  it('driving at full speed into the end of the island is a bump', async () => {
    const i = island();
    expect(await ram({ x: i.x - i.hx - 0.6, z: i.z }, facing(1, 0), 1)).toBe(1);
  });

  it('driving at full speed into a wall is a bump', async () => {
    expect(await ram({ x: 0.5, z: 1.9 }, facing(0, 1), 1)).toBe(1);
  });

  it('creeping up to the island is not', async () => {
    const i = island();
    expect(await ram({ x: i.x, z: i.z + i.hz + 0.6 }, facing(0, -1), 0.3, 6)).toBe(0);
  });
});
