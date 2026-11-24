import { describe, it, expect, beforeAll } from 'vitest';
import * as THREE from 'three';
import { initRapier, createWorld, RAPIER, PROP_GROUPS } from '../src/physics/Physics';
import { loadPhysicsFromScene, type Prop } from '../src/physics/ColliderLoader';
import { ImpactMonitor } from '../src/physics/Impacts';
import { Robot } from '../src/robot/Robot';
import { zeroCommand } from '../src/app/Controls';
import { inZone } from '../src/task/CleanupTask';
import { loadGlb } from './helpers/assets';

let kitchen: THREE.Group;
let robotModel: THREE.Group;

beforeAll(async () => {
  await initRapier();
  kitchen = await loadGlb('kitchen.glb');
  robotModel = await loadGlb('robot.glb');
});

function kitchenWorld() {
  const world = createWorld();
  const scene = kitchen.clone(true);
  const props = new THREE.Group();
  const k = loadPhysicsFromScene(world, scene, props);
  return { world, ...k };
}

const pos = (b: RAPIER.RigidBody) => new THREE.Vector3().copy(b.translation() as THREE.Vector3);
const speed = (b: RAPIER.RigidBody) => new THREE.Vector3().copy(b.linvel() as THREE.Vector3).length();

function addCan(world: RAPIER.World, p: THREE.Vector3, mass: number) {
  const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(p.x, p.y, p.z).setCcdEnabled(true));
  world.createCollider(RAPIER.ColliderDesc.cylinder(0.061, 0.033).setMass(mass).setFriction(0.45).setRestitution(0.2).setCollisionGroups(PROP_GROUPS), body);
  return body;
}

describe('kitchen physics (real kitchen.glb)', () => {
  it('loads static colliders, props and zones', () => {
    const { world, props, zones } = kitchenWorld();
    expect(props.length).toBeGreaterThanOrEqual(14);
    expect(zones.map((z) => z.name).sort()).toEqual(['Bin', 'Rack', 'Sink']);
    expect(world.colliders.len()).toBe(122); // every COL_* empty authored in Blender
    const mug = props.find((p) => p.label === 'Mug')!;
    expect(mug.body.mass()).toBeCloseTo(0.3, 3);
  });

  it('every prop settles where Blender placed it (no jitter, no falling through)', () => {
    const { world, props } = kitchenWorld();
    for (let i = 0; i < 240; i++) world.step();
    for (const p of props) {
      const drift = pos(p.body).distanceTo(p.start.pos);
      expect(drift, `${p.label} drifted ${drift.toFixed(3)} m`).toBeLessThan(0.02);
      expect(speed(p.body), `${p.label} still moving`).toBeLessThan(0.02);
    }
  });

  it('a paper ball thrown from 1 m lands in the bin and stays there', () => {
    const { world, props, zones } = kitchenWorld();
    const bin = zones.find((z) => z.name === 'Bin')!;
    const ball = props.find((p) => p.label === 'Paper ball')!;
    ball.body.setTranslation({ x: bin.center.x + 1.0, y: 1.1, z: bin.center.z }, true);
    ball.body.setLinvel({ x: -2.2, y: 1.17, z: 0 }, true);
    for (let i = 0; i < 360; i++) world.step();
    expect(inZone(pos(ball.body), bin)).toBe(true);
    expect(speed(ball.body)).toBeLessThan(0.05);
  });

  it('a can hitting the bin wall at 8 m/s does not tunnel through', () => {
    const { world, zones } = kitchenWorld();
    const bin = zones.find((z) => z.name === 'Bin')!;
    const can = addCan(world, new THREE.Vector3(bin.center.x + 0.6, 0.4, bin.center.z), 0.015);
    can.setLinvel({ x: -8, y: 0, z: 0 }, true);
    for (let i = 0; i < 120; i++) world.step();
    expect(inZone(pos(can), bin)).toBe(false);
    expect(pos(can).x).toBeGreaterThan(bin.center.x + 0.16);
  });

  it('a mug dropped from 1.2 m breaks; one set down gently does not', () => {
    const { world, props, fixed } = kitchenWorld();
    const mug = props.find((p) => p.label === 'Mug')!;
    const glass = props.find((p) => p.label === 'Glass')!;
    const broken: string[] = [];
    const mon = new ImpactMonitor(world, props, new Set(), fixed);
    mon.onBreak = (p) => broken.push(p.label);
    mug.body.setTranslation({ x: 0, y: 1.2, z: -1.0 }, true); // over open floor
    glass.body.setTranslation({ x: 0.5, y: 0.08, z: -1.0 }, true); // ~2 cm drop
    for (let i = 0; i < 240; i++) {
      mon.sample(0, 1 / 120);
      world.step(mon.events);
      mon.drain();
    }
    expect(broken).toContain('Mug');
    expect(broken).not.toContain('Glass');
  });
});

describe('robot physics (real robot.glb)', () => {
  function setup() {
    const world = createWorld();
    world.createCollider(RAPIER.ColliderDesc.cuboid(5, 0.05, 5).setTranslation(0, -0.05, 0));
    const robot = new Robot(robotModel.clone(true));
    robot.buildPhysics(world, new THREE.Vector3(0, 0, 0));
    // arms hanging straight down, grippers pointing at the floor
    for (const s of ['L', 'R'] as const) robot.state.arm[s] = { pitch: 0, abd: 0, elbow: 0, roll: 0, wristPitch: 0, wristYaw: 0 };
    return { world, robot };
  }
  const run = (world: RAPIER.World, robot: Robot, seconds: number, cmd = zeroCommand()) => {
    for (let i = 0; i < seconds * 120; i++) {
      robot.grip = { L: cmd.gripL, R: cmd.gripR };
      robot.preStep(cmd, 1 / 120);
      world.step();
      robot.postStep();
    }
  };

  it('jaws open fully when released', () => {
    const { world, robot } = setup();
    run(world, robot, 0.5);
    expect(robot.state.jaw.R).toBeGreaterThan(0.04);
  });

  it('holds a full 370 g can by friction at 20 N, and it slips out at 1.5 N', () => {
    for (const [force, held] of [[20, true], [1.5, false]] as const) {
      const { world, robot } = setup();
      run(world, robot, 0.5); // open
      robot.root.updateMatrixWorld(true);
      const tcp = robot.j.TCP_R.getWorldPosition(new THREE.Vector3());
      const can = addCan(world, tcp, 0.37);
      can.setGravityScale(0, true); // hold it in place while the jaws close
      const cmd = { ...zeroCommand(), gripR: force / 30 };
      run(world, robot, 0.4, cmd);
      can.setGravityScale(1, true);
      const y0 = pos(can).y;
      run(world, robot, 1.5, cmd);
      const fell = y0 - pos(can).y;
      if (held) expect(fell, 'can slipped while gripped at 20 N').toBeLessThan(0.01);
      else expect(fell, 'can did not slip at 1.5 N').toBeGreaterThan(0.05);
    }
  });

  it('drives forward at the commanded speed and stops at a wall', () => {
    const { world, robot } = setup();
    world.createCollider(RAPIER.ColliderDesc.cuboid(2, 1, 0.1).setTranslation(0, 1, -1.5));
    const cmd = { ...zeroCommand(), forward: 1 };
    run(world, robot, 1.0, cmd);
    expect(robot.speed).toBeGreaterThan(0.6);
    run(world, robot, 3.0, cmd);
    const z = pos(robot.base).z;
    expect(z).toBeLessThan(-1.0); // moved forward (-Z)
    expect(z).toBeGreaterThan(-1.5 + 0.1 + 0.27); // stopped by the wall, not through it
  });
});
