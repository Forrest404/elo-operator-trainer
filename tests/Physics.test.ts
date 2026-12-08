import { describe, it, expect, beforeAll } from 'vitest';
import * as THREE from 'three';
import { initRapier, createWorld, RAPIER, PROP_GROUPS } from '../src/physics/Physics';
import { loadPhysicsFromScene } from '../src/physics/ColliderLoader';
import { ImpactMonitor } from '../src/physics/Impacts';
import { Robot } from '../src/robot/Robot';
import { zeroCommand } from '../src/app/Controls';
import { inZone } from '../src/task/CleanupTask';
import { loadGlb } from './helpers/assets';
import { ROBOT, CART } from '../src/config';
import { sidedAngles } from '../src/robot/ArmIK';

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

const pos = (b: { translation(): { x: number; y: number; z: number } }) => new THREE.Vector3().copy(b.translation() as THREE.Vector3);
const speed = (b: { linvel(): { x: number; y: number; z: number } }) => new THREE.Vector3().copy(b.linvel() as THREE.Vector3).length();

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
    let authored = 0;
    kitchen.traverse((o) => void (o.name.startsWith('COL_') && authored++));
    expect(authored).toBeGreaterThan(500);
    expect(world.colliders.len()).toBe(authored); // every COL_* empty authored in Blender (doors and drawers stay shut, fixed)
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

  it('a full trigger holds a 370 g can by friction; a light press that barely touches it lets it slip', () => {
    for (const [trigger, held] of [[1.0, true], [0.45, false]] as const) {
      const { world, robot } = setup();
      run(world, robot, 0.5); // open
      robot.root.updateMatrixWorld(true);
      const tcp = robot.j.TCP_R.getWorldPosition(new THREE.Vector3());
      const can = addCan(world, tcp, 0.37);
      can.setGravityScale(0, true); // hold it in place while the jaws close
      const cmd = { ...zeroCommand(), gripR: trigger };
      run(world, robot, 1.0, cmd);
      can.setGravityScale(1, true);
      const y0 = pos(can).y;
      run(world, robot, 1.5, cmd);
      const fell = y0 - pos(can).y;
      if (held) expect(fell, 'can slipped with the trigger fully pressed').toBeLessThan(0.01);
      else expect(fell, 'can did not slip with a light press').toBeGreaterThan(0.05);
    }
  });

  it('the trigger sets how far the claw closes: half press = half closed, and it holds there', () => {
    const G = ROBOT.gripper;
    for (const t of [0, 0.25, 0.5, 0.75, 1]) {
      const { world, robot } = setup();
      run(world, robot, 0.6, { ...zeroCommand(), gripR: t });
      run(world, robot, 1.0, { ...zeroCommand(), gripR: t });
      const expected = G.travel + (G.closed - G.travel) * t;
      expect(robot.state.jaw.R, `trigger ${t}`).toBeCloseTo(expected, 2);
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

  const ALL = new Set(['column', 'torso', 'head', 'L', 'R'] as const);
  const fixedBox = (world: RAPIER.World, c: [number, number, number], h: [number, number, number]) =>
    world.createCollider(RAPIER.ColliderDesc.cuboid(...h).setTranslation(...c));

  it('an arm pushed down into a table stops at the table surface', () => {
    const { world, robot } = setup();
    robot.state.arm.R = sidedAngles(ROBOT.restArm, 'R'); // forearms forward, hands above table height
    robot.state.arm.L = sidedAngles(ROBOT.restArm, 'L');
    fixedBox(world, [0, 0.73, -0.55], [0.6, 0.02, 0.5]); // table top 0.75 m high, front edge 5 cm in front of the robot's centre
    run(world, robot, 0.3);
    expect(robot.hits(ALL)).toBe(false);
    robot.root.updateMatrixWorld(true);
    const C = robot.carriageMatrix().invert();
    robot.targets.wristPos.R = new THREE.Vector3(0.27, 0.62, -0.22).applyMatrix4(C); // reachable, but 13 cm under the table top
    robot.targets.wristQuat.R = robot.geo.wristRestQuat.R.clone();
    run(world, robot, 2.0);
    expect(robot.blocked.R || !robot.engaged.R, 'arm should be pressed on the table (or paused there)').toBe(true);
    expect(robot.depth(new Set(['R']))).toBeLessThan(0.003); // resting on the table (contact skin), never inside it
    const wrist = robot.j.JNT_WristYaw_R.getWorldPosition(new THREE.Vector3());
    expect(wrist.y).toBeGreaterThan(0.75);
    expect(wrist.y).toBeLessThan(0.85); // but it did come down onto the table
    expect(wrist.z).toBeLessThan(-0.05); // and it is above the table, not beside it
  });

  it('a claw pointed down at a table stops with its jaw tips on the surface, not through it', () => {
    const { world, robot } = setup();
    robot.state.arm.R = sidedAngles(ROBOT.restArm, 'R');
    robot.state.arm.L = sidedAngles(ROBOT.restArm, 'L');
    fixedBox(world, [0, 0.73, -0.55], [0.6, 0.02, 0.5]); // table top at 0.75 m
    run(world, robot, 0.3);
    robot.root.updateMatrixWorld(true);
    const C = robot.carriageMatrix().invert();
    // fingers pointing straight down, wrist 10 cm above the table: the jaws (~19 cm long) would go 9 cm into it
    robot.targets.wristPos.R = new THREE.Vector3(0.27, 0.85, -0.45).applyMatrix4(C);
    robot.targets.wristQuat.R = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -Math.PI / 2).multiply(robot.geo.wristRestQuat.R);
    run(world, robot, 2.0);
    for (const f of ['A', 'B']) {
      const tip = robot.j[`JNT_Finger${f}_R`].localToWorld(new THREE.Vector3(0, -0.092, 0));
      expect(tip.y, `jaw ${f} tip went into the table`).toBeGreaterThan(0.74);
    }
    // the claw did reach the table (stopped on it, not far above it)
    const tipA = robot.j.JNT_FingerA_R.localToWorld(new THREE.Vector3(0, -0.092, 0));
    expect(tipA.y).toBeLessThan(0.78);
  });

  it('driving into a table edge stops the robot when its column reaches the table', () => {
    const { world, robot } = setup();
    fixedBox(world, [0, 0.73, -1.2], [0.8, 0.02, 0.5]); // top only (base fits under it), edge at z = -0.7
    run(world, robot, 3.0, { ...zeroCommand(), forward: 1 });
    expect(robot.hits(ALL)).toBe(false);
    const z = pos(robot.base).z;
    expect(z).toBeLessThan(-0.2); // drove up to the table
    expect(z).toBeGreaterThan(-0.7); // the column did not pass the edge
  });

  it('the hip leans forward on request, but stops when the torso meets a wall cabinet', () => {
    const free = setup();
    free.robot.targets.hip = 0.6;
    run(free.world, free.robot, 1.5);
    expect(free.robot.state.hip).toBeCloseTo(0.6, 2);

    const { world, robot } = setup();
    fixedBox(world, [0, 1.3, -0.5], [0.6, 0.35, 0.15]); // cabinet face at z = -0.35
    robot.targets.hip = 0.6;
    run(world, robot, 1.5);
    expect(robot.blocked.body).toBe(true);
    expect(robot.state.hip).toBeGreaterThan(0.05);
    expect(robot.state.hip).toBeLessThan(0.55);
    expect(robot.hits(ALL)).toBe(false);
  });

  it('leaning forward while a hand rests on the table: the hip still leans, and the hand stays on the table, not in it', () => {
    const { world, robot } = setup();
    robot.state.arm.R = sidedAngles(ROBOT.restArm, 'R');
    robot.state.arm.L = sidedAngles(ROBOT.restArm, 'L');
    fixedBox(world, [0, 0.73, -0.75], [0.6, 0.02, 0.5]); // table top 0.75 m, front edge 25 cm ahead
    run(world, robot, 0.3);
    robot.root.updateMatrixWorld(true);
    const C = robot.carriageMatrix().invert();
    robot.targets.wristPos.R = new THREE.Vector3(0.27, 0.7, -0.4).applyMatrix4(C); // pressed down onto the table
    robot.targets.wristQuat.R = robot.geo.wristRestQuat.R.clone();
    run(world, robot, 2.0);
    let worst = 0;
    robot.targets.hip = 0.45; // ~26 degrees
    for (let i = 0; i < 3 * 120; i++) {
      run(world, robot, 1 / 120);
      worst = Math.max(worst, robot.depth(ALL));
    }
    expect(robot.state.hip).toBeGreaterThan(0.35);
    const wrist = robot.j.JNT_WristYaw_R.getWorldPosition(new THREE.Vector3());
    expect(wrist.y, 'the hand stays on the table top').toBeLessThan(0.84);
    expect(worst, 'nothing may sink into the table while leaning').toBeLessThan(0.006);
  });

  it('with a claw pressed against a cabinet side, driving or turning into it never pushes the claw in', () => {
    for (const cmd of [{ turn: -1 }, { turn: 1 }, { forward: 1 }, { forward: 0.4, strafe: 0.6, turn: -0.6 }]) {
      const { world, robot } = setup();
      robot.state.arm.R = sidedAngles(ROBOT.restArm, 'R');
      robot.state.arm.L = sidedAngles(ROBOT.restArm, 'L');
      fixedBox(world, [0.45, 0.9, -0.85], [0.2, 0.3, 0.2]); // a tall cabinet in front of the right hand only, face at z = -0.65
      run(world, robot, 0.3);
      robot.root.updateMatrixWorld(true);
      const C = robot.carriageMatrix().invert();
      robot.targets.wristPos.R = new THREE.Vector3(0.3, 0.95, -0.75).applyMatrix4(C); // reaching through the cabinet face
      robot.targets.wristQuat.R = robot.geo.wristRestQuat.R.clone();
      run(world, robot, 1.5);
      let worst = 0;
      for (let i = 0; i < 3 * 120; i++) {
        run(world, robot, 1 / 120, { ...zeroCommand(), ...cmd });
        worst = Math.max(worst, robot.depth(ALL));
      }
      expect(worst, `command ${JSON.stringify(cmd)}`).toBeLessThan(0.0025);
    }
  });

  it('items gripped by the claw stay in it while the arm lifts and carries them (none fly off)', () => {
    for (const label of ['Soda can', 'Apple', 'Mug', 'Paper ball', 'Glass']) {
      const world = createWorld();
      const k = loadPhysicsFromScene(world, kitchen.clone(true), new THREE.Group());
      const robot = new Robot(robotModel.clone(true));
      robot.buildPhysics(world, new THREE.Vector3(-0.6, 0, 1.75));
      const prop = k.props.find((p) => p.label === label)!;
      let grip = 0;
      let vmax = 0;
      const go = (s: number, watch = false) => {
        for (let i = 0; i < s * 120; i++) {
          robot.grip = { L: 0, R: grip };
          robot.preStep(zeroCommand(), 1 / 120);
          world.step();
          robot.postStep();
          if (watch) vmax = Math.max(vmax, speed(prop.body));
        }
      };
      go(0.3);
      // how high the item's centre sits when it rests on a surface
      prop.body.setTranslation({ x: 0.3, y: 0.3, z: 1.6 }, true);
      prop.body.setRotation({ x: 0, y: 0, z: 0, w: 1 }, true);
      for (let i = 0; i < 240; i++) world.step();
      const h = prop.body.translation().y;
      // a small stand under the open claw, the item centred between the jaws
      robot.root.updateMatrixWorld(true);
      const tcp = robot.j.TCP_R.getWorldPosition(new THREE.Vector3());
      fixedBox(world, [tcp.x, tcp.y - h - 0.02, tcp.z - 0.02], [0.12, 0.02, 0.12]);
      prop.body.setTranslation({ x: tcp.x, y: tcp.y + 0.002, z: tcp.z }, true);
      prop.body.setRotation({ x: 0, y: 0, z: 0, w: 1 }, true);
      prop.body.setLinvel({ x: 0, y: 0, z: 0 }, true);
      prop.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
      go(1.0);
      grip = 1;
      go(1.0);
      const w = robot.wristInCarriage('R');
      robot.targets.wristPos.R = w.pos.clone().add(new THREE.Vector3(0, 0.2, 0)); // lift 20 cm
      robot.targets.wristQuat.R = w.quat.clone();
      go(2.5, true);
      robot.targets.wristPos.R = robot.targets.wristPos.R.clone().add(new THREE.Vector3(-0.15, 0, 0.1)); // carry it
      go(2.5, true);
      robot.root.updateMatrixWorld(true);
      const held = robot.j.TCP_R.getWorldPosition(new THREE.Vector3()).distanceTo(pos(prop.body));
      // a carried item moves with the hand; flung = faster than the hand itself can go
      expect(vmax, `${label} was flung`).toBeLessThan(CART.speed + 0.2);
      expect(held, `${label} is no longer in the claw`).toBeLessThan(0.05);
    }
  });

  it('arm joints never move faster than their motors allow, even when the target jumps', () => {
    const { world, robot } = setup();
    robot.state.arm.R = sidedAngles(ROBOT.restArm, 'R');
    run(world, robot, 0.2);
    robot.root.updateMatrixWorld(true);
    const C = robot.carriageMatrix().invert();
    // operator's hand teleports 60 cm up and out (e.g. tracking glitch / fast swing)
    robot.targets.wristPos.R = new THREE.Vector3(0.6, 1.4, -0.2).applyMatrix4(C);
    robot.targets.wristQuat.R = new THREE.Quaternion().setFromEuler(new THREE.Euler(1.2, 0.8, -0.5));
    const M = ROBOT.arm.motor;
    const lim = { pitch: M.shoulder, abd: M.shoulder, elbow: M.elbow, roll: M.wrist, wristPitch: M.wrist, wristYaw: M.wrist };
    let prev = { ...robot.state.arm.R };
    let prevV: Record<string, number> = { pitch: 0, abd: 0, elbow: 0, roll: 0, wristPitch: 0, wristYaw: 0 };
    let wristPrev = robot.j.JNT_WristYaw_R.getWorldPosition(new THREE.Vector3());
    let maxWristSpeed = 0;
    for (let i = 0; i < 240; i++) {
      run(world, robot, 1 / 120);
      const a = robot.state.arm.R;
      for (const k of Object.keys(lim) as (keyof typeof lim)[]) {
        const v = (a[k] - prev[k]) * 120;
        expect(Math.abs(v), `${k} speed`).toBeLessThanOrEqual(lim[k].vmax + 1e-6);
        expect(Math.abs(v - prevV[k]) * 120, `${k} accel`).toBeLessThanOrEqual(lim[k].amax * 1.01 + 1e-6);
        prevV[k] = v;
      }
      prev = { ...a };
      const w = robot.j.JNT_WristYaw_R.getWorldPosition(new THREE.Vector3());
      maxWristSpeed = Math.max(maxWristSpeed, w.distanceTo(wristPrev) * 120);
      wristPrev = w;
    }
    expect(maxWristSpeed).toBeLessThan(1.2); // the hand never flicks (m/s)
  });

  it('a paused arm waits, then resumes when the operator puts their hand back on it', () => {
    const { world, robot } = setup();
    robot.state.arm.R = sidedAngles(ROBOT.restArm, 'R');
    robot.state.arm.L = sidedAngles(ROBOT.restArm, 'L');
    fixedBox(world, [0, 0.73, -0.55], [0.6, 0.02, 0.5]);
    run(world, robot, 0.3);
    robot.root.updateMatrixWorld(true);
    const C = robot.carriageMatrix().invert();
    robot.targets.wristQuat.R = robot.geo.wristRestQuat.R.clone();
    robot.targets.wristPos.R = new THREE.Vector3(0.27, 0.5, -0.5).applyMatrix4(C); // deep under the table
    run(world, robot, 2.0);
    expect(robot.engaged.R).toBe(false);
    const held = robot.j.JNT_WristYaw_R.getWorldPosition(new THREE.Vector3());
    // operator waves their hand around somewhere else: the arm stays put
    robot.targets.wristPos.R = new THREE.Vector3(0.5, 1.3, 0.2).applyMatrix4(C);
    run(world, robot, 1.0);
    expect(robot.j.JNT_WristYaw_R.getWorldPosition(new THREE.Vector3()).distanceTo(held)).toBeLessThan(0.005);
    // operator puts their hand back on the robot's hand: it follows again
    const w0 = robot.wristInCarriage('R');
    const w = { pos: w0.pos.clone(), quat: w0.quat.clone() }; // (returned vectors are reused)
    robot.targets.wristPos.R = w.pos.clone();
    robot.targets.wristQuat.R = w.quat.clone();
    run(world, robot, 0.1);
    expect(robot.engaged.R).toBe(true);
    robot.targets.wristPos.R = w.pos.clone().add(new THREE.Vector3(0, 0.15, 0));
    run(world, robot, 1.5);
    expect(robot.wristInCarriage('R').pos.y).toBeGreaterThan(w.pos.y + 0.12);
  });

  it('the gripper closes at servo speed instead of snapping shut', () => {
    const { world, robot } = setup();
    run(world, robot, 1.0); // fully open
    let t = 0;
    const cmd = { ...zeroCommand(), gripR: 1 };
    while (robot.state.jaw.R > -0.005 && t < 3) {
      run(world, robot, 1 / 120, cmd);
      t += 1 / 120;
    }
    expect(t).toBeGreaterThan(0.45);
    expect(t).toBeLessThan(1.0);
  });

  it('the hands can meet in the middle in front of the chest and touch, without passing through each other', () => {
    const { world, robot } = setup();
    robot.state.arm.R = sidedAngles(ROBOT.restArm, 'R');
    robot.state.arm.L = sidedAngles(ROBOT.restArm, 'L');
    run(world, robot, 0.3);
    robot.root.updateMatrixWorld(true);
    const C = robot.carriageMatrix().invert();
    const toC = (x: number, y: number, z: number) => new THREE.Vector3(x, y, z).applyMatrix4(C);
    for (const sd of ['L', 'R'] as const) robot.targets.wristQuat[sd] = robot.geo.wristRestQuat[sd].clone();
    const tcp = (sd: 'L' | 'R') => robot.j[`TCP_${sd}`].getWorldPosition(new THREE.Vector3());
    // bring both hands to the middle at chest height and keep pushing past each other
    robot.targets.wristPos.R = toC(-0.08, 1.1, -0.4);
    robot.targets.wristPos.L = toC(0.08, 1.1, -0.4);
    let minDepthFree = true;
    for (let i = 0; i < 8; i++) {
      run(world, robot, 0.5);
      if (robot.clawOverlap() > 0.004) minDepthFree = false;
      expect(tcp('R').x, 'claws crossed through each other').toBeGreaterThan(tcp('L').x);
    }
    expect(robot.clawGap(), 'claws did not touch').toBeLessThan(0.005);
    expect(minDepthFree, 'claws pushed into each other').toBe(true);
  });

  it('an arm swung inward is stopped by the robot’s own torso', () => {
    const { world, robot } = setup(); // arms hanging straight down beside the torso
    run(world, robot, 0.3);
    robot.root.updateMatrixWorld(true);
    const C = robot.carriageMatrix().invert();
    robot.targets.wristQuat.R = robot.wristInCarriage('R').quat.clone();
    // ask the right hand to go through the middle of the hip/torso
    robot.targets.wristPos.R = new THREE.Vector3(-0.1, 0.75, 0).applyMatrix4(C);
    const target = robot.targets.wristPos.R.clone();
    run(world, robot, 3.0);
    expect(robot.depth(new Set(['R'] as const), true)).toBeLessThan(0.003); // touching at most, never inside its own body
    expect(robot.wristInCarriage('R').pos.distanceTo(target)).toBeGreaterThan(0.05); // stopped short of a target inside the hip
  });

  it('from the start pose, sliding both hands to the middle with the claws turning inward makes the claws touch', () => {
    const { world, robot } = setup();
    robot.state.arm.R = sidedAngles(ROBOT.restArm, 'R');
    robot.state.arm.L = sidedAngles(ROBOT.restArm, 'L');
    run(world, robot, 0.25);
    const restR = robot.geo.wristRest.R.clone();
    const restL = robot.geo.wristRest.L.clone();
    const Yax = new THREE.Vector3(0, 1, 0);
    const tcp = (sd: 'L' | 'R') => robot.j[`TCP_${sd}`].getWorldPosition(new THREE.Vector3());
    for (let i = 0; i < 300; i++) {
      const d = Math.min(restR.x, 0.35 * (i / 120)); // keyboard speed, stop at the middle
      const yaw = (Math.min(1, d / 0.2) * 80 * Math.PI) / 180;
      robot.targets.wristPos.R = restR.clone().add(new THREE.Vector3(-d, 0, 0));
      robot.targets.wristPos.L = restL.clone().add(new THREE.Vector3(d, 0, 0));
      robot.targets.wristQuat.R = new THREE.Quaternion().setFromAxisAngle(Yax, yaw).multiply(robot.geo.wristRestQuat.R);
      robot.targets.wristQuat.L = new THREE.Quaternion().setFromAxisAngle(Yax, -yaw).multiply(robot.geo.wristRestQuat.L);
      run(world, robot, 1 / 120);
    }
    void tcp;
    expect(robot.clawGap(), 'claws did not touch').toBeLessThan(0.005);
    expect(robot.clawOverlap(), 'claws pushed into each other').toBeLessThan(0.004);
  });

  it('a natural reach forward and inward (to a glass in front of the robot) gets there without pausing', () => {
    const { world, robot } = setup();
    robot.state.arm.R = sidedAngles(ROBOT.restArm, 'R');
    robot.state.arm.L = sidedAngles(ROBOT.restArm, 'L');
    run(world, robot, 0.25);
    robot.targets.wristQuat.L = robot.geo.wristRestQuat.L.clone();
    const start = robot.wristInCarriage('L').pos.clone();
    const goal = new THREE.Vector3(-0.106, 0.335, -0.484); // where the playtest's glass was
    for (let i = 0; i < 60; i++) {
      robot.targets.wristPos.L = start.clone().lerp(goal, (i + 1) / 60); // ~0.5 m/s, like a person
      run(world, robot, 1 / 120);
    }
    run(world, robot, 2.0);
    expect(robot.engaged.L, 'arm paused during a normal reach').toBe(true);
    expect(robot.wristInCarriage('L').pos.distanceTo(goal)).toBeLessThan(0.06);
  });
});

