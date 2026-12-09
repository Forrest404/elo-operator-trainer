import { describe, it, expect, beforeAll, afterEach } from 'vitest';
import * as THREE from 'three';
import { loadGlb } from './helpers/assets';
import { readSceneMeta, type SceneMeta, type ShapeDef } from '../src/physics/sceneMeta';
import { buildWorldXml } from '../src/physics/mujoco/buildWorldXml';
import { MjWorld } from '../src/physics/mujoco/MjWorld';
import { mjProps } from '../src/physics/mujoco/mjProps';
import { resetProp } from '../src/physics/props';
import { MjImpactMonitor } from '../src/physics/mujoco/MjImpacts';
import { attrs, shapeGeomAttrs, vec } from '../src/physics/mujoco/mjcf';
import { MjRobot } from '../src/robot/MjRobot';
import { zeroCommand } from '../src/app/Controls';
import { BODY, CLUTCH, CART, HAPTICS, SERVO } from '../src/config';
import { inZone } from '../src/task/CleanupTask';
import { ARMS } from '../src/robot/elo/kinematics';
import { GRIPPERS } from '../src/robot/elo/gripper';
import { BODY_RANGE, BODY_REST, BODY_SPEED } from '../src/robot/elo/body';
import { TOP } from '../src/robot/elo/kiwi';
import { JOINT_INDEX, SIDES, WHEELS, type Side } from '../src/robot/elo/model';
import { motorOf } from '../src/robot/elo/motors';

let kitchen: THREE.Group;
let robotModel: THREE.Group;
beforeAll(async () => {
  kitchen = await loadGlb('kitchen.glb');
  robotModel = await loadGlb('robot.glb');
});

const DT = 0.002;
/** every world a test creates is freed afterwards (MuJoCo memory lives outside the JS heap) */
const worlds: MjWorld[] = [];
afterEach(() => {
  while (worlds.length) worlds.pop()!.dispose();
  CLUTCH.enabled = false; // the default: arms always follow
});
type Vec3 = [number, number, number];
const shape = (kind: 'box' | 'cyl' | 'ball', c: Vec3, dims: { hx?: number; hy?: number; hz?: number; r?: number; hh?: number }, name = 'box', friction = 0.5): ShapeDef => ({
  kind, hx: dims.hx ?? 0, hy: dims.hy ?? 0, hz: dims.hz ?? 0, r: dims.r ?? 0, hh: dims.hh ?? 0, volume: 1,
  pos: new THREE.Vector3(...c), quat: new THREE.Quaternion(), friction, restitution: 0, name,
});
const box = (c: Vec3, h: Vec3, name = 'box') => shape('box', c, { hx: h[0], hy: h[1], hz: h[2] }, name);
const FLOOR = () => box([0, -0.05, 0], [5, 0.05, 5], 'floor');
/** a table whose top is 0.75 m up, starting 0.3 m in front of the robot's centre: the base goes under it, the column does not */
const TABLE = (z = -0.8) => box([0, 0.73, z], [0.6, 0.02, 0.5], 'table');
/**
 * A free-floating test can (cylinder, Y up). It starts weightless (gravcomp = 1, "held in place")
 * so a test can close the claw on it first; set model.body_gravcomp[body] = 0 to let go. (MuJoCo
 * only applies gravity compensation if some body has it when the model is compiled.)
 */
const canXml = (name: string, p: THREE.Vector3, mass: number, r = 0.033) =>
  `<body name="${name}" pos="${vec(p.x, p.y, p.z)}" gravcomp="1"><freejoint/><geom ${attrs({
    ...shapeGeomAttrs(shape('cyl', [0, 0, 0], { r, hh: 0.061 })), mass, friction: vec(0.45, 0.005, 0.0002), condim: 4,
  })}/></body>`;

interface Setup {
  statics?: ShapeDef[];
  kitchen?: boolean;
  spawn?: THREE.Vector3;
  /** 'rest' (the default): hands out in front. 'down': hanging straight down, as the CAD draws them */
  arms?: 'down' | 'rest';
  extra?: string;
}
const DOWN = [0, 0, 0, 0, 0, 0, 0];
async function setup(o: Setup = {}) {
  const robot = new MjRobot(robotModel.clone(true));
  const scene = kitchen.clone(true);
  const meta: SceneMeta = o.kitchen ? readSceneMeta(scene) : { statics: [FLOOR()], props: [], parts: [], zones: [], spawn: new THREE.Vector3() };
  meta.statics.push(...(o.statics ?? []));
  const rx = robot.buildXml(o.spawn ?? new THREE.Vector3());
  const w = await MjWorld.create(buildWorldXml(meta, { ...rx, worldbody: rx.worldbody + (o.extra ?? '') }));
  worlds.push(w);
  robot.attach(w);
  if (o.arms === 'down') for (const s of SIDES) robot.setArmPose(s, DOWN);
  const props = o.kitchen ? mjProps(w, meta, scene, new THREE.Group()) : [];
  return { w, robot, meta, props };
}
const run = (w: MjWorld, robot: MjRobot, seconds: number, cmd = zeroCommand(), each?: () => void) => {
  for (let i = 0; i < Math.round(seconds / DT); i++) {
    robot.grip = { L: cmd.gripL, R: cmd.gripR };
    robot.preStep(cmd, DT);
    w.step();
    robot.postStep();
    each?.();
  }
};
const pos = (b: { translation(): { x: number; y: number; z: number } }) => new THREE.Vector3().copy(b.translation() as THREE.Vector3);
const speed = (b: { linvel(): { x: number; y: number; z: number } }) => new THREE.Vector3().copy(b.linvel() as THREE.Vector3).length();
const ALL = new Set(['column', 'torso', 'head', 'L', 'R'] as const);
const ONLY = (s: Side) => new Set([s] as const);
/** a point in the room, as the carriage frame has it */
const toC = (robot: MjRobot, x: number, y: number, z: number) => new THREE.Vector3(x, y, z).applyMatrix4(robot.carriageMatrix().invert());
/** where a wrist is in the room */
const wristAt = (robot: MjRobot, s: Side) => robot.wristInCarriage(s).pos.clone().applyMatrix4(robot.carriageMatrix());
const wristNow = (robot: MjRobot, s: Side) => robot.wristInCarriage(s).pos.clone();
const restQuat = (robot: MjRobot, s: Side) => robot.geo.wristRestQuat[s].clone();
/** the resting hand turned so the claw points straight down */
const clawDown = (robot: MjRobot, s: Side) => new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -Math.PI / 2).multiply(robot.geo.wristRestQuat[s]);
const upright = (robot: MjRobot) => {
  const r = robot.base.rotation();
  return new THREE.Vector3(0, 1, 0).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w)).y;
};
/** the trigger position at which a claw stopped at this opening (m) starts to count as squeezing */
const firstTouch = (stopped: number) => 1 - (stopped - 2 * HAPTICS.touch) / GRIPPERS.R.widest;

describe('MuJoCo kitchen (real kitchen.glb)', () => {
  it('builds every Blender collider, prop and zone; masses are real', async () => {
    const { w, props, meta } = await setup({ kitchen: true });
    expect(props.length).toBeGreaterThanOrEqual(14);
    expect(meta.zones.map((z) => z.name).sort()).toEqual(['Bin', 'Rack', 'Sink']);
    let authored = 0;
    kitchen.traverse((o) => void (o.name.startsWith('COL_') && authored++));
    expect(authored).toBeGreaterThan(500);
    const shapes = (l: { shapes: unknown[] }[]) => l.reduce((a, p) => a + p.shapes.length, 0);
    expect(meta.statics.length + shapes(meta.props) + shapes(meta.parts)).toBe(authored); // every COL_* shape authored in Blender
    expect(props.find((p) => p.label === 'Mug')!.body.mass()).toBeCloseTo(0.33, 3); // kitchen/objects.json
    expect(props.find((p) => p.label === 'Chair')!.body.mass()).toBeCloseTo(6, 3);
    void w;
  });

  it('every prop settles where Blender placed it (no jitter, no falling through)', async () => {
    const { w, props, robot } = await setup({ kitchen: true, spawn: new THREE.Vector3(-0.6, 0, 1.0) });
    run(w, robot, 2.0);
    for (const p of props) {
      const drift = pos(p.body).distanceTo(p.start.pos);
      expect(drift, `${p.label} drifted ${drift.toFixed(3)} m`).toBeLessThan(0.02);
      expect(speed(p.body), `${p.label} still moving`).toBeLessThan(0.02);
    }
  });

  it('woken up as Start does, nothing moves: no prop starts inside anything else', async () => {
    // props start asleep, so one placed partly inside something stays put until it is woken
    const { w, props, robot } = await setup({ kitchen: true, spawn: new THREE.Vector3(-0.6, 0, 1.0) });
    run(w, robot, 0.5);
    props.forEach(resetProp);
    run(w, robot, 2.0);
    const moved = props.map((p) => [p.label, pos(p.body).distanceTo(p.start.pos)] as const).filter(([, d]) => d > 0.02);
    expect(moved.map(([l, d]) => `${l} ${d.toFixed(2)} m`)).toEqual([]);
  });

  it('the robot stands at its starting place in the kitchen touching nothing', async () => {
    const start = readSceneMeta(kitchen.clone(true)).spawn;
    const { w, robot } = await setup({ kitchen: true, spawn: start });
    run(w, robot, 1.0);
    expect(robot.depth(new Set(['base', 'column', 'torso', 'head', 'L', 'R'] as const))).toBe(0);
    const p = pos(robot.base);
    expect(Math.hypot(p.x - start.x, p.z - start.z)).toBeLessThan(0.003);
  });

  it('a paper ball thrown from 1 m lands in the bin and stays there', async () => {
    const { w, props, meta, robot } = await setup({ kitchen: true, spawn: new THREE.Vector3(-0.6, 0, 1.0) });
    const bin = meta.zones.find((z) => z.name === 'Bin')!;
    const ball = props.find((p) => p.label === 'Paper ball')!;
    ball.body.setTranslation({ x: bin.center.x + 1.0, y: 1.1, z: bin.center.z }, true);
    ball.body.setLinvel({ x: -2.2, y: 1.17, z: 0 }, true);
    run(w, robot, 3.0);
    expect(inZone(pos(ball.body), bin)).toBe(true);
    expect(speed(ball.body)).toBeLessThan(0.05);
  });

  it('a can hitting the bin wall at 8 m/s does not tunnel through', async () => {
    const meta = readSceneMeta(kitchen.clone(true));
    const bin = meta.zones.find((z) => z.name === 'Bin')!;
    const start = new THREE.Vector3(bin.center.x + 0.6, 0.4, bin.center.z);
    const { w, robot } = await setup({ kitchen: true, spawn: new THREE.Vector3(-0.6, 0, 1.0), extra: canXml('testcan', start, 0.015) });
    const can = w.freeBody('testcan');
    w.model.body_gravcomp[can.body] = 0;
    can.setLinvel({ x: -8, y: 0, z: 0 });
    run(w, robot, 1.0);
    expect(inZone(pos(can), bin)).toBe(false);
    expect(pos(can).x).toBeGreaterThan(bin.center.x + 0.16);
  });

  it('a mug dropped from 1.2 m breaks; one set down gently does not', async () => {
    const { w, props, robot } = await setup({ kitchen: true, spawn: new THREE.Vector3(-0.6, 0, 1.0) });
    const mug = props.find((p) => p.label === 'Mug')!;
    const glass = props.find((p) => p.label === 'Glass')!;
    const broken: string[] = [];
    const mon = new MjImpactMonitor(w, props, robot.colliderHandles());
    mon.onBreak = (p) => broken.push(p.label);
    mug.body.setTranslation({ x: 0, y: 1.2, z: -1.0 }, true); // over open floor
    glass.body.setTranslation({ x: 0.5, y: 0.08, z: -1.0 }, true); // ~2 cm drop
    for (let i = 0; i < 1000; i++) {
      mon.sample(0, DT);
      robot.preStep(zeroCommand(), DT);
      w.step();
      robot.postStep();
      mon.drain();
    }
    expect(broken).toContain('Mug');
    expect(broken).not.toContain('Glass');
  });
});

describe('the robot in the physics: standing, driving, lifting, looking', () => {
  it('stands still on its wheels and holds its pose; parts never touch each other at rest', async () => {
    const { w, robot } = await setup();
    run(w, robot, 2.0);
    const p = pos(robot.base);
    expect(Math.hypot(p.x, p.z)).toBeLessThan(0.002);
    expect(Math.abs(robot.yaw)).toBeLessThan(0.002);
    expect(robot.depth(ALL, true)).toBe(0);
    for (const s of SIDES) robot.arm(s).forEach((v, k) => expect(Math.abs(v - ARMS[s].rest[k]), `${s} joint ${k + 1}`).toBeLessThan(0.03));
    expect(Math.abs(robot.state.lift - BODY.lift.rest)).toBeLessThan(0.002);
    expect(Math.abs(robot.state.lean)).toBeLessThan(0.02);
    expect(upright(robot)).toBeGreaterThan(0.9999);
  });

  it('drives forward at its top speed and stops at a wall', async () => {
    const { w, robot } = await setup({ arms: 'down', statics: [box([0, 1, -1.5], [2, 1, 0.1], 'wall')] });
    const cmd = { ...zeroCommand(), forward: 1 };
    run(w, robot, 1.5, cmd);
    expect(robot.speed).toBeGreaterThan(TOP.forward * 0.9);
    expect(robot.speed).toBeLessThan(TOP.forward * 1.05);
    expect(robot.blocked.base).toBe(false);
    run(w, robot, 3.0, cmd);
    const z = pos(robot.base).z;
    expect(z).toBeLessThan(-1.0);
    expect(z, 'the shell went into the wall').toBeGreaterThan(-1.4 + 0.274 - 0.004);
    expect(robot.blocked.base).toBe(true);
    // held there, wheels spinning: it shudders but goes nowhere
    // (with both driving wheels spinning nothing holds it straight, so it drifts along the wall a little)
    const there = pos(robot.base);
    run(w, robot, 1.0, cmd);
    expect(Math.abs(pos(robot.base).z - there.z), 'it moved into or away from the wall').toBeLessThan(0.002);
    expect(pos(robot.base).distanceTo(there), 'it slid off along the wall').toBeLessThan(0.03);
    expect(robot.blocked.base).toBe(true);
    expect(upright(robot)).toBeGreaterThan(0.9999);
  });

  it('goes sideways and turns on the spot as the sticks ask, and its wheels are seen to turn', async () => {
    const { w, robot } = await setup();
    run(w, robot, 2.0, { ...zeroCommand(), strafe: 1 });
    const v = robot.base.linvel();
    expect(v.x).toBeGreaterThan(TOP.sideways * 0.9);
    expect(Math.abs(v.z)).toBeLessThan(0.03);
    expect(Math.abs(robot.q[JOINT_INDEX[WHEELS[0]]]), 'the front wheel has not turned').toBeGreaterThan(3);
    run(w, robot, 1.5);
    expect(robot.speed).toBeLessThan(0.01);
    const before = robot.yaw;
    run(w, robot, 1.0, { ...zeroCommand(), turn: 1 });
    expect(robot.yaw - before, 'a push of the stick to the left turns it left').toBeGreaterThan(0.5);
    expect(robot.base.angvel().y).toBeGreaterThan(TOP.turn * 0.9);
  });

  it('the lift rises at its own speed while its button is held, stops when it is let go, and stops at the top', async () => {
    const { w, robot } = await setup();
    const from = robot.state.lift;
    run(w, robot, 2.0, { ...zeroCommand(), shaft: 1 });
    const rose = robot.state.lift - from;
    expect(rose).toBeGreaterThan(BODY_SPEED.lift * 2 * 0.8);
    expect(rose).toBeLessThan(BODY_SPEED.lift * 2 * 1.02);
    run(w, robot, 1.0);
    const held = robot.state.lift;
    run(w, robot, 1.0);
    expect(Math.abs(robot.state.lift - held), 'it kept moving after the button was let go').toBeLessThan(0.0005);
    run(w, robot, 0.5, { ...zeroCommand(), shaft: -1 });
    expect(robot.state.lift).toBeLessThan(held - 0.008);
    run(w, robot, 16, { ...zeroCommand(), shaft: 1 });
    expect(robot.state.lift).toBeGreaterThan(BODY_RANGE.lift[1] - 0.003);
    expect(robot.state.lift).toBeLessThanOrEqual(BODY_RANGE.lift[1] + 0.001);
    expect(robot.targets.lift, 'the lift was asked past its end').toBeLessThanOrEqual(BODY_RANGE.lift[1]);
  });

  it('the head turns and nods to where the operator looks, within the neck’s limits', async () => {
    const { w, robot } = await setup();
    robot.targets.pan = 0.6;
    robot.targets.tilt = -0.3;
    run(w, robot, 1.0);
    expect(robot.state.pan).toBeCloseTo(0.6, 1);
    expect(robot.state.tilt).toBeCloseTo(-0.3, 1);
    robot.targets.pan = 3;
    robot.targets.tilt = 2;
    run(w, robot, 2.0);
    expect(robot.state.pan).toBeLessThan(BODY_RANGE.pan[1] + 0.02);
    expect(robot.state.pan).toBeGreaterThan(BODY_RANGE.pan[1] - 0.05);
    expect(robot.state.tilt).toBeLessThan(BODY_RANGE.tilt[1] + 0.02);
    expect(robot.blocked.body, 'looking round is not being blocked').toBe(false);
  });

  it('a hand pose, a lean or a stick value that is not a number never reaches the motors: the robot holds, and carries on when the numbers are good again', async () => {
    // one such number in a motor command makes MuJoCo drop every command, and the robot folds up
    const { w, robot } = await setup();
    run(w, robot, 0.5);
    const lift = robot.state.lift;
    const arm = [...robot.arm('R')];
    robot.targets.wristPos.R = new THREE.Vector3(NaN, NaN, NaN);
    robot.targets.wristQuat.R = robot.geo.wristRestQuat.R.clone();
    robot.targets.lean = NaN;
    robot.targets.pan = NaN;
    robot.grip = { L: 0, R: NaN };
    run(w, robot, 0.5, { ...zeroCommand(), forward: NaN, shaft: NaN });
    expect([...w.ctrl].every(Number.isFinite), 'every motor command is a number').toBe(true);
    expect(robot.q.every(Number.isFinite)).toBe(true);
    expect(robot.state.lift).toBeCloseTo(lift, 2);
    robot.arm('R').forEach((a, k) => expect(a, `arm joint ${k + 1}`).toBeCloseTo(arm[k], 1));
    expect(robot.speed).toBeLessThan(0.01);
    const target = robot.geo.wristRest.R.clone().add(new THREE.Vector3(0, 0.08, 0));
    robot.targets.wristPos.R = target;
    robot.targets.lean = 0;
    robot.targets.pan = 0;
    robot.grip = { L: 0, R: 0 };
    run(w, robot, 1.5, { ...zeroCommand(), shaft: 1 });
    expect(robot.state.lift).toBeGreaterThan(lift + 0.03);
    expect(robot.wristInCarriage('R').pos.distanceTo(target)).toBeLessThan(0.02);
  });

  it('reset puts the robot back where it started, at rest, asking for nothing', async () => {
    const { w, robot } = await setup({ spawn: new THREE.Vector3(0.4, 0, -0.3) });
    robot.targets.lean = 0.4;
    robot.targets.pan = 0.5;
    robot.targets.wristPos.R = wristNow(robot, 'R').add(new THREE.Vector3(0, 0.15, -0.05));
    robot.targets.wristQuat.R = restQuat(robot, 'R');
    run(w, robot, 2.0, { ...zeroCommand(), forward: 1, turn: 0.5, shaft: 1, gripR: 1 });
    expect(pos(robot.base).distanceTo(new THREE.Vector3(0.4, 0, -0.3))).toBeGreaterThan(0.3);
    robot.reset();
    const p = pos(robot.base);
    expect(Math.hypot(p.x - 0.4, p.z + 0.3)).toBeLessThan(1e-6);
    expect(Math.abs(robot.yaw)).toBeLessThan(1e-6);
    expect(robot.targets.wristPos.R).toBeNull();
    expect(robot.targets.lean).toBe(0);
    expect(robot.targets.lift).toBe(BODY_REST.lift);
    expect(robot.grip).toEqual({ L: 0, R: 0 });
    run(w, robot, 1.0);
    const after = pos(robot.base);
    expect(Math.hypot(after.x - 0.4, after.z + 0.3), 'it drove off again after the reset').toBeLessThan(0.002);
    expect(Math.abs(robot.state.lift - BODY.lift.rest)).toBeLessThan(0.002);
    expect(Math.abs(robot.state.lean)).toBeLessThan(0.02);
    expect(Math.abs(robot.state.pan)).toBeLessThan(0.01);
    for (const s of SIDES) robot.arm(s).forEach((v, k) => expect(Math.abs(v - ARMS[s].rest[k]), `${s} joint ${k + 1}`).toBeLessThan(0.03));
    expect(robot.opening('R')).toBeGreaterThan(GRIPPERS.R.widest - 0.002);
  });

  it('driving into a table edge: the base goes under it, the column stops at the edge, and the robot rears up a little but does not go over', async () => {
    const { w, robot } = await setup({ arms: 'down', statics: [TABLE(-1.2)] });
    let leastUpright = 1;
    let worst = 0;
    run(w, robot, 5.0, { ...zeroCommand(), forward: 1 }, () => {
      leastUpright = Math.min(leastUpright, upright(robot));
      worst = Math.max(worst, robot.depth(ALL));
    });
    // stopped by real contact at the table edge (the column against it), not passing through it
    expect(worst).toBeLessThan(0.004);
    expect(robot.blocked.base).toBe(true);
    // the column's front is 110 mm ahead of the base's centre; leaning back takes it a little further under
    const z = pos(robot.base).z;
    expect(z).toBeLessThan(-0.45);
    expect(z).toBeGreaterThan(-0.7 + 0.11 - 0.03);
    // the wheels push at floor level and the table stops it 0.7 m up: hitting it at full speed it rears
    // up some 7 degrees, then rests against the edge leaning back about a degree, the stick still held
    expect(leastUpright, 'it went over backwards').toBeGreaterThan(Math.cos(10 * (Math.PI / 180)));
    expect(leastUpright, 'a 28 kg robot hitting a table at full speed and not rearing at all').toBeLessThan(Math.cos(2 * (Math.PI / 180)));
    expect(upright(robot)).toBeGreaterThan(Math.cos(3 * (Math.PI / 180)));
    // let go of the stick and it comes back down on all three wheels
    run(w, robot, 1.5);
    expect(upright(robot)).toBeGreaterThan(0.9999);
  });

  it('the base is driven through wheel grip: pushing a wall, the wheels stall or slip instead of shoving through', async () => {
    const { w, robot } = await setup({ arms: 'down', statics: [box([0, 0.5, -0.45], [1, 0.5, 0.1], 'wall')] });
    run(w, robot, 3.0, { ...zeroCommand(), forward: 1 });
    const z = pos(robot.base).z;
    expect(z, 'drove through the wall').toBeGreaterThan(-0.45 + 0.1 + 0.274 - 0.005);
    expect(robot.blocked.base || robot.speed < 0.05).toBe(true);
    expect(upright(robot), 'pushing the wall tipped it over').toBeGreaterThan(0.99);
  });
});

describe('the robot in the physics: the claws', () => {
  it('the claws are wide open when the triggers are released', async () => {
    const { w, robot } = await setup();
    run(w, robot, 0.5);
    for (const s of SIDES) expect(robot.opening(s)).toBeGreaterThan(GRIPPERS[s].widest - 0.002);
  });

  it('the trigger sets how far the claw closes: half press = half closed, and it holds there', async () => {
    for (const t of [0, 0.25, 0.5, 0.75, 1]) {
      const { w, robot } = await setup();
      run(w, robot, 1.6, { ...zeroCommand(), gripR: t });
      expect(Math.abs(robot.opening('R') - GRIPPERS.R.widest * (1 - t)), `trigger ${t}`).toBeLessThan(0.002);
      expect(robot.opening('L'), 'the other claw moved').toBeGreaterThan(GRIPPERS.L.widest - 0.002);
    }
  });

  it('the gripper closes at servo speed instead of snapping shut', async () => {
    const { w, robot } = await setup();
    run(w, robot, 0.5);
    let t = 0;
    const cmd = { ...zeroCommand(), gripR: 1 };
    while (robot.opening('R') > 0.003 && t < 3) {
      run(w, robot, DT, cmd);
      t += DT;
    }
    const atFullSpeed = Math.abs(GRIPPERS.R.camFor(1) - GRIPPERS.R.open) / (SERVO.speedShare * motorOf('R_grip').no_load);
    expect(t).toBeGreaterThan(atFullSpeed * 0.8);
    expect(t).toBeLessThan(atFullSpeed * 1.5 + 0.1);
  });

  it('a full trigger holds a 370 g can by friction; a claw closed only until it just clears the can lets it fall', async () => {
    for (const [trigger, held] of [[1.0, true], [1 - 0.069 / GRIPPERS.R.widest, false]] as const) {
      const probe = await setup();
      const tcp = probe.robot.tcp('R');
      const { w, robot } = await setup({ extra: canXml('testcan', tcp, 0.37) });
      const can = w.freeBody('testcan');
      w.model.body_gravcomp[can.body] = 1; // hold it in place while the claw closes
      const cmd = { ...zeroCommand(), gripR: trigger };
      run(w, robot, 1.0, cmd);
      w.model.body_gravcomp[can.body] = 0;
      can.setLinvel({ x: 0, y: -0.01, z: 0 }); // a thing left alone goes to sleep in this world; this wakes it
      const y0 = pos(can).y;
      run(w, robot, 1.5, cmd);
      const fell = y0 - pos(can).y;
      if (held) expect(fell, 'can slipped with the trigger fully pressed').toBeLessThan(0.01);
      else expect(fell, 'can did not fall from a claw that was not touching it').toBeGreaterThan(0.05);
    }
  });

  it('letting go of the trigger lets go at once, and easing it keeps hold: the claw never goes on squeezing while its servo comes back', async () => {
    const probe = await setup();
    const tcp = probe.robot.tcp('R');
    const { w, robot } = await setup({ extra: canXml('testcan', tcp, 0.37) });
    const can = w.freeBody('testcan');
    run(w, robot, 1.5, { ...zeroCommand(), gripR: 1 }); // a long full press
    const held = robot.opening('R');
    const touch = firstTouch(held);
    w.model.body_gravcomp[can.body] = 0;
    run(w, robot, 0.3, { ...zeroCommand(), gripR: 1 });
    // eased to a firm press: still held, and the squeeze reads what the trigger now asks, at once
    const before = pos(can).y;
    run(w, robot, 0.06, { ...zeroCommand(), gripR: 0.6 });
    expect(robot.squeeze('R')).toBeCloseTo((0.6 - touch) / (1 - touch), 1);
    run(w, robot, 0.5, { ...zeroCommand(), gripR: 0.6 });
    expect(before - pos(can).y, 'the can slipped when the trigger was eased').toBeLessThan(0.003);
    // let go: the can is falling within a tenth of a second or so
    const y0 = pos(can).y;
    run(w, robot, 0.25);
    expect(y0 - pos(can).y, 'still holding a quarter of a second after the trigger was let go').toBeGreaterThan(0.05);
    expect(robot.squeeze('R')).toBe(0);
  });

  it('an empty claw reads as no squeeze at all: open, closing, or shut', async () => {
    const { w, robot } = await setup();
    run(w, robot, 0.5);
    expect(robot.squeeze('R')).toBe(0);
    let most = 0;
    run(w, robot, 1.6, { ...zeroCommand(), gripR: 1 }, () => (most = Math.max(most, robot.squeeze('R'))));
    expect(most, 'while closing on nothing, and shut').toBe(0);
    run(w, robot, 1.0, zeroCommand(), () => (most = Math.max(most, robot.squeeze('R'))));
    expect(most, 'while opening again').toBe(0);
    expect(robot.squeeze('L'), 'the other claw was not touched').toBe(0);
  });

  it('a can in the claw: the squeeze starts at first touch, grows steadily with the trigger, is full at a full press, and gone once let go', async () => {
    const probe = await setup();
    const tcp = probe.robot.tcp('R');
    const { w, robot } = await setup({ extra: canXml('testcan', tcp, 0.37) });
    run(w, robot, 1.2, { ...zeroCommand(), gripR: 0.5 }); // take hold of it
    // the claw is stopped by the can a little inside its 66 mm: the pads give
    const held = robot.opening('R');
    expect(held).toBeGreaterThan(0.066 - 0.005);
    expect(held).toBeLessThan(0.066);
    const touch = firstTouch(held);
    expect(robot.squeeze('R')).toBeCloseTo((0.5 - touch) / (1 - touch), 1);
    run(w, robot, 0.6, { ...zeroCommand(), gripR: touch - 0.02 });
    expect(robot.squeeze('R'), 'trigger just short of first touch').toBe(0);
    let last = 0;
    for (let t = 0.375; t <= 1.0001; t += 0.125) {
      run(w, robot, 0.5, { ...zeroCommand(), gripR: t });
      const s = robot.squeeze('R');
      expect(s, `trigger ${t.toFixed(3)} rises`).toBeGreaterThan(last);
      expect(s, `trigger ${t.toFixed(3)} is that far from first touch to a full press`).toBeCloseTo((t - touch) / (1 - touch), 1);
      last = s;
    }
    expect(last, 'full press').toBeGreaterThan(0.95);
    expect(robot.squeeze('L'), 'the empty claw').toBe(0);
    run(w, robot, 1.5);
    expect(robot.squeeze('R'), 'let go').toBe(0);
  });

  it('a full press is a full squeeze whatever the size of the thing, and a part press is not', async () => {
    const probe = await setup();
    const tcp = probe.robot.tcp('R');
    for (const r of [0.008, 0.02, 0.035]) {
      const { w, robot } = await setup({ extra: canXml('thing', tcp, 0.2, r) });
      run(w, robot, 1.5, { ...zeroCommand(), gripR: 1 });
      expect(robot.squeeze('R'), `${r * 2000} mm wide, full press`).toBeGreaterThan(0.95);
      const held = robot.opening('R');
      expect(held, `${r * 2000} mm wide: where the claw stopped`).toBeGreaterThan(2 * r - 0.005);
      expect(held, `${r * 2000} mm wide: where the claw stopped`).toBeLessThan(2 * r);
      const touch = firstTouch(held);
      run(w, robot, 0.8, { ...zeroCommand(), gripR: touch + (1 - touch) * 0.5 });
      const part = robot.squeeze('R');
      expect(part, `${r * 2000} mm wide, halfway from first touch to a full press`).toBeGreaterThan(0.3);
      expect(part, `${r * 2000} mm wide, halfway from first touch to a full press`).toBeLessThan(0.65);
    }
  });

  it('items gripped by the claw stay in it while the arm lifts and carries them (none fly off)', async () => {
    for (const label of ['Soda can', 'Apple', 'Mug', 'Paper ball', 'Glass']) {
      // 1) where does the open claw sit, and how high does this item's centre rest?
      const probe = await setup({ kitchen: true, spawn: new THREE.Vector3(-0.6, 0, 1.75) });
      run(probe.w, probe.robot, 0.3);
      const tcp = probe.robot.tcp('R');
      const pp = probe.props.find((p) => p.label === label)!;
      pp.body.setTranslation({ x: 0.3, y: 0.3, z: 1.6 }, true);
      pp.body.setRotation({ x: 0, y: 0, z: 0, w: 1 }, true);
      run(probe.w, probe.robot, 1.0);
      const h = pp.body.translation().y;
      // 2) a small stand under the open claw, the item centred between the pads
      const { w, robot, props } = await setup({
        kitchen: true, spawn: new THREE.Vector3(-0.6, 0, 1.75),
        statics: [box([tcp.x, tcp.y - h - 0.02, tcp.z - 0.02], [0.12, 0.02, 0.12], 'stand')],
      });
      const prop = props.find((p) => p.label === label)!;
      run(w, robot, 0.3);
      prop.body.setTranslation({ x: tcp.x, y: tcp.y + 0.002, z: tcp.z }, true);
      prop.body.setRotation({ x: 0, y: 0, z: 0, w: 1 }, true);
      run(w, robot, 1.0);
      run(w, robot, 1.0, { ...zeroCommand(), gripR: 1 });
      let vmax = 0;
      const watch = () => (vmax = Math.max(vmax, speed(prop.body)));
      const wr = robot.wristInCarriage('R');
      robot.targets.wristPos.R = wr.pos.clone().add(new THREE.Vector3(0, 0.12, 0));
      robot.targets.wristQuat.R = wr.quat.clone();
      run(w, robot, 2.5, { ...zeroCommand(), gripR: 1 }, watch);
      robot.targets.wristPos.R = robot.targets.wristPos.R.clone().add(new THREE.Vector3(-0.08, 0, 0.08));
      run(w, robot, 2.5, { ...zeroCommand(), gripR: 1 }, watch);
      const held = robot.tcp('R').distanceTo(pos(prop.body));
      // a carried item moves with the hand, and swings a little with the wrist; flung = much faster than the hand is sent
      expect(vmax, `${label} was flung`).toBeLessThan(CART.speed * 1.5);
      expect(held, `${label} is no longer in the claw`).toBeLessThan(0.05);
    }
  });
});

describe('the robot in the physics: the arms', () => {
  it('an arm pushed down into a table stops at the table surface', async () => {
    const { w, robot } = await setup({ statics: [TABLE()] });
    run(w, robot, 0.3);
    expect(robot.hits(ALL)).toBe(false);
    robot.targets.wristPos.R = toC(robot, 0.2, 0.62, -0.42); // reachable, but 13 cm under the table top
    robot.targets.wristQuat.R = restQuat(robot, 'R');
    run(w, robot, 2.0);
    expect(robot.blocked.R || !robot.engaged.R, 'arm should be pressed on the table (or paused there)').toBe(true);
    expect(robot.reached.R, 'the hand is not where the operator’s is, and is marked').toBe(false);
    expect(robot.depth(ONLY('R'))).toBeLessThan(0.003);
    const wrist = wristAt(robot, 'R');
    expect(wrist.y).toBeGreaterThan(0.76);
    expect(wrist.y).toBeLessThan(0.86);
    expect(wrist.z).toBeLessThan(-0.3);
  });

  it('a claw pointed down at a table stops with its fingertips on the surface, not through it', async () => {
    const { w, robot } = await setup({ statics: [TABLE()] });
    run(w, robot, 0.3);
    robot.targets.wristPos.R = toC(robot, 0.2, 0.85, -0.36);
    robot.targets.wristQuat.R = clawDown(robot, 'R');
    run(w, robot, 2.5);
    // the pads reach 15 mm past the point between the fingertips
    const tip = robot.tcp('R').y - 0.0154;
    expect(tip, 'the fingertips went into the table').toBeGreaterThan(0.75 - 0.004);
    expect(tip, 'the fingertips never got down to the table').toBeLessThan(0.75 + 0.02);
    expect(robot.depth(ONLY('R'))).toBeLessThan(0.003);
  });

  it('the hip leans forward on request, but stops when the torso meets a wall cabinet', async () => {
    const free = await setup({ arms: 'down' });
    free.robot.targets.lean = 0.6;
    let falseAlarm = false;
    run(free.w, free.robot, 2.5, zeroCommand(), () => (falseAlarm ||= free.robot.blocked.lean));
    expect(free.robot.state.lean).toBeCloseTo(0.6, 1);
    expect(falseAlarm, 'a free lean read as blocked on the way').toBe(false);

    // a cabinet at chest height, its face 5 cm in front of the torso: the top of the torso meets it squarely.
    // (The neck goes over the top of it.)
    const { w, robot } = await setup({ arms: 'down', statics: [box([0, 1.1, -0.35], [0.6, 0.1, 0.15], 'cabinet')] });
    robot.targets.lean = 0.6;
    run(w, robot, 2.5);
    expect(robot.blocked.body).toBe(true);
    expect(robot.blocked.lean).toBe(true);
    expect(robot.state.lean).toBeGreaterThan(0.05);
    expect(robot.state.lean).toBeLessThan(0.45);
    const z = pos(robot.base).z;
    expect(Math.abs(z), 'the robot rolled itself away from the cabinet').toBeLessThan(0.01);
    expect(upright(robot), 'leaning into the cabinet tipped the robot back').toBeGreaterThan(0.999);
    expect(robot.depth(ALL)).toBeLessThan(0.003);
  });

  it('leaning forward while a hand rests on the table: the hip still leans, and the hand stays on the table, not in it', async () => {
    const { w, robot } = await setup({ statics: [TABLE()] });
    run(w, robot, 0.3);
    robot.targets.wristPos.R = toC(robot, 0.2, 0.7, -0.42);
    robot.targets.wristQuat.R = restQuat(robot, 'R');
    run(w, robot, 2.0);
    let worst = 0;
    robot.targets.lean = 0.35;
    run(w, robot, 3.0, zeroCommand(), () => (worst = Math.max(worst, robot.depth(ALL))));
    expect(robot.state.lean).toBeGreaterThan(0.27);
    const wrist = wristAt(robot, 'R');
    expect(wrist.y, 'the hand stays on the table top').toBeLessThan(0.86);
    expect(worst, 'nothing may sink into the table while leaning').toBeLessThan(0.006);
  });

  it('with a claw pressed against a cabinet side, driving or turning into it never pushes the claw in', async () => {
    for (const cmd of [{ turn: -1 }, { turn: 1 }, { forward: 1 }, { forward: 0.4, strafe: 0.6, turn: -0.6 }]) {
      const { w, robot } = await setup({ statics: [box([0.45, 0.95, -0.82], [0.2, 0.3, 0.2], 'cabinet')] });
      run(w, robot, 0.3);
      robot.targets.wristPos.R = toC(robot, 0.25, 0.95, -0.5);
      robot.targets.wristQuat.R = restQuat(robot, 'R');
      run(w, robot, 1.5);
      expect(robot.hits(ONLY('R')), 'the claw never got to the cabinet').toBe(true);
      let worst = 0;
      run(w, robot, 3.0, { ...zeroCommand(), ...cmd }, () => (worst = Math.max(worst, robot.depth(ALL))));
      expect(worst, `command ${JSON.stringify(cmd)}`).toBeLessThan(0.004);
    }
  });

  it('set-points never move faster than the motors allow; the real hand never flicks', async () => {
    const { w, robot } = await setup();
    run(w, robot, 0.2);
    // the operator's hand jumps 25 cm up, out and forward at once (a fast swing / tracking glitch) and twists
    robot.targets.wristPos.R = wristNow(robot, 'R').add(new THREE.Vector3(0.12, 0.2, -0.08));
    robot.targets.wristQuat.R = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.6, 0.4, -0.3)).multiply(robot.geo.wristRestQuat.R);
    const lim = ARMS.R.speed;
    let prevSp = [...robot.set.R];
    let prevMeas = robot.arm('R');
    let wristPrev = wristAt(robot, 'R');
    let maxWristSpeed = 0;
    for (let i = 0; i < 1000; i++) {
      run(w, robot, DT);
      expect(robot.engaged.R, 'arm paused during a fast but reachable swing').toBe(true);
      const meas = robot.arm('R');
      for (let k = 0; k < 7; k++) {
        expect(Math.abs(robot.set.R[k] - prevSp[k]) / DT, `joint ${k + 1} set-point speed`).toBeLessThanOrEqual(lim[k] + 1e-6);
        expect(Math.abs(meas[k] - prevMeas[k]) / DT, `joint ${k + 1} real speed`).toBeLessThanOrEqual(lim[k] * 1.3);
      }
      prevSp = [...robot.set.R];
      prevMeas = meas;
      const wp = wristAt(robot, 'R');
      maxWristSpeed = Math.max(maxWristSpeed, wp.distanceTo(wristPrev) / DT);
      wristPrev = wp;
    }
    // (a joint catching up with its set-point runs up to 30% faster than the set-point moves, and so the hand)
    expect(maxWristSpeed).toBeLessThan(CART.speed * 1.3);
    expect(wristNow(robot, 'R').distanceTo(robot.targets.wristPos.R), 'and it gets there').toBeLessThan(0.01);
  });

  it('the robot hand keeps up with an operator hand moving at an ordinary pace', async () => {
    const { w, robot } = await setup();
    run(w, robot, 0.3);
    const start = wristNow(robot, 'R');
    const dir = new THREE.Vector3(0.09, 0.14, -0.04).normalize(); // up and out, well within reach
    robot.targets.wristQuat.R = restQuat(robot, 'R');
    // waving 8 cm each way once a second (peak 0.5 m/s)
    let worst = 0;
    let marked = false;
    for (let i = 0; i < 3 / DT; i++) {
      const goal = start.clone().addScaledVector(dir, 0.08 * Math.sin(2 * Math.PI * i * DT));
      robot.targets.wristPos.R = goal;
      run(w, robot, DT);
      worst = Math.max(worst, wristNow(robot, 'R').distanceTo(goal));
      marked ||= !robot.reached.R;
    }
    expect(worst, 'gap between the operator hand and the robot hand while waving (m)').toBeLessThan(0.045);
    expect(marked, 'a hand that was following was marked as not following').toBe(false);
    // a sudden 15 cm move: the robot hand is back on the operator's hand within 0.6 s
    const goal = start.clone().addScaledVector(dir, 0.15);
    robot.targets.wristPos.R = goal;
    run(w, robot, 0.6);
    expect(wristNow(robot, 'R').distanceTo(goal)).toBeLessThan(0.02);
  });

  it('raising both hands from the start pose to above the shoulders: the robot hands stay with them all the way', async () => {
    const { w, robot } = await setup();
    run(w, robot, 0.3);
    const start = { L: wristNow(robot, 'L'), R: wristNow(robot, 'R') };
    for (const s of SIDES) robot.targets.wristQuat[s] = restQuat(robot, s);
    const worst = { L: 0, R: 0 };
    for (let i = 0; i < 1.6 / DT; i++) {
      const up = Math.min(0.3, 0.35 * i * DT); // 30 cm up at 0.35 m/s, then hold
      for (const s of SIDES) robot.targets.wristPos[s] = start[s].clone().add(new THREE.Vector3(0, up, 0));
      run(w, robot, DT);
      for (const s of SIDES) worst[s] = Math.max(worst[s], wristNow(robot, s).distanceTo(robot.targets.wristPos[s]!));
    }
    expect(worst.R, 'right hand: largest gap on the way up (m)').toBeLessThan(0.035);
    expect(worst.L, 'left hand: largest gap on the way up (m)').toBeLessThan(0.035);
    for (const s of SIDES) expect(wristNow(robot, s).distanceTo(robot.targets.wristPos[s]!)).toBeLessThan(0.01);
  });

  it('an arm is never paused: pressed on a table it stays with the hand, and lifts as soon as the hand lifts', async () => {
    const { w, robot } = await setup({ statics: [TABLE()] });
    run(w, robot, 0.3);
    robot.targets.wristQuat.R = restQuat(robot, 'R');
    robot.targets.wristPos.R = toC(robot, 0.2, 0.5, -0.42); // the operator's hand is under the table top
    run(w, robot, 3.0); // the robot's hand has been stopped by the table for about 2 s
    expect(robot.engaged.R).toBe(true);
    const onTable = wristNow(robot, 'R');
    robot.targets.wristPos.R = onTable.clone().add(new THREE.Vector3(0, 0.12, 0));
    run(w, robot, 1.5);
    expect(wristNow(robot, 'R').y).toBeGreaterThan(onTable.y + 0.1);
    expect(robot.reached.R).toBe(true);
  });

  it('an arm is never paused: a hand far from the robot hand is still followed, and marked as out of reach', async () => {
    const { w, robot } = await setup();
    run(w, robot, 0.3);
    const start = wristNow(robot, 'R');
    robot.targets.wristQuat.R = restQuat(robot, 'R');
    robot.targets.wristPos.R = start.clone().add(new THREE.Vector3(0, 0.1, -2)); // 2 m ahead: out of reach
    run(w, robot, 1.5);
    expect(robot.engaged.R).toBe(true);
    expect(wristNow(robot, 'R').z).toBeLessThan(start.z - 0.05); // it reaches toward the hand
    expect(robot.reached.R).toBe(false);
    expect(robot.reached.L, 'the other hand has nothing to reach for').toBe(true);
  });

  it('with the pause turned on: a paused arm waits, then resumes when the operator puts their hand back on it', async () => {
    CLUTCH.enabled = true;
    const { w, robot } = await setup({ statics: [TABLE()] });
    const events: string[] = [];
    robot.onArmPaused = (s, why) => events.push(`paused ${s} ${why}`);
    robot.onArmResumed = (s) => events.push(`resumed ${s}`);
    run(w, robot, 0.3);
    robot.targets.wristQuat.R = restQuat(robot, 'R');
    robot.targets.wristPos.R = toC(robot, 0.2, 0.5, -0.42);
    run(w, robot, 3.0); // reaches the table (~1 s), then pauses once it has been stuck for CLUTCH.stuckTime
    expect(robot.engaged.R).toBe(false);
    expect(events).toEqual(['paused R stuck']);
    const held = wristAt(robot, 'R');
    robot.targets.wristPos.R = toC(robot, 0.4, 1.2, -0.3);
    run(w, robot, 1.0);
    expect(wristAt(robot, 'R').distanceTo(held)).toBeLessThan(0.005);
    const w0 = robot.wristInCarriage('R');
    const hand = { pos: w0.pos.clone(), quat: w0.quat.clone() };
    robot.targets.wristPos.R = hand.pos.clone();
    robot.targets.wristQuat.R = hand.quat.clone();
    run(w, robot, 0.1);
    expect(robot.engaged.R).toBe(true);
    expect(events).toEqual(['paused R stuck', 'resumed R']);
    robot.targets.wristPos.R = hand.pos.clone().add(new THREE.Vector3(0, 0.12, 0));
    run(w, robot, 1.5);
    expect(wristNow(robot, 'R').y).toBeGreaterThan(hand.pos.y + 0.1);
  });

  it('the hands can meet in the middle in front of the chest and touch, without passing through each other', async () => {
    const { w, robot } = await setup();
    run(w, robot, 0.3);
    // The shoulders do not swing the arms inward past straight ahead, so with the claws pointing
    // straight ahead the hands stay apart. Turned inward (as an operator bringing hands together
    // turns theirs) the claws meet: here each is sent past the middle, into the other.
    const inward = (s: Side) => new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), (s === 'R' ? 1 : -1) * 0.9).multiply(robot.geo.wristRestQuat[s]);
    for (const s of SIDES) robot.targets.wristQuat[s] = inward(s);
    robot.targets.wristPos.R = toC(robot, 0.03, 0.95, -0.36);
    robot.targets.wristPos.L = toC(robot, -0.03, 0.95, -0.36);
    let worstOverlap = 0;
    for (let i = 0; i < 8; i++) {
      run(w, robot, 0.5);
      worstOverlap = Math.max(worstOverlap, robot.clawOverlap());
      expect(robot.tcp('R').x, 'claws crossed through each other').toBeGreaterThan(robot.tcp('L').x);
    }
    expect(robot.clawGap(), 'claws did not touch').toBeLessThan(0.005);
    expect(worstOverlap, 'claws pushed into each other').toBeLessThan(0.004);
    expect(robot.depth(ALL, true), 'something else is pressed into the robot').toBeLessThan(0.004);
  });

  it('an arm swung inward is stopped by the robot’s own torso', async () => {
    const { w, robot } = await setup({ arms: 'down' });
    run(w, robot, 0.3);
    robot.targets.wristQuat.R = robot.wristInCarriage('R').quat.clone();
    const target = wristNow(robot, 'R');
    target.x = -0.1; // straight through the column to the other side
    robot.targets.wristPos.R = target.clone();
    run(w, robot, 3.0);
    expect(robot.depth(ONLY('R'), true)).toBeLessThan(0.003);
    expect(wristNow(robot, 'R').distanceTo(target)).toBeGreaterThan(0.05);
    expect(wristNow(robot, 'R').x, 'the wrist went through the column').toBeGreaterThan(0.08);
  });

  it('a natural reach forward and inward (to a glass in front of the robot) gets there without pausing', async () => {
    const { w, robot } = await setup();
    run(w, robot, 0.25);
    robot.targets.wristQuat.L = restQuat(robot, 'L');
    const start = wristNow(robot, 'L');
    const goal = new THREE.Vector3(-0.12, 0.66, -0.42);
    for (let i = 0; i < 250; i++) {
      robot.targets.wristPos.L = start.clone().lerp(goal, (i + 1) / 250);
      run(w, robot, DT);
    }
    run(w, robot, 2.0);
    expect(robot.engaged.L, 'arm paused during a normal reach').toBe(true);
    expect(wristNow(robot, 'L').distanceTo(goal)).toBeLessThan(0.01);
    expect(robot.reached.L).toBe(true);
  });
});

describe('the robot in the physics: what the real motors can and cannot do', () => {
  it('the arm sags a little under a 1 kg load and recovers when it is released', async () => {
    const probe = await setup();
    const tcp = probe.robot.tcp('R');
    const { w, robot } = await setup({ extra: canXml('load', tcp, 1.0) });
    const load = w.freeBody('load');
    w.model.body_gravcomp[load.body] = 1;
    run(w, robot, 1.2, { ...zeroCommand(), gripR: 1 });
    const unloaded = robot.tcp('R').y;
    w.model.body_gravcomp[load.body] = 0;
    run(w, robot, 1.0, { ...zeroCommand(), gripR: 1 });
    const loaded = robot.tcp('R').y;
    const sag = unloaded - loaded;
    expect(sag, 'no sag at all: the arm is not feeling the load').toBeGreaterThan(0.001);
    expect(sag, 'sagged like a wet noodle').toBeLessThan(0.03);
    expect(pos(load).distanceTo(robot.tcp('R'))).toBeLessThan(0.05);
    w.model.body_gravcomp[load.body] = 1;
    run(w, robot, 1.0, { ...zeroCommand(), gripR: 1 });
    expect(Math.abs(robot.tcp('R').y - unloaded), 'it did not come back up').toBeLessThan(0.002);
  });

  it('a load far past what the motors hold is never lifted: it drags the wrist down and slips out of the claw, and the freed arm moves no faster than its motors turn', async () => {
    const probe = await setup();
    const tcp = probe.robot.tcp('R');
    // 12 kg (a full stock pot) held at the hand, 0.45 m out: far beyond these wrist and shoulder motors, and beyond the claw's grip
    const { w, robot } = await setup({ extra: canXml('pot', tcp, 12) });
    const pot = w.freeBody('pot');
    w.model.body_gravcomp[pot.body] = 1;
    run(w, robot, 1.2, { ...zeroCommand(), gripR: 1 });
    w.model.body_gravcomp[pot.body] = 0;
    const wr = robot.wristInCarriage('R');
    const from = pos(pot).y;
    robot.targets.wristPos.R = wr.pos.clone().add(new THREE.Vector3(0, 0.2, 0)); // try to lift it 20 cm
    robot.targets.wristQuat.R = wr.quat.clone();
    const noLoad = ARMS.R.joints.map((n) => motorOf(n).no_load);
    let highest = -Infinity;
    let leastUpright = 1;
    let prev = robot.arm('R');
    let wristPrev = wristAt(robot, 'R');
    let handSpeed = 0;
    run(w, robot, 2.0, { ...zeroCommand(), gripR: 1 }, () => {
      highest = Math.max(highest, pos(pot).y);
      leastUpright = Math.min(leastUpright, upright(robot));
      const now = robot.arm('R');
      const p = wristAt(robot, 'R');
      // once the pot has gone, nothing but the motors moves the arm
      if (pos(pot).distanceTo(robot.tcp('R')) > 0.3) {
        now.forEach((v, k) => expect(Math.abs(v - prev[k]) / DT, `joint ${k + 1} faster than its motor turns`).toBeLessThanOrEqual(noLoad[k] * 1.05));
        handSpeed = Math.max(handSpeed, p.distanceTo(wristPrev) / DT);
      }
      prev = now;
      wristPrev = p;
    });
    expect(highest, 'lifted a load beyond its motors').toBeLessThan(from + 0.02);
    expect(pos(pot).y, 'the pot is not on the floor').toBeLessThan(0.1);
    expect(leastUpright, 'the pot pulled the robot over').toBeGreaterThan(0.999);
    // let go of all at once, the hand goes up to where it was sent: quickly, but not thrown
    expect(handSpeed).toBeLessThan(3);
    expect(wristNow(robot, 'R').distanceTo(robot.targets.wristPos.R!)).toBeLessThan(0.02);
  });

  it('leaning fully forward holding a 1 kg item does not tip the robot', async () => {
    const probe = await setup();
    const tcp = probe.robot.tcp('R');
    const { w, robot } = await setup({ extra: canXml('load', tcp, 1.0) });
    const load = w.freeBody('load');
    w.model.body_gravcomp[load.body] = 1;
    run(w, robot, 1.2, { ...zeroCommand(), gripR: 1 });
    w.model.body_gravcomp[load.body] = 0;
    robot.targets.lean = BODY.lean.max;
    const wr = robot.wristInCarriage('R');
    robot.targets.wristPos.R = wr.pos.clone().add(new THREE.Vector3(0, -0.1, -0.2));
    robot.targets.wristQuat.R = wr.quat.clone();
    run(w, robot, 3.5, { ...zeroCommand(), gripR: 1 });
    expect(upright(robot), 'robot tipped').toBeGreaterThan(0.995);
    expect(robot.state.lean).toBeGreaterThan(BODY.lean.max - 0.08);
    expect(pos(load).distanceTo(robot.tcp('R')), 'it dropped what it was holding').toBeLessThan(0.05);
  });
});
