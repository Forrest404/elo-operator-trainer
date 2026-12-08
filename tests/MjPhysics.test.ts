import { describe, it, expect, beforeAll, afterEach } from 'vitest';
import * as THREE from 'three';
import { loadGlb } from './helpers/assets';
import { readSceneMeta, type SceneMeta, type ShapeDef } from '../src/physics/sceneMeta';
import { buildWorldXml } from '../src/physics/mujoco/buildWorldXml';
import { MjWorld } from '../src/physics/mujoco/MjWorld';
import { mjProps } from '../src/physics/mujoco/mjProps';
import { MjImpactMonitor } from '../src/physics/mujoco/MjImpacts';
import { attrs, shapeGeomAttrs, vec } from '../src/physics/mujoco/mjcf';
import { MjRobot } from '../src/robot/MjRobot';
import { zeroCommand } from '../src/app/Controls';
import { CLUTCH, CART } from '../src/config';
import { inZone } from '../src/task/CleanupTask';
import { ROBOT, ROBOT_DYNAMICS } from '../src/config';
import { sidedAngles, type ArmAngles } from '../src/robot/ArmIK';
import type { Prop } from '../src/physics/ColliderLoader';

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
/**
 * A free-floating test can (cylinder, Y up). It starts weightless (gravcomp = 1, "held in place")
 * so a test can close the claw on it first; set model.body_gravcomp[body] = 0 to let go. (MuJoCo
 * only applies gravity compensation if some body has it when the model is compiled.)
 */
const canXml = (name: string, p: THREE.Vector3, mass: number) =>
  `<body name="${name}" pos="${vec(p.x, p.y, p.z)}" gravcomp="1"><freejoint/><geom ${attrs({
    ...shapeGeomAttrs(shape('cyl', [0, 0, 0], { r: 0.033, hh: 0.061 })), mass, friction: vec(0.45, 0.005, 0.0002), condim: 4,
  })}/></body>`;

interface Setup {
  statics?: ShapeDef[];
  kitchen?: boolean;
  spawn?: THREE.Vector3;
  arms?: 'down' | 'rest';
  extra?: string;
}
async function setup(o: Setup = {}) {
  const robot = new MjRobot(robotModel.clone(true));
  const scene = kitchen.clone(true);
  const meta: SceneMeta = o.kitchen ? readSceneMeta(scene) : { statics: [FLOOR()], props: [], parts: [], zones: [], spawn: new THREE.Vector3() };
  meta.statics.push(...(o.statics ?? []));
  const rx = robot.buildXml(o.spawn ?? new THREE.Vector3());
  const w = await MjWorld.create(buildWorldXml(meta, { ...rx, worldbody: rx.worldbody + (o.extra ?? '') }));
  worlds.push(w);
  robot.attach(w);
  if ((o.arms ?? 'down') === 'down') for (const s of ['L', 'R'] as const) robot.setArmPose(s, { pitch: 0, abd: 0, elbow: 0, roll: 0, wristPitch: 0, wristYaw: 0 });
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
const restBoth = (robot: MjRobot) => {
  robot.setArmPose('R', sidedAngles(ROBOT.restArm, 'R'));
  robot.setArmPose('L', sidedAngles(ROBOT.restArm, 'L'));
};
const toC = (robot: MjRobot, x: number, y: number, z: number) => {
  robot.root.updateMatrixWorld(true);
  return new THREE.Vector3(x, y, z).applyMatrix4(robot.carriageMatrix().invert());
};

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
    expect(props.find((p) => p.label === 'Mug')!.body.mass()).toBeCloseTo(0.3, 3);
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

describe('MuJoCo robot (real robot.glb)', () => {
  it('stands still on its wheels and holds its pose; parts never touch each other at rest', async () => {
    const { w, robot } = await setup({ arms: 'rest' });
    run(w, robot, 2.0);
    const p = pos(robot.base);
    expect(Math.hypot(p.x, p.z)).toBeLessThan(0.002);
    expect(Math.abs(robot.yaw)).toBeLessThan(0.002);
    expect(robot.depth(ALL, true)).toBe(0);
    const rest = sidedAngles(ROBOT.restArm, 'R');
    for (const k of Object.keys(rest) as (keyof ArmAngles)[]) expect(Math.abs(robot.state.arm.R[k] - rest[k]), k).toBeLessThan(0.03);
  });

  it('jaws open fully when released', async () => {
    const { w, robot } = await setup();
    run(w, robot, 0.5);
    expect(robot.state.jaw.R).toBeGreaterThan(0.04);
  });

  it('a full trigger holds a 370 g can by friction; a light press that barely touches it lets it slip', async () => {
    for (const [trigger, held] of [[1.0, true], [0.45, false]] as const) {
      const probe = await setup();
      const tcp = probe.robot.j.TCP_R.getWorldPosition(new THREE.Vector3());
      const { w, robot } = await setup({ extra: canXml('testcan', tcp, 0.37) });
      const can = w.freeBody('testcan');
      w.model.body_gravcomp[can.body] = 1; // hold it in place while the jaws close
      const cmd = { ...zeroCommand(), gripR: trigger };
      run(w, robot, 1.0, cmd);
      w.model.body_gravcomp[can.body] = 0;
      const y0 = pos(can).y;
      run(w, robot, 1.5, cmd);
      const fell = y0 - pos(can).y;
      if (held) expect(fell, 'can slipped with the trigger fully pressed').toBeLessThan(0.01);
      else expect(fell, 'can did not slip with a light press').toBeGreaterThan(0.05);
    }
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
    const tcp = probe.robot.j.TCP_R.getWorldPosition(new THREE.Vector3());
    const { w, robot } = await setup({ extra: canXml('testcan', tcp, 0.37) });
    run(w, robot, 0.8, { ...zeroCommand(), gripR: 0.6 }); // take hold of it
    const G = ROBOT.gripper;
    // the trigger position at which the jaws first touch this can (33 mm radius)
    const touch = (G.travel - (G.closed + 0.033)) / (G.travel - G.closed);
    let last = -1;
    for (let t = 0.45; t <= 1.0001; t += 0.05) {
      run(w, robot, 0.5, { ...zeroCommand(), gripR: t });
      const s = robot.squeeze('R');
      expect(s, `trigger ${t.toFixed(2)} rises`).toBeGreaterThan(last);
      expect(s, `trigger ${t.toFixed(2)} is that far from first touch to a full press`).toBeCloseTo((t - touch) / (1 - touch), 1);
      last = s;
    }
    expect(last, 'full press').toBeGreaterThan(0.97);
    expect(robot.squeeze('L'), 'the empty claw').toBe(0);
    run(w, robot, 1.5);
    expect(robot.squeeze('R'), 'let go').toBe(0);
  });

  it('a full press is a full squeeze whatever the size of the thing, and a part press is not', async () => {
    const probe = await setup();
    const tcp = probe.robot.j.TCP_R.getWorldPosition(new THREE.Vector3());
    const G = ROBOT.gripper;
    for (const r of [0.008, 0.02, 0.04]) {
      const thing = `<body name="thing" pos="${vec(tcp.x, tcp.y, tcp.z)}" gravcomp="1"><freejoint/><geom ${attrs({
        ...shapeGeomAttrs(shape('cyl', [0, 0, 0], { r, hh: 0.061 })), mass: 0.2, friction: vec(0.45, 0.005, 0.0002), condim: 4,
      })}/></body>`;
      const { w, robot } = await setup({ extra: thing });
      const touch = (G.travel - (G.closed + r)) / (G.travel - G.closed);
      run(w, robot, 1.2, { ...zeroCommand(), gripR: touch + (1 - touch) * 0.5 });
      const part = robot.squeeze('R');
      expect(part, `${r * 1000} mm, halfway from first touch to a full press`).toBeGreaterThan(0.3);
      expect(part, `${r * 1000} mm, halfway from first touch to a full press`).toBeLessThan(0.65);
      run(w, robot, 1.0, { ...zeroCommand(), gripR: 1 });
      expect(robot.squeeze('R'), `${r * 1000} mm, full press`).toBeGreaterThan(0.97);
    }
  });

  it('the trigger sets how far the claw closes: half press = half closed, and it holds there', async () => {
    const G = ROBOT.gripper;
    for (const t of [0, 0.25, 0.5, 0.75, 1]) {
      const { w, robot } = await setup();
      run(w, robot, 1.6, { ...zeroCommand(), gripR: t });
      const expected = G.travel + (G.closed - G.travel) * t;
      expect(robot.state.jaw.R, `trigger ${t}`).toBeCloseTo(expected, 2);
    }
  });

  it('the gripper closes at servo speed instead of snapping shut', async () => {
    const { w, robot } = await setup();
    run(w, robot, 1.0);
    let t = 0;
    const cmd = { ...zeroCommand(), gripR: 1 };
    while (robot.state.jaw.R > -0.005 && t < 3) {
      run(w, robot, DT, cmd);
      t += DT;
    }
    expect(t).toBeGreaterThan(0.45);
    expect(t).toBeLessThan(1.0);
  });

  it('drives forward at the commanded speed and stops at a wall', async () => {
    const { w, robot } = await setup({ statics: [FLOOR(), box([0, 1, -1.5], [2, 1, 0.1], 'wall')] });
    const cmd = { ...zeroCommand(), forward: 1 };
    run(w, robot, 1.0, cmd);
    expect(robot.speed).toBeGreaterThan(0.6);
    run(w, robot, 3.0, cmd);
    const z = pos(robot.base).z;
    expect(z).toBeLessThan(-1.0);
    expect(z).toBeGreaterThan(-1.5 + 0.1 + 0.27);
  });

  it('an arm pushed down into a table stops at the table surface', async () => {
    const { w, robot } = await setup({ statics: [box([0, 0.73, -0.55], [0.6, 0.02, 0.5], 'table')] });
    restBoth(robot);
    run(w, robot, 0.3);
    expect(robot.hits(ALL)).toBe(false);
    robot.targets.wristPos.R = toC(robot, 0.27, 0.62, -0.22); // reachable, but 13 cm under the table top
    robot.targets.wristQuat.R = robot.geo.wristRestQuat.R.clone();
    run(w, robot, 2.0);
    expect(robot.blocked.R || !robot.engaged.R, 'arm should be pressed on the table (or paused there)').toBe(true);
    expect(robot.depth(new Set(['R'] as const))).toBeLessThan(0.003);
    const wrist = robot.j.JNT_WristYaw_R.getWorldPosition(new THREE.Vector3());
    expect(wrist.y).toBeGreaterThan(0.75);
    expect(wrist.y).toBeLessThan(0.85);
    expect(wrist.z).toBeLessThan(-0.05);
  });

  it('a claw pointed down at a table stops with its jaw tips on the surface, not through it', async () => {
    const { w, robot } = await setup({ statics: [box([0, 0.73, -0.55], [0.6, 0.02, 0.5], 'table')] });
    restBoth(robot);
    run(w, robot, 0.3);
    robot.targets.wristPos.R = toC(robot, 0.27, 0.85, -0.45);
    robot.targets.wristQuat.R = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -Math.PI / 2).multiply(robot.geo.wristRestQuat.R);
    run(w, robot, 2.0);
    for (const f of ['A', 'B']) {
      const tip = robot.j[`JNT_Finger${f}_R`].localToWorld(new THREE.Vector3(0, -0.092, 0));
      expect(tip.y, `jaw ${f} tip went into the table`).toBeGreaterThan(0.745);
    }
    const tipA = robot.j.JNT_FingerA_R.localToWorld(new THREE.Vector3(0, -0.092, 0));
    expect(tipA.y).toBeLessThan(0.78);
  });

  it('driving into a table edge stops the robot when its column reaches the table (and it does not tip)', async () => {
    const { w, robot } = await setup({ statics: [FLOOR(), box([0, 0.73, -1.2], [0.8, 0.02, 0.5], 'table')] });
    run(w, robot, 3.0, { ...zeroCommand(), forward: 1 });
    // stopped by real contact at the table edge (mast and arms against it), not passing through it
    expect(robot.depth(ALL)).toBeLessThan(0.003);
    expect(robot.blocked.base).toBe(true);
    const z = pos(robot.base).z;
    expect(z).toBeLessThan(-0.2);
    expect(z).toBeGreaterThan(-0.75);
    const r = robot.base.rotation();
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w));
    expect(up.y, 'robot tipped').toBeGreaterThan(0.99);
  });

  it('the hip leans forward on request, but stops when the torso meets a wall cabinet', async () => {
    const free = await setup();
    free.robot.targets.hip = 0.6;
    run(free.w, free.robot, 2.0);
    expect(free.robot.state.hip).toBeCloseTo(0.6, 1);

    // a cabinet at torso height (1.0-1.25 m), face 12 cm ahead, just in front of the torso: the torso meets it squarely. (Higher up,
    // the head meets it first and is pushed back on its weaker neck motor -- also real, another test.)
    const { w, robot } = await setup({ statics: [FLOOR(), box([0, 1.125, -0.27], [0.6, 0.125, 0.15], 'cabinet')] });
    robot.targets.hip = 0.6;
    run(w, robot, 2.0);
    expect(robot.blocked.body).toBe(true);
    expect(robot.blocked.lean).toBe(true);
    expect(robot.state.hip).toBeGreaterThan(0.05);
    expect(robot.state.hip).toBeLessThan(0.5);
    const z = pos(robot.base).z;
    expect(Math.abs(z), 'the robot rolled itself away from the cabinet').toBeLessThan(0.01);
    const r = robot.base.rotation();
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w));
    expect(up.y, 'leaning into the cabinet tipped the robot back').toBeGreaterThan(0.999);
    expect(robot.depth(ALL)).toBeLessThan(0.003);
  });

  it('leaning forward while a hand rests on the table: the hip still leans, and the hand stays on the table, not in it', async () => {
    const { w, robot } = await setup({ statics: [FLOOR(), box([0, 0.73, -0.75], [0.6, 0.02, 0.5], 'table')] });
    restBoth(robot);
    run(w, robot, 0.3);
    robot.targets.wristPos.R = toC(robot, 0.27, 0.7, -0.4);
    robot.targets.wristQuat.R = robot.geo.wristRestQuat.R.clone();
    run(w, robot, 2.0);
    let worst = 0;
    robot.targets.hip = 0.45;
    run(w, robot, 3.0, zeroCommand(), () => (worst = Math.max(worst, robot.depth(ALL))));
    expect(robot.state.hip).toBeGreaterThan(0.35);
    const wrist = robot.j.JNT_WristYaw_R.getWorldPosition(new THREE.Vector3());
    expect(wrist.y, 'the hand stays on the table top').toBeLessThan(0.84);
    expect(worst, 'nothing may sink into the table while leaning').toBeLessThan(0.006);
  });

  it('with a claw pressed against a cabinet side, driving or turning into it never pushes the claw in', async () => {
    for (const cmd of [{ turn: -1 }, { turn: 1 }, { forward: 1 }, { forward: 0.4, strafe: 0.6, turn: -0.6 }]) {
      const { w, robot } = await setup({ statics: [FLOOR(), box([0.45, 0.9, -0.85], [0.2, 0.3, 0.2], 'cabinet')] });
      restBoth(robot);
      run(w, robot, 0.3);
      robot.targets.wristPos.R = toC(robot, 0.3, 0.95, -0.75);
      robot.targets.wristQuat.R = robot.geo.wristRestQuat.R.clone();
      run(w, robot, 1.5);
      let worst = 0;
      run(w, robot, 3.0, { ...zeroCommand(), ...cmd }, () => (worst = Math.max(worst, robot.depth(ALL))));
      expect(worst, `command ${JSON.stringify(cmd)}`).toBeLessThan(0.004);
    }
  });

  it('items gripped by the claw stay in it while the arm lifts and carries them (none fly off)', async () => {
    for (const label of ['Soda can', 'Apple', 'Mug', 'Paper ball', 'Glass']) {
      // 1) where does the open claw sit, and how high does this item's centre rest?
      const probe = await setup({ kitchen: true, spawn: new THREE.Vector3(-0.6, 0, 1.75), arms: 'rest' });
      run(probe.w, probe.robot, 0.3);
      const tcp = probe.robot.j.TCP_R.getWorldPosition(new THREE.Vector3());
      const pp = probe.props.find((p) => p.label === label)!;
      pp.body.setTranslation({ x: 0.3, y: 0.3, z: 1.6 }, true);
      pp.body.setRotation({ x: 0, y: 0, z: 0, w: 1 }, true);
      run(probe.w, probe.robot, 1.0);
      const h = pp.body.translation().y;
      // 2) a small stand under the open claw, the item centred between the jaws
      const { w, robot, props } = await setup({
        kitchen: true, spawn: new THREE.Vector3(-0.6, 0, 1.75), arms: 'rest',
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
      robot.targets.wristPos.R = wr.pos.clone().add(new THREE.Vector3(0, 0.2, 0));
      robot.targets.wristQuat.R = wr.quat.clone();
      run(w, robot, 2.5, { ...zeroCommand(), gripR: 1 }, watch);
      robot.targets.wristPos.R = robot.targets.wristPos.R.clone().add(new THREE.Vector3(-0.15, 0, 0.1));
      run(w, robot, 2.5, { ...zeroCommand(), gripR: 1 }, watch);
      robot.root.updateMatrixWorld(true);
      const held = robot.j.TCP_R.getWorldPosition(new THREE.Vector3()).distanceTo(pos(prop.body));
      // a carried item moves with the hand; flung = faster than the hand itself can go
      expect(vmax, `${label} was flung`).toBeLessThan(CART.speed + 0.2);
      expect(held, `${label} is no longer in the claw`).toBeLessThan(0.05);
    }
  });

  it('servo set-points never move faster than the motors allow; the real hand never flicks', async () => {
    const { w, robot } = await setup({ arms: 'rest' });
    run(w, robot, 0.2);
    // the operator's hand jumps 40 cm up, out and forward at once (a fast swing / tracking glitch) and twists
    robot.targets.wristPos.R = robot.wristInCarriage('R').pos.clone().add(new THREE.Vector3(0.22, 0.25, -0.22));
    robot.targets.wristQuat.R = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.8, 0.5, -0.3)).multiply(robot.geo.wristRestQuat.R);
    const M = ROBOT.arm.motor;
    const lim = { pitch: M.shoulder, abd: M.shoulder, elbow: M.elbow, roll: M.wrist, wristPitch: M.wrist, wristYaw: M.wrist };
    let prevSp = { ...robot.sp.arm.R };
    let prevMeas = { ...robot.state.arm.R };
    let wristPrev = robot.j.JNT_WristYaw_R.getWorldPosition(new THREE.Vector3());
    let maxWristSpeed = 0;
    let moved = 0;
    for (let i = 0; i < 1000; i++) {
      run(w, robot, DT);
      expect(robot.engaged.R, 'arm paused during a fast but reachable swing').toBe(true);
      moved = Math.max(moved, Math.abs(robot.state.arm.R.pitch - prevMeas.pitch));
      for (const k of Object.keys(lim) as (keyof typeof lim)[]) {
        expect(Math.abs(robot.sp.arm.R[k] - prevSp[k]) / DT, `${k} set-point speed`).toBeLessThanOrEqual(lim[k].vmax + 1e-6);
        expect(Math.abs(robot.state.arm.R[k] - prevMeas[k]) / DT, `${k} real speed`).toBeLessThanOrEqual(lim[k].vmax * 1.3);
      }
      prevSp = { ...robot.sp.arm.R };
      prevMeas = { ...robot.state.arm.R };
      const wp = robot.j.JNT_WristYaw_R.getWorldPosition(new THREE.Vector3());
      maxWristSpeed = Math.max(maxWristSpeed, wp.distanceTo(wristPrev) / DT);
      wristPrev = wp;
    }
    expect(maxWristSpeed).toBeLessThan(1.2);
  });

  it('the robot hand keeps up with an operator hand moving at an ordinary pace', async () => {
    const { w, robot } = await setup({ statics: [FLOOR()] });
    restBoth(robot);
    run(w, robot, 0.3);
    const start = robot.wristInCarriage('R').pos.clone();
    const dir = new THREE.Vector3(0.09, 0.14, -0.04).normalize(); // up and out, well within reach
    robot.targets.wristQuat.R = robot.geo.wristRestQuat.R.clone();
    // waving 8 cm each way once a second (peak 0.5 m/s)
    let worst = 0;
    for (let i = 0; i < 3 / DT; i++) {
      const goal = start.clone().addScaledVector(dir, 0.08 * Math.sin(2 * Math.PI * i * DT));
      robot.targets.wristPos.R = goal;
      run(w, robot, DT);
      worst = Math.max(worst, robot.wristInCarriage('R').pos.distanceTo(goal));
    }
    expect(worst, 'gap between the operator hand and the robot hand while waving (m)').toBeLessThan(0.045);
    // a sudden 17 cm move: the robot hand is back on the operator's hand within 0.6 s
    const goal = start.clone().addScaledVector(dir, 0.17);
    robot.targets.wristPos.R = goal;
    run(w, robot, 0.6);
    expect(robot.wristInCarriage('R').pos.distanceTo(goal)).toBeLessThan(0.02);
  });

  it('raising a hand from the start pose past shoulder height: the robot hand stays with it all the way', async () => {
    // on the way up the hand passes straight in front of the shoulder, where the shoulder's out/in
    // joint would have to spin far for a tiny hand move; the hand must not wait for it
    const { w, robot } = await setup({ statics: [FLOOR()] });
    restBoth(robot);
    run(w, robot, 0.3);
    const start = { L: robot.wristInCarriage('L').pos.clone(), R: robot.wristInCarriage('R').pos.clone() };
    for (const s of ['L', 'R'] as const) robot.targets.wristQuat[s] = robot.geo.wristRestQuat[s].clone();
    const worst = { L: 0, R: 0 };
    for (let i = 0; i < 1.6 / DT; i++) {
      const up = Math.min(0.42, 0.35 * i * DT); // 42 cm up at 0.35 m/s, then hold
      for (const s of ['L', 'R'] as const) robot.targets.wristPos[s] = start[s].clone().add(new THREE.Vector3(0, up, 0));
      run(w, robot, DT);
      for (const s of ['L', 'R'] as const) worst[s] = Math.max(worst[s], robot.wristInCarriage(s).pos.distanceTo(robot.targets.wristPos[s]!));
    }
    expect(worst.R, 'right hand: largest gap on the way up (m)').toBeLessThan(0.035);
    expect(worst.L, 'left hand: largest gap on the way up (m)').toBeLessThan(0.035);
    for (const s of ['L', 'R'] as const) expect(robot.wristInCarriage(s).pos.distanceTo(robot.targets.wristPos[s]!)).toBeLessThan(0.01);
  });

  it('an arm is never paused: pressed on a table it stays with the hand, and lifts as soon as the hand lifts', async () => {
    const { w, robot } = await setup({ statics: [FLOOR(), box([0, 0.73, -0.55], [0.6, 0.02, 0.5], 'table')] });
    restBoth(robot);
    run(w, robot, 0.3);
    robot.targets.wristQuat.R = robot.geo.wristRestQuat.R.clone();
    robot.targets.wristPos.R = toC(robot, 0.27, 0.5, -0.5); // the operator's hand is under the table top
    run(w, robot, 3.0); // the robot's hand has been stopped by the table for about 2 s
    expect(robot.engaged.R).toBe(true);
    const onTable = robot.wristInCarriage('R').pos.clone();
    robot.targets.wristPos.R = onTable.clone().add(new THREE.Vector3(0, 0.15, 0));
    run(w, robot, 1.5);
    expect(robot.wristInCarriage('R').pos.y).toBeGreaterThan(onTable.y + 0.12);
  });

  it('an arm is never paused: a hand far from the robot hand is still followed', async () => {
    const { w, robot } = await setup({ statics: [FLOOR()] });
    restBoth(robot);
    run(w, robot, 0.3);
    const start = robot.wristInCarriage('R').pos.clone();
    robot.targets.wristQuat.R = robot.geo.wristRestQuat.R.clone();
    robot.targets.wristPos.R = start.clone().add(new THREE.Vector3(0, 0.1, -2)); // 2 m ahead: out of reach
    run(w, robot, 1.5);
    expect(robot.engaged.R).toBe(true);
    expect(robot.wristInCarriage('R').pos.z).toBeLessThan(start.z - 0.1); // it reaches toward the hand
  });

  it('with the pause turned on: a paused arm waits, then resumes when the operator puts their hand back on it', async () => {
    CLUTCH.enabled = true;
    const { w, robot } = await setup({ statics: [FLOOR(), box([0, 0.73, -0.55], [0.6, 0.02, 0.5], 'table')] });
    restBoth(robot);
    run(w, robot, 0.3);
    robot.targets.wristQuat.R = robot.geo.wristRestQuat.R.clone();
    robot.targets.wristPos.R = toC(robot, 0.27, 0.5, -0.5);
    run(w, robot, 3.0); // reaches the table (~1 s), then pauses once it has been stuck for CLUTCH.stuckTime
    expect(robot.engaged.R).toBe(false);
    const held = robot.j.JNT_WristYaw_R.getWorldPosition(new THREE.Vector3());
    robot.targets.wristPos.R = toC(robot, 0.5, 1.3, 0.2);
    run(w, robot, 1.0);
    expect(robot.j.JNT_WristYaw_R.getWorldPosition(new THREE.Vector3()).distanceTo(held)).toBeLessThan(0.005);
    const w0 = robot.wristInCarriage('R');
    const hand = { pos: w0.pos.clone(), quat: w0.quat.clone() };
    robot.targets.wristPos.R = hand.pos.clone();
    robot.targets.wristQuat.R = hand.quat.clone();
    run(w, robot, 0.1);
    expect(robot.engaged.R).toBe(true);
    robot.targets.wristPos.R = hand.pos.clone().add(new THREE.Vector3(0, 0.15, 0));
    run(w, robot, 1.5);
    expect(robot.wristInCarriage('R').pos.y).toBeGreaterThan(hand.pos.y + 0.12);
  });

  it('the hands can meet in the middle in front of the chest and touch, without passing through each other', async () => {
    const { w, robot } = await setup({ arms: 'rest' });
    run(w, robot, 0.3);
    for (const sd of ['L', 'R'] as const) robot.targets.wristQuat[sd] = robot.geo.wristRestQuat[sd].clone();
    const tcp = (sd: 'L' | 'R') => robot.j[`TCP_${sd}`].getWorldPosition(new THREE.Vector3());
    robot.targets.wristPos.R = toC(robot, -0.08, 1.1, -0.4);
    robot.targets.wristPos.L = toC(robot, 0.08, 1.1, -0.4);
    let worstOverlap = 0;
    for (let i = 0; i < 8; i++) {
      run(w, robot, 0.5);
      worstOverlap = Math.max(worstOverlap, robot.clawOverlap());
      expect(tcp('R').x, 'claws crossed through each other').toBeGreaterThan(tcp('L').x);
    }
    expect(robot.clawGap(), 'claws did not touch').toBeLessThan(0.005);
    expect(worstOverlap, 'claws pushed into each other').toBeLessThan(0.004);
  });

  it('an arm swung inward is stopped by the robot’s own torso', async () => {
    const { w, robot } = await setup();
    run(w, robot, 0.3);
    robot.targets.wristQuat.R = robot.wristInCarriage('R').quat.clone();
    robot.targets.wristPos.R = toC(robot, -0.1, 0.75, 0);
    const target = robot.targets.wristPos.R.clone();
    run(w, robot, 3.0);
    expect(robot.depth(new Set(['R'] as const), true)).toBeLessThan(0.003);
    expect(robot.wristInCarriage('R').pos.distanceTo(target)).toBeGreaterThan(0.05);
  });

  it('a natural reach forward and inward (to a glass in front of the robot) gets there without pausing', async () => {
    const { w, robot } = await setup({ arms: 'rest' });
    run(w, robot, 0.25);
    robot.targets.wristQuat.L = robot.geo.wristRestQuat.L.clone();
    const start = robot.wristInCarriage('L').pos.clone();
    const goal = new THREE.Vector3(-0.106, 0.335, -0.484);
    for (let i = 0; i < 250; i++) {
      robot.targets.wristPos.L = start.clone().lerp(goal, (i + 1) / 250);
      run(w, robot, DT);
    }
    run(w, robot, 2.0);
    expect(robot.engaged.L, 'arm paused during a normal reach').toBe(true);
    expect(robot.wristInCarriage('L').pos.distanceTo(goal)).toBeLessThan(0.06);
  });
});

describe('MuJoCo realism (things the old engine could not do)', () => {
  it('the arm sags a little under a 1 kg load and recovers when it is released', async () => {
    const probe = await setup({ arms: 'rest' });
    const tcp = probe.robot.j.TCP_R.getWorldPosition(new THREE.Vector3());
    const { w, robot } = await setup({ arms: 'rest', extra: canXml('load', tcp, 1.0) });
    const load = w.freeBody('load');
    w.model.body_gravcomp[load.body] = 1;
    run(w, robot, 1.2, { ...zeroCommand(), gripR: 1 });
    const unloaded = robot.j.TCP_R.getWorldPosition(new THREE.Vector3()).y;
    w.model.body_gravcomp[load.body] = 0;
    run(w, robot, 1.0, { ...zeroCommand(), gripR: 1 });
    const loaded = robot.j.TCP_R.getWorldPosition(new THREE.Vector3()).y;
    const sag = unloaded - loaded;
    expect(sag, 'no sag at all: the arm is not feeling the load').toBeGreaterThan(0.001);
    expect(sag, 'sagged like a wet noodle').toBeLessThan(0.03);
    expect(pos(load).distanceTo(robot.j.TCP_R.getWorldPosition(new THREE.Vector3()))).toBeLessThan(0.05);
  });

  it('a load past the motors’ torque limit cannot be lifted: the arm stalls instead of snapping', async () => {
    const probe = await setup({ arms: 'rest' });
    const tcp = probe.robot.j.TCP_R.getWorldPosition(new THREE.Vector3());
    // 12 kg (a full stock pot) held at the hand ~0.5 m out: far beyond a 35 N·m shoulder
    const { w, robot } = await setup({ arms: 'rest', extra: canXml('pot', tcp, 12) });
    const pot = w.freeBody('pot');
    w.model.body_gravcomp[pot.body] = 1;
    run(w, robot, 1.2, { ...zeroCommand(), gripR: 1 });
    w.model.body_gravcomp[pot.body] = 0;
    const wr = robot.wristInCarriage('R');
    robot.targets.wristPos.R = wr.pos.clone().add(new THREE.Vector3(0, 0.25, 0)); // try to lift it 25 cm
    robot.targets.wristQuat.R = wr.quat.clone();
    let wristPrev = robot.j.JNT_WristYaw_R.getWorldPosition(new THREE.Vector3());
    let maxSpeed = 0;
    run(w, robot, 2.0, { ...zeroCommand(), gripR: 1 }, () => {
      const p = robot.j.JNT_WristYaw_R.getWorldPosition(new THREE.Vector3());
      maxSpeed = Math.max(maxSpeed, p.distanceTo(wristPrev) / DT);
      wristPrev = p;
    });
    expect(robot.wristInCarriage('R').pos.y, 'lifted a load beyond its motors').toBeLessThan(wr.pos.y + 0.1);
    expect(maxSpeed, 'the arm flicked').toBeLessThan(1.5);
  });

  it('the base is driven through wheel grip: pushing a wall, the wheels slip at the traction/motor limit instead of shoving through', async () => {
    const { w, robot } = await setup({ statics: [FLOOR(), box([0, 0.5, -0.45], [1, 0.5, 0.1], 'wall')] });
    run(w, robot, 3.0, { ...zeroCommand(), forward: 1 });
    const z = pos(robot.base).z;
    expect(z, 'drove through the wall').toBeGreaterThan(-0.45 + 0.1 + 0.27 - 0.005);
    expect(robot.blocked.base || robot.speed < 0.05).toBe(true);
    expect(ROBOT_DYNAMICS.driveForce).toBeGreaterThan(0);
  });

  it('leaning fully forward holding a 1 kg item does not tip the robot', async () => {
    const probe = await setup({ arms: 'rest' });
    const tcp = probe.robot.j.TCP_R.getWorldPosition(new THREE.Vector3());
    const { w, robot } = await setup({ arms: 'rest', extra: canXml('load', tcp, 1.0) });
    const load = w.freeBody('load');
    w.model.body_gravcomp[load.body] = 1;
    run(w, robot, 1.2, { ...zeroCommand(), gripR: 1 });
    w.model.body_gravcomp[load.body] = 0;
    robot.targets.hip = ROBOT.hip.max;
    const wr = robot.wristInCarriage('R');
    robot.targets.wristPos.R = wr.pos.clone().add(new THREE.Vector3(0, 0, -0.25));
    robot.targets.wristQuat.R = wr.quat.clone();
    run(w, robot, 3.0, { ...zeroCommand(), gripR: 1 });
    const r = robot.base.rotation();
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w));
    expect(up.y, 'robot tipped').toBeGreaterThan(0.995);
    expect(robot.state.hip).toBeGreaterThan(ROBOT.hip.max - 0.08);
  });
});

void (0 as unknown as Prop);
