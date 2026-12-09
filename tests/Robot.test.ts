import { describe, it, expect, beforeAll, afterAll } from 'vitest';
import * as THREE from 'three';
import { loadGlb } from './helpers/assets';
import { eloWorld } from './helpers/eloWorld';
import { Robot, restJoints } from '../src/robot/Robot';
import { ELO, JOINT_INDEX, SIDES, WHEELS, bodyName, coupled, fingerprint, joint, ROBOT_ID } from '../src/robot/elo/model';
import { ARMS } from '../src/robot/elo/kinematics';
import { GRIPPERS } from '../src/robot/elo/gripper';
import { BODY } from '../src/config';
import type { MjWorld } from '../src/physics/mujoco/MjWorld';

let model: THREE.Group;
let w: MjWorld;
beforeAll(async () => {
  model = await loadGlb('robot.glb');
  w = await eloWorld();
});
afterAll(() => w.dispose());

const fresh = () => new Robot(model.clone(true));
/** The drawn robot as it stands now: the nodes moved to the joint list, and their places in the room worked out. */
const shown = (robot: Robot) => {
  robot.syncRootToBase(1);
  robot.applyPose();
  robot.root.updateMatrixWorld(true);
  return robot;
};
const world = (robot: Robot, node: string) => robot.j[node].getWorldPosition(new THREE.Vector3());

/** Joint values well away from zero, inside every limit; the joints that only follow another are worked out from it. */
function madeUp(seed: number): number[] {
  let s = seed;
  const next = () => (s = (s * 16807) % 2147483647) / 2147483647;
  const q = ELO.joints.map((j) => {
    if (j.type === 'ball' || !j.range) return 0;
    const [lo, hi] = j.range;
    return lo + (0.15 + 0.7 * next()) * (hi - lo);
  });
  return coupled(q);
}

describe('the robot as the trainer draws it', () => {
  it('starts at rest: the lift part way out, upright, the hands out in front, the claws open', () => {
    const robot = fresh();
    expect(robot.q).toHaveLength(ELO.joints.length);
    expect(robot.q).toEqual(restJoints());
    expect(robot.state.lift).toBeCloseTo(BODY.lift.rest, 9);
    expect(robot.state.lean).toBe(0);
    expect(robot.state.pan).toBe(0);
    expect(robot.state.tilt).toBe(0);
    for (const s of SIDES) {
      expect(robot.arm(s)).toEqual(ARMS[s].rest);
      expect(robot.q[JOINT_INDEX[`${s}_grip`]]).toBeCloseTo(GRIPPERS[s].open, 9);
      expect(Math.abs(robot.opening(s) - GRIPPERS[s].widest), `${s} claw is not wide open`).toBeLessThan(0.001);
    }
    for (const n of WHEELS) expect(robot.q[JOINT_INDEX[n]]).toBe(0);
  });

  it('leaning forward is the hip joint turned the other way', () => {
    const robot = fresh();
    robot.q[JOINT_INDEX.hip] = -0.3;
    robot.applyPose();
    expect(robot.state.lean).toBeCloseTo(0.3, 9);
    const head = world(shown(robot), 'JNT_pan');
    expect(head.z, 'the neck has gone forward').toBeLessThan(joint('pan').pos[2] - 0.03);
  });

  it('puts every drawn part where the physics has it, for any joint values', () => {
    for (const seed of [3, 71, 1234]) {
      const q = madeUp(seed);
      for (const j of ELO.joints) {
        if (j.type === 'ball') continue;
        w.qpos[w.jointQposAdr(w.jointId(j.name))] = q[JOINT_INDEX[j.name]];
      }
      w.forward();
      const robot = fresh();
      for (let i = 0; i < q.length; i++) robot.q[i] = q[i];
      shown(robot);
      const p = new THREE.Vector3();
      const o = new THREE.Quaternion();
      for (const j of ELO.joints) {
        if (j.type === 'ball') continue;
        const node = robot.j[`JNT_${j.name}`];
        const b = w.bodyId(bodyName(j.child));
        expect(node.getWorldPosition(p).distanceTo(w.bodyPos(b)), `${j.name} is in the wrong place`).toBeLessThan(2e-5);
        expect(node.getWorldQuaternion(o).angleTo(w.bodyQuat(b)), `${j.name} is turned wrong`).toBeLessThan(1e-4);
      }
    }
  });

  it('turns each wheel about its axle', () => {
    const robot = fresh();
    WHEELS.forEach((n, i) => (robot.q[JOINT_INDEX[n]] = 0.4 + i));
    shown(robot);
    WHEELS.forEach((n, i) => {
      const node = robot.j[`JNT_${n}`];
      const axle = new THREE.Vector3(...joint(n).axis).normalize();
      const turned = new THREE.Quaternion().setFromAxisAngle(axle, 0.4 + i);
      expect(node.quaternion.angleTo(turned), n).toBeLessThan(1e-6);
      expect(node.position.distanceTo(new THREE.Vector3(...joint(n).pos)), `${n} stays on its axle`).toBeLessThan(1e-6);
    });
  });

  it('knows where a wrist and the point between its fingertips are from the joint angles alone, wherever the robot stands', () => {
    const robot = fresh();
    const q = madeUp(99);
    for (let i = 0; i < q.length; i++) robot.q[i] = q[i];
    robot.stand(0.7, -1.2, 0.9);
    shown(robot);
    const C = robot.carriageMatrix();
    const Cinv = C.clone().invert();
    const turn = new THREE.Quaternion().setFromRotationMatrix(C);
    for (const s of SIDES) {
      const wrist = robot.wristInCarriage(s);
      const node = robot.j[`JNT_${s}_j7`];
      expect(wrist.pos.distanceTo(world(robot, `JNT_${s}_j7`).applyMatrix4(Cinv)), `${s} wrist`).toBeLessThan(2e-5);
      expect(turn.clone().multiply(wrist.quat).angleTo(node.getWorldQuaternion(new THREE.Quaternion())), `${s} wrist turned`).toBeLessThan(1e-4);
      expect(robot.tcp(s).distanceTo(world(robot, `TCP_${s}`)), `${s} fingertips`).toBeLessThan(2e-5);
    }
  });

  it('the carriage frame is the base frame raised by the lift: it does not lean with the torso', () => {
    const robot = fresh();
    robot.q[JOINT_INDEX.lift_a] = 0.1;
    robot.q[JOINT_INDEX.lift_b] = 0.2;
    robot.q[JOINT_INDEX.hip] = -0.5;
    robot.stand(1, 2, 0);
    shown(robot);
    const C = robot.carriageMatrix();
    expect(new THREE.Vector3().setFromMatrixPosition(C).toArray()).toEqual([1, expect.closeTo(0.3, 9), 2]);
    expect(new THREE.Quaternion().setFromRotationMatrix(C).angleTo(new THREE.Quaternion())).toBeLessThan(1e-9);
    // the hip's own line stays put in it when the torso leans
    const hip = world(robot, 'JNT_hip').applyMatrix4(C.clone().invert());
    expect(hip.distanceTo(new THREE.Vector3(...joint('hip').pos))).toBeLessThan(1e-6);
  });

  it('measures the rest pose the operator lines up with', () => {
    const robot = shown(fresh());
    const Cinv = robot.carriageMatrix().invert();
    expect(robot.geo.eyeRest.distanceTo(world(robot, 'EYE_Cam').applyMatrix4(Cinv))).toBeLessThan(1e-5);
    expect(robot.geo.hip.toArray()).toEqual(joint('hip').pos);
    for (const s of SIDES) {
      const now = robot.wristInCarriage(s);
      expect(robot.geo.wristRest[s].distanceTo(now.pos)).toBeLessThan(1e-9);
      expect(robot.geo.wristRestQuat[s].angleTo(now.quat)).toBeLessThan(1e-6);
      // the hand's axes the way a controller has them: -Z along the claw, which points ahead at rest; Y up
      const axes = robot.geo.restHandAxes[s];
      expect(new THREE.Vector3(0, 0, -1).applyQuaternion(axes).z).toBeLessThan(-0.95);
      expect(new THREE.Vector3(0, 1, 0).applyQuaternion(axes).y).toBeGreaterThan(0.95);
      expect(robot.geo.wristRestQuat[s].clone().multiply(robot.geo.handFrame[s]).angleTo(axes)).toBeLessThan(1e-6);
      // and the claw really does point ahead: the fingertips are in front of the wrist
      const tip = robot.tcp(s).applyMatrix4(Cinv);
      expect(tip.z).toBeLessThan(now.pos.z - 0.05);
      expect(Math.abs(tip.y - now.pos.y)).toBeLessThan(0.02);
    }
    expect(robot.geo.wristRest.R.x).toBeCloseTo(-robot.geo.wristRest.L.x, 2);
  });

  it('keeps one mesh for each link, with its colours, catching shadows', () => {
    const robot = fresh();
    let meshes = 0;
    robot.root.traverse((o) => {
      const m = o as THREE.Mesh;
      if (!m.isMesh) return;
      meshes++;
      expect(m.name.startsWith('VIS_'), m.name).toBe(true);
      expect(m.geometry.getAttribute('color'), `${m.name} lost its colours`).toBeTruthy();
      expect(m.receiveShadow, m.name).toBe(true);
    });
    expect(meshes).toBe(ELO.links.length);
  });

  it('casts a shadow from every part that shows in one: not from the claws\' small moving parts, nor from the wheels under the base', () => {
    // each part that casts is drawn a second time for the shadow, and a headset can only draw so many
    const robot = fresh();
    const casts = (name: string) => (robot.j[`VIS_${name}`] as THREE.Mesh).castShadow;
    const none = [...WHEELS, ...SIDES.flatMap((s) => [`${s}_cam`, `${s}_rod_u`, `${s}_rod_l`, `${s}_outer_u`, `${s}_outer_l`, `${s}_pad_u`, `${s}_pad_l`])];
    for (const name of none) expect(casts(name), name).toBe(false);
    for (const link of ELO.links) if (!none.includes(link.name)) expect(casts(link.name), link.name).toBe(true);
  });
});

describe('telling two robots apart', () => {
  it('the same description gives the same short name; any change to a joint gives another', () => {
    expect(ROBOT_ID).toBe(fingerprint(ELO.joints));
    expect(ROBOT_ID).toMatch(/^elo-\d+-[0-9a-f]{8}$/);
    const moved = ELO.joints.map((j) => ({ ...j }));
    moved[5] = { ...moved[5], pos: [moved[5].pos[0], moved[5].pos[1] + 0.001, moved[5].pos[2]] };
    expect(fingerprint(moved)).not.toBe(ROBOT_ID);
    const limited = ELO.joints.map((j) => ({ ...j }));
    limited[9] = { ...limited[9], range: [-1, 1] };
    expect(fingerprint(limited)).not.toBe(ROBOT_ID);
    expect(fingerprint(ELO.joints.slice(1))).not.toBe(ROBOT_ID);
  });

  it('joints that only follow another are worked out from it', () => {
    const q = ELO.joints.map(() => 0);
    q[JOINT_INDEX.lift_a] = 0.12;
    q[JOINT_INDEX.R_grip] = 0.7;
    coupled(q);
    expect(q[JOINT_INDEX.lift_b]).toBeCloseTo(0.12, 9);
    expect(q[JOINT_INDEX.R_rod_u]).toBeCloseTo(GRIPPERS.R.finger('u', 0.7), 2);
    expect(q[JOINT_INDEX.R_pad_u]).toBeCloseTo(-q[JOINT_INDEX.R_rod_u], 9);
    expect(q[JOINT_INDEX.R_pad_l]).toBeCloseTo(-q[JOINT_INDEX.R_rod_l], 9);
    expect(q[JOINT_INDEX.L_rod_u]).toBe(0);
  });
});
