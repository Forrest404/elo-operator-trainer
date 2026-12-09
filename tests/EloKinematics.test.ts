import { describe, it, expect, afterEach } from 'vitest';
import * as THREE from 'three';
import type { MjWorld } from '../src/physics/mujoco/MjWorld';
import { ELO, SIDES, bodyName, joint } from '../src/robot/elo/model';
import { ARMS, type Pose } from '../src/robot/elo/kinematics';
import { eloWorld } from './helpers/eloWorld';

const worlds: MjWorld[] = [];
afterEach(() => {
  while (worlds.length) worlds.pop()!.dispose();
});
const D = Math.PI / 180;

/** the same "random" numbers every run */
function rng(seed: number) {
  let s = seed >>> 0;
  return () => {
    s = (Math.imul(s, 1664525) + 1013904223) >>> 0;
    return s / 4294967296;
  };
}
/** joint angles somewhere inside the middle `share` of each joint's range */
function anyPose(arm: (typeof ARMS)['L'], rand: () => number, share = 0.8) {
  return arm.lower.map((lo, i) => {
    const hi = arm.upper[i];
    const mid = (lo + hi) / 2;
    return mid + (rand() - 0.5) * (hi - lo) * share;
  });
}
const angleBetween = (a: THREE.Quaternion, b: THREE.Quaternion) => a.angleTo(b);

describe('where the arm puts its wrist for given joint angles', () => {
  it('has seven joints a side, with the limits and motors of the description', () => {
    for (const S of SIDES) {
      const arm = ARMS[S];
      expect(arm.joints).toEqual(ELO.arms[S].joints);
      expect(arm.joints).toHaveLength(7);
      arm.joints.forEach((name, i) => {
        expect([arm.lower[i], arm.upper[i]], name).toEqual(joint(name).range);
        expect(arm.speed[i], name).toBeGreaterThan(200 * D);
        expect(arm.speed[i], name).toBeLessThan(ELO.motors[joint(name).motor!].no_load);
      });
    }
  });

  it('in the CAD pose the wrist is at joint 7, square to the robot', () => {
    for (const S of SIDES) {
      const p = ARMS[S].fk([0, 0, 0, 0, 0, 0, 0]);
      expect(p.pos.distanceTo(new THREE.Vector3(...joint(`${S}_j7`).pos))).toBeLessThan(1e-9);
      expect(angleBetween(p.quat, new THREE.Quaternion())).toBeLessThan(1e-9);
    }
  });

  it('agrees with the physics model for any joint angles (a hundredth of a millimetre)', async () => {
    const w = await eloWorld();
    worlds.push(w);
    const rand = rng(7);
    for (const S of SIDES) {
      const arm = ARMS[S];
      const hand = w.bodyId(bodyName(ELO.arms[S].hand));
      const elbow = w.bodyId(bodyName(`${S}_link4`));
      for (let n = 0; n < 25; n++) {
        const q = anyPose(arm, rand, 1);
        arm.joints.forEach((name, i) => (w.qpos[w.jointQposAdr(w.jointId(name))] = q[i]));
        w.forward();
        const p = arm.fk(q);
        expect(p.pos.distanceTo(w.bodyPos(hand)), `${S} ${n}`).toBeLessThan(1e-5);
        expect(angleBetween(p.quat, w.bodyQuat(hand)), `${S} ${n}`).toBeLessThan(1e-5);
        expect(arm.elbow(q).distanceTo(w.bodyPos(elbow)), `${S} ${n} elbow`).toBeLessThan(1e-5);
      }
    }
  });

  it('knows how the wrist moves when each joint turns a little', () => {
    const rand = rng(11);
    for (const S of SIDES) {
      const arm = ARMS[S];
      for (let n = 0; n < 5; n++) {
        const q = anyPose(arm, rand);
        const J = arm.jacobian(q);
        const p0 = arm.fk(q);
        for (let i = 0; i < 7; i++) {
          const h = 1e-6;
          const q1 = [...q];
          q1[i] += h;
          const p1 = arm.fk(q1);
          const v = p1.pos.clone().sub(p0.pos).divideScalar(h);
          const dq = p1.quat.clone().multiply(p0.quat.clone().invert());
          const wv = new THREE.Vector3(dq.x, dq.y, dq.z).multiplyScalar(2 / h);
          for (let r = 0; r < 3; r++) {
            expect(J[r * 7 + i], `${S} joint ${i + 1} linear ${r}`).toBeCloseTo(v.getComponent(r), 4);
            expect(J[(r + 3) * 7 + i], `${S} joint ${i + 1} angular ${r}`).toBeCloseTo(wv.getComponent(r), 4);
          }
        }
      }
    }
  });
});

describe('finding joint angles that put the wrist where it is wanted', () => {
  it('reaches any pose the arm can reach from a different starting pose, to within a millimetre and half a degree, inside the joint limits', () => {
    const rand = rng(3);
    for (const S of SIDES) {
      const arm = ARMS[S];
      let solved = 0;
      const N = 40;
      for (let n = 0; n < N; n++) {
        const goal = anyPose(arm, rand, 0.7);
        const target = arm.fk(goal);
        const start = goal.map((v, i) => Math.max(arm.lower[i], Math.min(arm.upper[i], v + (rand() - 0.5) * 1.2)));
        const r = arm.solve(target, start);
        r.q.forEach((v, i) => {
          expect(v, `${S} ${n} joint ${i + 1}`).toBeGreaterThanOrEqual(arm.lower[i] - 1e-9);
          expect(v, `${S} ${n} joint ${i + 1}`).toBeLessThanOrEqual(arm.upper[i] + 1e-9);
        });
        const got = arm.fk(r.q);
        if (got.pos.distanceTo(target.pos) < 1e-3 && angleBetween(got.quat, target.quat) < 0.5 * D) {
          solved++;
          expect(r.ok, `${S} ${n}`).toBe(true);
        }
      }
      // a local search can stop against a joint limit on the way; nearly all must get there
      expect(solved, S).toBeGreaterThanOrEqual(N - 2);
    }
  });

  it('asked for somewhere out of reach, stretches towards it and says it did not get there', () => {
    for (const S of SIDES) {
      const arm = ARMS[S];
      const far: Pose = { pos: new THREE.Vector3(S === 'L' ? -0.3 : 0.3, 0.9, -2), quat: new THREE.Quaternion() };
      const r = arm.solve(far, [0, 0, 0, 0, 0, 0, 0]);
      expect(r.ok).toBe(false);
      r.q.forEach((v, i) => {
        expect(Number.isFinite(v)).toBe(true);
        expect(v).toBeGreaterThanOrEqual(arm.lower[i] - 1e-9);
        expect(v).toBeLessThanOrEqual(arm.upper[i] + 1e-9);
      });
      // the wrist ends up out in front, most of an arm's length from the shoulder
      const got = arm.fk(r.q);
      expect(got.pos.z).toBeLessThan(-0.45);
    }
  });

  it('follows a moving target in small steps: no joint faster than its motor, the wrist on a straight line', () => {
    const dt = 0.002;
    for (const S of SIDES) {
      const arm = ARMS[S];
      const sx = S === 'L' ? -1 : 1;
      // start with the forearm out in front, the gripper pointing ahead
      const level = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2);
      const from = new THREE.Vector3(0.2 * sx, 0.7, -0.3);
      const to = new THREE.Vector3(0.05 * sx, 0.9, -0.45);
      const first = arm.solve({ pos: from, quat: level }, arm.rest);
      expect(first.ok, S).toBe(true);
      let q = first.q;
      const speed = 0.5;
      const length = from.distanceTo(to);
      const steps = Math.round(length / speed / dt);
      let worstLag = 0;
      let worstOff = 0;
      const dir = to.clone().sub(from).normalize();
      for (let k = 1; k <= steps; k++) {
        const target = { pos: from.clone().lerp(to, k / steps), quat: level };
        const next = arm.step(q, target, dt);
        next.forEach((v, i) => {
          expect(Math.abs(v - q[i]), `${S} step ${k} joint ${i + 1}`).toBeLessThanOrEqual(arm.speed[i] * dt * 1.0001);
          expect(v).toBeGreaterThanOrEqual(arm.lower[i] - 1e-9);
          expect(v).toBeLessThanOrEqual(arm.upper[i] + 1e-9);
        });
        q = next;
        const got = arm.fk(q);
        worstLag = Math.max(worstLag, got.pos.distanceTo(target.pos));
        const rel = got.pos.clone().sub(from);
        worstOff = Math.max(worstOff, rel.clone().addScaledVector(dir, -rel.dot(dir)).length());
        expect(angleBetween(got.quat, level), `${S} step ${k}`).toBeLessThan(1 * D);
      }
      expect(worstLag, `${S} lag`).toBeLessThan(0.003);
      expect(worstOff, `${S} off the line`).toBeLessThan(0.001);
    }
  });

  it('a target that jumps is still approached at motor speed, straight towards it', () => {
    const dt = 0.002;
    const arm = ARMS.R;
    const level = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2);
    const from = new THREE.Vector3(0.2, 0.7, -0.3);
    const to = new THREE.Vector3(0.25, 0.85, -0.4);
    let q = arm.solve({ pos: from, quat: level }, arm.rest).q;
    const dir = to.clone().sub(from).normalize();
    let worstOff = 0;
    for (let k = 0; k < 400; k++) {
      const next = arm.step(q, { pos: to, quat: level }, dt);
      next.forEach((v, i) => expect(Math.abs(v - q[i])).toBeLessThanOrEqual(arm.speed[i] * dt * 1.0001));
      q = next;
      const rel = arm.fk(q).pos.sub(from);
      worstOff = Math.max(worstOff, rel.clone().addScaledVector(dir, -rel.dot(dir)).length());
    }
    expect(arm.fk(q).pos.distanceTo(to)).toBeLessThan(1e-3);
    expect(worstOff).toBeLessThan(0.01);
  });

  it('following a hand that is out of reach, it stretches towards it and comes to rest there instead of hunting', () => {
    const dt = 0.002;
    const level = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2);
    for (const S of SIDES) {
      const arm = ARMS[S];
      const sx = S === 'L' ? -1 : 1;
      const shoulder = new THREE.Vector3(...joint(`${S}_j2`).pos);
      // far ahead, far up and ahead, far out to the side, far down and ahead
      for (const far of [new THREE.Vector3(0.2 * sx, 0.75, -2.4), new THREE.Vector3(0.2 * sx, 2.4, -1.2), new THREE.Vector3(2.2 * sx, 0.8, -0.6), new THREE.Vector3(0.3 * sx, -1.2, -1.2)]) {
        const target = { pos: far, quat: level };
        let q = [...arm.rest];
        let fastest = 0;
        const steps = Math.round(4 / dt);
        for (let k = 0; k < steps; k++) {
          const next = arm.step(q, target, dt);
          if (k >= steps - 250) fastest = Math.max(fastest, ...next.map((v, i) => Math.abs(v - q[i]) / dt));
          q = next;
        }
        const label = `${S} towards ${far.toArray().join(', ')}`;
        expect(fastest, `${label}: set-points still moving (rad/s)`).toBeLessThan(0.05);
        // stretched out, pointing at it
        const wrist = arm.fk(q).pos;
        const out = wrist.clone().sub(shoulder);
        expect(out.length(), `${label}: how far the wrist is from the shoulder`).toBeGreaterThan(0.44);
        expect(out.angleTo(far.clone().sub(shoulder)), `${label}: which way it points`).toBeLessThan(12 * D);
      }
    }
  });

  it('uses its spare joint to keep the elbow where an arm at rest has it: below the shoulder and out to the side, never tucked into the body', () => {
    const rand = rng(5);
    const dt = 0.002;
    for (const S of SIDES) {
      const arm = ARMS[S];
      const sx = S === 'L' ? -1 : 1;
      const shoulder = new THREE.Vector3(...joint(`${S}_j2`).pos);
      const level = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2);
      let q = [...arm.rest];
      for (let n = 0; n < 12; n++) {
        // somewhere the arm reaches comfortably: in front of the chest and belly, on its own side
        const target = { pos: new THREE.Vector3(sx * (0.15 + 0.15 * rand()), 0.6 + 0.2 * rand(), -0.33 - 0.1 * rand()), quat: level };
        for (let k = 0; k < 1500; k++) q = arm.step(q, target, dt);
        expect(arm.fk(q).pos.distanceTo(target.pos), `${S} ${n}`).toBeLessThan(2e-3);
        const e = arm.elbow(q);
        expect(e.y, `${S} ${n} elbow height`).toBeLessThan(shoulder.y - 0.1);
        expect(e.x * sx, `${S} ${n} elbow out`).toBeGreaterThan(0.12);
      }
    }
  });

  it('the rest pose holds the forearm out in front, gripper level and pointing ahead, the two arms mirrored', () => {
    const level = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2);
    const R = ARMS.R.fk(ARMS.R.rest);
    const L = ARMS.L.fk(ARMS.L.rest);
    for (const p of [R, L]) {
      expect(angleBetween(p.quat, level)).toBeLessThan(0.5 * D);
      expect(p.pos.z).toBeLessThan(-0.25);
      expect(p.pos.y).toBeGreaterThan(0.6);
      expect(p.pos.y).toBeLessThan(0.75);
    }
    expect(R.pos.x).toBeGreaterThan(0.15);
    expect(L.pos.x + R.pos.x).toBeCloseTo(0, 2);
    expect(L.pos.y).toBeCloseTo(R.pos.y, 2);
    expect(L.pos.z).toBeCloseTo(R.pos.z, 2);
    for (const S of SIDES) ARMS[S].rest.forEach((v, i) => {
      expect(v).toBeGreaterThan(ARMS[S].lower[i]);
      expect(v).toBeLessThan(ARMS[S].upper[i]);
    });
  });
});
