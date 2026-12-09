import { describe, it, expect, afterEach } from 'vitest';
import * as THREE from 'three';
import type { SceneMeta, ShapeDef } from '../src/physics/sceneMeta';
import { buildWorldXml } from '../src/physics/mujoco/buildWorldXml';
import { MjWorld } from '../src/physics/mujoco/MjWorld';
import { MUJOCO, SERVO } from '../src/config';
import { ELO, bodyName, joint } from '../src/robot/elo/model';
import { buildEloXml } from '../src/robot/elo/buildXml';
import { LIFT_ACTUATOR, SERVO_JOINTS, WHEEL_JOINTS, damperPerStep, driveOf, eloDrive, loadInertia, motorOf, motorSlots, motorXml, peakTorque, servoGains } from '../src/robot/elo/motors';

const worlds: MjWorld[] = [];
afterEach(() => {
  while (worlds.length) worlds.pop()!.dispose();
});

/**
 * One motor on a test bench: its joint alone, with the rotor inertia and gear friction the robot
 * gives it, turning a flywheel. `stop` puts end stops 1 degree either side.
 */
async function bench(name: string, o: { stop?: boolean; load?: number } = {}) {
  const d = driveOf(name);
  const ball = joint(name).type === 'ball';
  const I = o.load ?? 1e-5;
  const xml = `<mujoco><compiler angle="radian" autolimits="true"/><option timestep="0.002" gravity="0 0 0" integrator="implicitfast"/>
<worldbody><body${ball ? ` quat="${axleQuat(name)}"` : ''}>
<joint name="${name}" type="${ball ? 'ball' : 'hinge'}" ${ball ? '' : 'axis="0 0 1"'} armature="${d.armature}" frictionloss="${ball ? 0 : d.frictionloss}" ${o.stop ? 'range="-0.0175 0.0175"' : ''}/>
<inertial pos="0 0 0" mass="0.1" diaginertia="${I} ${I} ${I}"/>
</body></worldbody>
<actuator>${motorXml(name)}</actuator></mujoco>`;
  const w = await MjWorld.create(xml);
  worlds.push(w);
  return w;
}
/** a wheel's body is turned so that its own x axis is the axle, as on the robot */
const axleQuat = (name: string) => {
  const q = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(1, 0, 0), new THREE.Vector3(...joint(name).axis).normalize());
  return `${q.w} ${q.x} ${q.y} ${q.z}`;
};
const run = (w: MjWorld, seconds: number, each?: () => void) => {
  for (let i = 0; i < Math.round(seconds / w.timestep); i++) {
    w.step();
    each?.();
  }
};
/** the straight line a motor's torque falls along as it speeds up: from this torque at rest to none at top speed */
const line = (name: string) => {
  const m = motorOf(name);
  return m.drive === 'voltage' ? m.stall : m.stall * SERVO.currentHeadroom;
};

describe('each joint motor on the bench', () => {
  it('every motor-driven joint is a servo or a wheel, and each has a motor from the table', () => {
    expect([...SERVO_JOINTS, ...WHEEL_JOINTS].sort()).toEqual(ELO.joints.filter((j) => j.motor).map((j) => j.name).sort());
    expect(SERVO_JOINTS).toHaveLength(19);
    expect(WHEEL_JOINTS).toHaveLength(3);
  });

  it('pushes with its peak torque against a stop, and no more', async () => {
    for (const name of SERVO_JOINTS) {
      const w = await bench(name, { stop: true });
      const s = motorSlots(w, name);
      w.ctrl[s.adr] = 1;
      run(w, 0.5);
      expect(w.actuatorForce[s.id], name).toBeGreaterThan(0.99 * peakTorque(name));
      expect(w.actuatorForce[s.id], name).toBeLessThan(1.001 * peakTorque(name));
      w.ctrl[s.adr] = -1;
      run(w, 0.5);
      expect(w.actuatorForce[s.id], name).toBeLessThan(-0.99 * peakTorque(name));
    }
  });

  it('with nothing to turn, runs at its no-load speed less what its gear friction costs', async () => {
    for (const name of SERVO_JOINTS) {
      const m = motorOf(name);
      const w = await bench(name);
      w.ctrl[motorSlots(w, name).adr] = 1e4; // told to go far away: flat out
      run(w, 1.5);
      const expected = m.no_load * (1 - m.friction / line(name));
      expect(w.qvel[0] / expected, name).toBeGreaterThan(0.98);
      expect(w.qvel[0] / expected, name).toBeLessThan(1.02);
      expect(w.qvel[0], name).toBeLessThan(m.no_load);
    }
  });

  it('gives less torque the faster it turns: a voltage-driven servo along a straight line, a current-driven motor flat and then falling', async () => {
    for (const name of SERVO_JOINTS) {
      const m = motorOf(name);
      const w = await bench(name);
      const s = motorSlots(w, name);
      w.ctrl[s.adr] = 1e4;
      const torqueAt = (fraction: number) => {
        w.qvel[0] = fraction * m.no_load;
        w.forward();
        return w.actuatorForce[s.id];
      };
      if (m.drive === 'voltage') {
        // (the gripper's motor is held to less than its peak: it follows the line only below that)
        expect(torqueAt(0), name).toBeCloseTo(peakTorque(name), 2);
        expect(torqueAt(0.5), name).toBeCloseTo(Math.min(peakTorque(name), 0.5 * m.stall), 2);
        expect(torqueAt(0.9) / m.stall, name).toBeCloseTo(0.1, 2);
      } else {
        expect(torqueAt(0.5), name).toBeCloseTo(m.stall, 2);
        expect(torqueAt(0.9) / m.stall, name).toBeCloseTo(SERVO.currentHeadroom * 0.1, 2);
      }
      // past its top speed it holds back instead of pushing
      expect(torqueAt(1.1), name).toBeLessThan(0);
    }
  });

  it('carrying the load it has on the robot, steps to a new angle without ringing and stops within its friction of it', async () => {
    for (const name of SERVO_JOINTS) {
      const { kp } = servoGains(name);
      const w = await bench(name, { load: loadInertia(name) });
      const s = motorSlots(w, name);
      const step = 0.1;
      w.ctrl[s.adr] = step;
      let peak = 0;
      let turns = 0;
      let last = 0;
      run(w, 2, () => {
        peak = Math.max(peak, w.qpos[0]);
        const v = Math.sign(w.qvel[0]);
        if (v !== 0 && last !== 0 && v !== last) turns++;
        if (v !== 0) last = v;
      });
      expect(peak, `${name} overshoot`).toBeLessThan(step * 1.1);
      expect(turns, `${name} reversals`).toBeLessThanOrEqual(1);
      expect(Math.abs(w.qpos[0] - step), `${name} rests at`).toBeLessThan(motorOf(name).friction / kp + 1e-3);
      expect(Math.abs(w.qvel[0]), name).toBeLessThan(1e-3);
    }
  });

  it('a wheel motor holds the speed it is told, about its axle only, and tops out at its no-load speed', async () => {
    for (const name of WHEEL_JOINTS) {
      const m = motorOf(name);
      const w = await bench(name);
      const s = motorSlots(w, name);
      // a ball joint's speeds are about the wheel's own axes: x is the axle
      const about = () => w.qvel[0];
      w.ctrl[s.adr] = 3;
      run(w, 1);
      expect(about(), name).toBeGreaterThan(2.99);
      expect(about(), name).toBeLessThan(3.01);
      expect(Math.hypot(w.qvel[1], w.qvel[2]), name).toBeLessThan(1e-3);
      w.ctrl[s.adr] = -100;
      run(w, 1);
      expect(about() / -m.no_load, name).toBeCloseTo(1, 2);
    }
  });
});

describe('the servo settings against the simulation step', () => {
  it('no servo damps harder than one step can carry: each takes off less than its whole speed error per step', () => {
    for (const name of [...SERVO_JOINTS, ...WHEEL_JOINTS]) {
      expect(damperPerStep(name, 1 / MUJOCO.hz), name).toBeGreaterThan(0);
      expect(damperPerStep(name, 1 / MUJOCO.hz), name).toBeLessThan(0.9);
    }
  });

  it('refuses to build motors that would shake at a coarser step, naming the joint', () => {
    expect(() => eloDrive()).not.toThrow();
    expect(() => eloDrive(1 / 100)).toThrow(/wheel_front.*100 steps a second/);
  });
});

describe('the robot with its motors', () => {
  const FLOOR: ShapeDef = {
    kind: 'box', hx: 5, hy: 0.05, hz: 5, r: 0, hh: 0, volume: 1, pos: new THREE.Vector3(0, -0.05, 0), quat: new THREE.Quaternion(), friction: 0.5, restitution: 0, name: 'floor',
  };
  async function robot() {
    const meta: SceneMeta = { statics: [FLOOR], props: [], parts: [], zones: [], spawn: new THREE.Vector3() };
    const w = await MjWorld.create(buildWorldXml(meta, buildEloXml(eloDrive())));
    worlds.push(w);
    return w;
  }

  it('has a motor on every driven joint and one on the lift, which pulls on both stages', async () => {
    const w = await robot();
    for (const name of [...SERVO_JOINTS, ...WHEEL_JOINTS]) expect(() => motorSlots(w, name), name).not.toThrow();
    expect(() => w.actuatorId(LIFT_ACTUATOR)).not.toThrow();
    expect(w.model.ntendon).toBe(1);
    // a servo takes two inputs (where to be, how fast to be moving), a wheel and the lift one each
    expect(w.model.nu).toBe(2 * SERVO_JOINTS.length + WHEEL_JOINTS.length + 1);
    // every joint carries its motor's rotor inertia and gear friction
    for (const name of SERVO_JOINTS) {
      const dof = w.jointDofAdr(w.jointId(name));
      expect(w.model.dof_armature[dof], name).toBeCloseTo(motorOf(name).armature, 9);
      expect(w.model.dof_frictionloss[dof], name).toBeCloseTo(motorOf(name).friction, 9);
    }
  });

  it('stands still holding the CAD pose: no joint creeps, the base does not move', async () => {
    const w = await robot();
    run(w, 3);
    for (const j of ELO.joints) {
      if (j.type === 'ball') continue;
      const q = w.qpos[w.jointQposAdr(w.jointId(j.name))];
      expect(Math.abs(q), j.name).toBeLessThan(j.type === 'slide' ? 5e-4 : 0.5 * (Math.PI / 180));
      expect(Math.abs(w.qvel[w.jointDofAdr(w.jointId(j.name))]), j.name).toBeLessThan(1e-3);
    }
    const p = w.bodyPos(w.bodyId(bodyName('base')));
    expect(Math.hypot(p.x, p.z)).toBeLessThan(1e-3);
    expect(Math.abs(p.y)).toBeLessThan(1e-3);
  });
});
