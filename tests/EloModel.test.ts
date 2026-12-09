import { describe, it, expect, afterEach } from 'vitest';
import * as THREE from 'three';
import type { SceneMeta, ShapeDef } from '../src/physics/sceneMeta';
import { buildWorldXml } from '../src/physics/mujoco/buildWorldXml';
import { MjWorld } from '../src/physics/mujoco/MjWorld';
import { ELO, bodyName } from '../src/robot/elo/model';
import { buildEloXml } from '../src/robot/elo/buildXml';

const worlds: MjWorld[] = [];
afterEach(() => {
  while (worlds.length) worlds.pop()!.dispose();
});
const FLOOR: ShapeDef = {
  kind: 'box', hx: 5, hy: 0.05, hz: 5, r: 0, hh: 0, volume: 1, pos: new THREE.Vector3(0, -0.05, 0), quat: new THREE.Quaternion(), friction: 0.5, restitution: 0, name: 'floor',
};
async function world(spawn = new THREE.Vector3(), yaw = 0) {
  const meta: SceneMeta = { statics: [FLOOR], props: [], parts: [], zones: [], spawn: new THREE.Vector3() };
  const w = await MjWorld.create(buildWorldXml(meta, buildEloXml({ pos: spawn, yaw })));
  worlds.push(w);
  return w;
}
const geomName = (w: MjWorld, g: number) => {
  const names: Uint8Array = w.model.names;
  let s = '';
  for (let i = w.model.name_geomadr[g]; names[i] !== 0; i++) s += String.fromCharCode(names[i]);
  return s;
};

describe('the MuJoCo robot built from the CAD description', () => {
  it('has one body per link, with the weight the description gives it', async () => {
    const w = await world();
    for (const l of ELO.links) {
      const b = w.bodyId(bodyName(l.name));
      expect(w.model.body_mass[b], l.name).toBeCloseTo(l.mass, 5);
    }
    expect(w.model.body_subtreemass[w.bodyId(bodyName('base'))]).toBeCloseTo(ELO.mass, 3);
  });

  it('in its zero pose every joint and every centre of mass is where the CAD has it', async () => {
    const w = await world();
    const p = new THREE.Vector3();
    for (const j of ELO.joints) {
      w.bodyPos(w.bodyId(bodyName(j.child)), p);
      expect(p.distanceTo(new THREE.Vector3(...j.pos)), j.name).toBeLessThan(1e-6);
      const id = w.jointId(j.name);
      const ax = w.data.xaxis;
      const dot = ax[3 * id] * j.axis[0] + ax[3 * id + 1] * j.axis[1] + ax[3 * id + 2] * j.axis[2];
      if (j.type !== 'ball') expect(dot, j.name).toBeCloseTo(1, 6);
    }
    for (const l of ELO.links) {
      const b = w.bodyId(bodyName(l.name));
      const c = w.data.xipos;
      expect(Math.hypot(c[3 * b] - l.com[0], c[3 * b + 1] - l.com[1], c[3 * b + 2] - l.com[2]), l.name).toBeLessThan(1e-5);
    }
  });

  it("turns each wheel's own frame so that its x axis is the axle", async () => {
    const w = await world();
    for (const name of ['wheel_front', 'wheel_right', 'wheel_left']) {
      const j = ELO.joints.find((x) => x.name === name)!;
      const x = new THREE.Vector3(1, 0, 0).applyQuaternion(w.bodyQuat(w.bodyId(bodyName(name))));
      expect(x.distanceTo(new THREE.Vector3(...j.axis).normalize()), name).toBeLessThan(1e-6);
      // ...and its inertia about that axis is still the wheel's inertia about its axle
      const b = w.bodyId(bodyName(name));
      const iq = w.model.body_iquat;
      const principal = new THREE.Quaternion(iq[4 * b + 1], iq[4 * b + 2], iq[4 * b + 3], iq[4 * b]);
      let aboutX = 0;
      for (let k = 0; k < 3; k++) {
        const axis = new THREE.Vector3(k === 0 ? 1 : 0, k === 1 ? 1 : 0, k === 2 ? 1 : 0).applyQuaternion(principal);
        aboutX += w.model.body_inertia[3 * b + k] * axis.x * axis.x;
      }
      const [xx, yy, zz, xy, xz, yz] = ELO.links.find((l) => l.name === name)!.inertia;
      const a = new THREE.Vector3(...j.axis).normalize();
      const aboutAxle = a.x * a.x * xx + a.y * a.y * yy + a.z * a.z * zz + 2 * (a.x * a.y * xy + a.x * a.z * xz + a.y * a.z * yz);
      expect(aboutX / aboutAxle, name).toBeCloseTo(1, 4);
      // ...and the same about the other two, which stand for the rollers: a ball that is not
      // lopsided does not wobble when it turns two ways at once
      expect(w.model.body_inertia[3 * b + 1] / aboutAxle, name).toBeCloseTo(1, 4);
      expect(w.model.body_inertia[3 * b + 2] / aboutAxle, name).toBeCloseTo(1, 4);
      // a wheel is heaviest to turn about its axle
      expect(aboutAxle, name).toBeGreaterThan(Math.min(xx, yy, zz) * 1.2);
    }
  });

  it('keeps each joint within the range worked out from the CAD', async () => {
    const w = await world();
    for (const j of ELO.joints) {
      if (!j.range) continue;
      const id = w.jointId(j.name);
      expect(w.model.jnt_range[2 * id], j.name).toBeCloseTo(j.range[0], 4);
      expect(w.model.jnt_range[2 * id + 1], j.name).toBeCloseTo(j.range[1], 4);
    }
  });

  it('stands on its three wheels: each touches the floor, and nothing else of the robot touches anything', async () => {
    const w = await world();
    const touching: string[] = [];
    for (const c of w.contacts()) touching.push([geomName(w, c.geom1), geomName(w, c.geom2)].sort().join(' + '));
    expect(touching.sort()).toEqual(['rw_wheel_front + w0_floor', 'rw_wheel_left + w0_floor', 'rw_wheel_right + w0_floor']);
    for (const c of w.contacts()) expect(Math.abs(c.depth)).toBeLessThan(1e-4);
  });

  it('is placed where it is told to start, turned the way it is told to face', async () => {
    const w = await world(new THREE.Vector3(1.5, 0, -2), Math.PI / 2);
    // the front wheel is 0.246 m in front of the centre; facing +90 degrees about up, "in front" is -x
    const p = w.bodyPos(w.bodyId(bodyName('wheel_front')));
    expect(p.x).toBeCloseTo(1.5 - 0.246063, 4);
    expect(p.z).toBeCloseTo(-2, 4);
    expect(p.y).toBeCloseTo(ELO.wheels.radius, 4);
  });

  it('ties the lift stages and the fingers together as the description says', async () => {
    const w = await world();
    expect(w.model.neq).toBe(ELO.couplings.length);
    // rounded shells for the torso and the head
    expect(w.model.nmesh).toBe(ELO.links.reduce((n, l) => n + l.shapes.filter((s) => s.type === 'hull').length, 0));
  });

  it('the wheels touch only the floor: a wall beside a wheel stops the base shell, not the wheel', async () => {
    const wall: ShapeDef = { ...FLOOR, name: 'wall', hx: 1, hy: 0.2, hz: 0.01, pos: new THREE.Vector3(0, 0.2, -0.3) };
    const meta: SceneMeta = { statics: [FLOOR, wall], props: [], parts: [], zones: [], spawn: new THREE.Vector3() };
    const w = await MjWorld.create(buildWorldXml(meta, buildEloXml({})));
    worlds.push(w);
    // the wall's face is 0.29 m in front of the centre: 16 mm clear of the shell (0.274), but 24 mm
    // inside the ball that stands in for the front wheel (0.246 + 0.0685)
    const names = w.contacts().map((c) => [geomName(w, c.geom1), geomName(w, c.geom2)].sort().join(' + '));
    expect(names.some((n) => n.includes('wall'))).toBe(false);
  });
});
