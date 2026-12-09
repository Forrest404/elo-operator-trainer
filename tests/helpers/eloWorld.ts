import * as THREE from 'three';
import type { SceneMeta, ShapeDef } from '../../src/physics/sceneMeta';
import { buildWorldXml } from '../../src/physics/mujoco/buildWorldXml';
import { MjWorld } from '../../src/physics/mujoco/MjWorld';
import { buildEloXml } from '../../src/robot/elo/buildXml';
import { eloDrive } from '../../src/robot/elo/motors';
import { bodyName } from '../../src/robot/elo/model';

export const FLOOR: ShapeDef = {
  kind: 'box', hx: 8, hy: 0.05, hz: 8, r: 0, hh: 0, volume: 1, pos: new THREE.Vector3(0, -0.05, 0), quat: new THREE.Quaternion(), friction: 0.5, restitution: 0, name: 'floor',
};
/** A fixed box: half sizes and centre. */
export const box = (name: string, half: [number, number, number], pos: [number, number, number]): ShapeDef => ({
  ...FLOOR, name, hx: half[0], hy: half[1], hz: half[2], pos: new THREE.Vector3(...pos),
});

/** The robot with its motors, standing on a floor, with whatever else is put in the room. */
export async function eloWorld(o: { statics?: ShapeDef[]; pos?: { x: number; z: number }; yaw?: number } = {}) {
  const meta: SceneMeta = { statics: [FLOOR, ...(o.statics ?? [])], props: [], parts: [], zones: [], spawn: new THREE.Vector3() };
  return MjWorld.create(buildWorldXml(meta, buildEloXml({ ...eloDrive(), pos: o.pos, yaw: o.yaw })));
}

export function run(w: MjWorld, seconds: number, each?: (t: number) => void) {
  const n = Math.round(seconds / w.timestep);
  for (let i = 0; i < n; i++) {
    each?.(i * w.timestep);
    w.step();
  }
}

/** Where the base is and which way the robot faces (rad about up; 0 faces -Z, positive turns left). */
export function basePose(w: MjWorld) {
  const b = w.bodyId(bodyName('base'));
  const p = w.bodyPos(b);
  const f = new THREE.Vector3(0, 0, -1).applyQuaternion(w.bodyQuat(b));
  return { x: p.x, y: p.y, z: p.z, yaw: Math.atan2(-f.x, -f.z) };
}

export const geomName = (w: MjWorld, g: number) => {
  const names: Uint8Array = w.model.names;
  let s = '';
  for (let i = w.model.name_geomadr[g]; names[i] !== 0; i++) s += String.fromCharCode(names[i]);
  return s;
};
