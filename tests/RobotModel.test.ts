import { describe, it, expect, beforeAll } from 'vitest';
import { readFileSync, statSync } from 'node:fs';
import { homedir, userInfo } from 'node:os';
import { resolve } from 'node:path';
import * as THREE from 'three';
import { ELO } from '../src/robot/elo/model';
import { loadGlb } from './helpers/assets';

/** The drawn robot (made from the CAD by blender/build_robot_cad.py) against its description. */
const FILE = 'robot.glb';
const path = resolve(__dirname, '../public/assets', FILE);

let model: THREE.Group;
beforeAll(async () => {
  model = await loadGlb(FILE);
  model.updateMatrixWorld(true);
});

const at = (name: string) => {
  const o = model.getObjectByName(name);
  if (!o) throw new Error(`the model has no ${name}`);
  return o.getWorldPosition(new THREE.Vector3());
};
const off = (p: THREE.Vector3, want: number[]) => Math.hypot(p.x - want[0], p.y - want[1], p.z - want[2]);
const meshes = () => {
  const out: THREE.Mesh[] = [];
  model.traverse((o) => {
    if ((o as THREE.Mesh).isMesh) out.push(o as THREE.Mesh);
  });
  return out;
};
const boxOf = (name: string) => new THREE.Box3().setFromObject(model.getObjectByName(name)!);

describe('the drawn robot', () => {
  it('has every joint of the description where the description puts it, unturned', () => {
    expect(off(at('ROBOT_Root'), [0, 0, 0])).toBeLessThan(1e-6);
    for (const j of ELO.joints) {
      const node = model.getObjectByName(`JNT_${j.name}`);
      expect(node, j.name).toBeTruthy();
      expect(off(at(`JNT_${j.name}`), j.pos), j.name).toBeLessThan(0.0005);
      const q = node!.getWorldQuaternion(new THREE.Quaternion());
      expect(Math.abs(q.w), j.name).toBeGreaterThan(0.999999);
      // it hangs from the joint that moves its parent link
      const parent = ELO.joints.find((p) => p.child === j.parent);
      expect(node!.parent!.name, j.name).toBe(parent ? `JNT_${parent.name}` : 'ROBOT_Root');
    }
  });

  it('draws every link as one mesh that moves with its joint', () => {
    const all = meshes();
    expect(all.length).toBe(ELO.links.length);
    for (const l of ELO.links) {
      const joint = ELO.joints.find((j) => j.child === l.name);
      const mesh = model.getObjectByName(`VIS_${l.name}`) as THREE.Mesh;
      expect(mesh?.isMesh, l.name).toBe(true);
      expect(mesh.parent!.name, l.name).toBe(joint ? `JNT_${joint.name}` : 'ROBOT_Root');
    }
  });

  it("draws a claw's moving parts on its fingers, not left behind on the frame (the hinge screws)", () => {
    // nothing of the claw's frame (link 7) is drawn round a fingertip's hinge: what is there turns with the finger
    for (const j of ELO.joints.filter((j) => /_pad_/.test(j.child))) {
      const side = j.child[0];
      const mesh = model.getObjectByName(`VIS_${side}_link7`) as THREE.Mesh;
      const pos = mesh.geometry.getAttribute('position');
      const v = new THREE.Vector3();
      let near = 0;
      for (let i = 0; i < pos.count; i++) {
        v.fromBufferAttribute(pos, i).applyMatrix4(mesh.matrixWorld);
        if (Math.hypot(v.x - j.pos[0], v.y - j.pos[1]) < 0.006) near++; // the hinge turns about z
      }
      expect(near, j.child).toBe(0);
    }
  });

  it('marks the hands and the camera', () => {
    for (const side of ['L', 'R'] as const) {
      expect(off(at(`TCP_${side}`), ELO.arms[side].tcp)).toBeLessThan(0.0005);
      expect(model.getObjectByName(`TCP_${side}`)!.parent!.name).toBe(`JNT_${side}_j7`);
    }
    expect(off(at('EYE_Cam'), ELO.eye.pos)).toBeLessThan(0.0005);
    expect(model.getObjectByName('EYE_Cam')!.parent!.name).toBe('JNT_tilt');
  });

  it('stands on the floor, as tall and as wide as the robot', () => {
    const box = new THREE.Box3().setFromObject(model);
    expect(box.min.y).toBeGreaterThan(-0.002);
    expect(box.min.y).toBeLessThan(0.01);
    expect(box.max.y).toBeGreaterThan(1.1);
    expect(box.max.y).toBeLessThan(1.3);
    expect(box.max.x - box.min.x).toBeGreaterThan(0.5);
    expect(box.max.x - box.min.x).toBeLessThan(0.6);
    // the wheels reach the floor, each about its axle (their rim is a ring of small rollers,
    // drawn coarsely, so it is not perfectly round)
    for (const w of ['wheel_front', 'wheel_right', 'wheel_left']) {
      const b = boxOf(`VIS_${w}`);
      const axle = ELO.joints.find((j) => j.name === w)!.pos;
      expect(b.min.y, w).toBeLessThan(0.006);
      expect(Math.abs((b.min.y + b.max.y) / 2 - axle[1]), w).toBeLessThan(0.006);
    }
  });

  it('has a left arm that mirrors the right', () => {
    // (the fingers are left out: the left hand is the right hand turned round, not its mirror image)
    for (const l of ELO.links.filter((x) => /^R_(link\d|cam)$/.test(x.name))) {
      const r = boxOf(`VIS_${l.name}`);
      const left = boxOf(`VIS_L_${l.name.slice(2)}`);
      expect(Math.abs(left.min.x + r.max.x), l.name).toBeLessThan(0.006);
      expect(Math.abs(left.max.x + r.min.x), l.name).toBeLessThan(0.006);
      expect(Math.abs(left.min.y - r.min.y), l.name).toBeLessThan(0.006);
      expect(Math.abs(left.max.y - r.max.y), l.name).toBeLessThan(0.006);
    }
  });

  it('is painted by vertex colours on one single-sided material', () => {
    const materials = new Set<THREE.Material>();
    for (const m of meshes()) {
      expect(m.geometry.getAttribute('color'), m.name).toBeTruthy();
      expect(m.geometry.getAttribute('normal'), m.name).toBeTruthy();
      materials.add(m.material as THREE.Material);
    }
    expect(materials.size).toBe(1);
    const material = [...materials][0] as THREE.MeshStandardMaterial;
    expect(material.vertexColors).toBe(true);
    expect(material.side).toBe(THREE.FrontSide);
    // the torso is light grey with orange lettering: both colours are there
    const c = (model.getObjectByName('VIS_torso') as THREE.Mesh).geometry.getAttribute('color');
    let orange = 0;
    let light = 0;
    for (let i = 0; i < c.count; i++) {
      if (c.getX(i) > 0.8 && c.getY(i) < 0.4 && c.getZ(i) < 0.05) orange++;
      if (c.getX(i) > 0.7 && c.getY(i) > 0.7 && c.getZ(i) > 0.7) light++;
    }
    expect(orange).toBeGreaterThan(50);
    expect(light).toBeGreaterThan(1000);
  });

  it('stays inside what a headset can draw', () => {
    let triangles = 0;
    for (const m of meshes()) triangles += (m.geometry.index ? m.geometry.index.count : m.geometry.getAttribute('position').count) / 3;
    expect(triangles).toBeLessThanOrEqual(150_000);
    expect(triangles).toBeGreaterThan(100_000);
    expect(meshes().length).toBeLessThanOrEqual(40);
    expect(statSync(path).size / 1e6).toBeLessThan(10);
  });

  it('does not carry the path of the computer it was made on', () => {
    const text = readFileSync(path).toString('latin1');
    expect(text.includes('/Users/')).toBe(false);
    expect(text.includes(homedir())).toBe(false);
    expect(text.toLowerCase().includes(userInfo().username.toLowerCase())).toBe(false);
  });
});
