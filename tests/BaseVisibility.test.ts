import { describe, it, expect, beforeAll } from 'vitest';
import * as THREE from 'three';
import { Robot } from '../src/robot/Robot';
import { BODY_RANGE } from '../src/robot/elo/body';
import { JOINT_INDEX } from '../src/robot/elo/model';
import { loadGlb } from './helpers/assets';

let model: THREE.Group;
beforeAll(async () => {
  model = await loadGlb('robot.glb');
});

/**
 * Line of sight from the robot's eye camera: the fraction of rays in the lower part of a
 * Quest-like field of view whose first hit is the mobile base (the robot's own neck and head are
 * hidden in first person, so they are skipped, as they are in the app).
 */
function baseVisibility(robot: Robot, viewPitch: number) {
  robot.applyPose();
  robot.root.updateMatrixWorld(true);
  const eye = robot.j.EYE_Cam.getWorldPosition(new THREE.Vector3());
  const head = new Set<THREE.Object3D>();
  robot.j.JNT_pan.traverse((o) => head.add(o));
  const targets: THREE.Object3D[] = [];
  robot.root.traverse((o) => {
    if ((o as THREE.Mesh).isMesh && !head.has(o)) targets.push(o);
  });
  const isBase = (o: THREE.Object3D) => o.name === 'VIS_base' || o.name.startsWith('VIS_wheel');
  const rc = new THREE.Raycaster();
  let hits = 0;
  let n = 0;
  for (let v = -45; v <= 45; v += 5) {
    for (let h = -45; h <= 45; h += 5) {
      const dir = new THREE.Vector3(0, 0, -1).applyEuler(new THREE.Euler(viewPitch + (v * Math.PI) / 180, (h * Math.PI) / 180, 0, 'YXZ'));
      rc.set(eye, dir);
      const first = rc.intersectObjects(targets, false)[0];
      n++;
      if (first && isBase(first.object)) hits++;
    }
  }
  return hits / n;
}

describe('first-person view of the base', () => {
  it('bending fully forward and looking down shows the base plate', () => {
    const robot = new Robot(model.clone(true));
    const lean = BODY_RANGE.lean[1];
    const tiltDown = BODY_RANGE.tilt[0]; // head tilt is relative to the leaning torso
    robot.q[JOINT_INDEX.hip] = -lean;
    robot.q[JOINT_INDEX.tilt] = tiltDown;
    const gaze = -lean + tiltDown; // total downward gaze in the carriage frame
    const vis = baseVisibility(robot, gaze);
    expect(vis, `only ${(vis * 100).toFixed(1)}% of the view shows the base`).toBeGreaterThan(0.05);
    // with the view capped at the head-tilt limit alone, ignoring the lean, much less of it shows
    const capped = baseVisibility(robot, tiltDown);
    expect(vis).toBeGreaterThan(capped * 2);
    console.log(`base visible: ${(vis * 100).toFixed(1)}% of view (${(capped * 100).toFixed(1)}% without the lean)`);
  });
});
