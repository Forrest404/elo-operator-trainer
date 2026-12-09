// bench.html: how much the physics costs on this device. The whole kitchen with the robot at work
// in it, stepped as the trainer steps it (the robot's servos and arm solver included).
import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { MUJOCO } from './config';
import { zeroCommand } from './app/Controls';
import { readSceneMeta } from './physics/sceneMeta';
import { buildWorldXml } from './physics/mujoco/buildWorldXml';
import { MjWorld } from './physics/mujoco/MjWorld';
import { mjProps } from './physics/mujoco/mjProps';
import { MjImpactMonitor } from './physics/mujoco/MjImpacts';
import { MjRobot } from './robot/MjRobot';
import { SIDES } from './robot/elo/model';

const out = document.getElementById('out')!;
const log = (s: string) => (out.textContent += s + '\n');
/** what one rendered frame may spend on physics (ms), at the headset's 90 frames a second */
const BUDGET_MS = 4;
const FRAME_HZ = 90;

async function main() {
  const t0 = performance.now();
  const loader = new GLTFLoader();
  const [kitchen, robotModel] = await Promise.all([loader.loadAsync('./assets/kitchen.glb'), loader.loadAsync('./assets/robot.glb')]);
  const meta = readSceneMeta(kitchen.scene);
  const robot = new MjRobot(robotModel.scene);
  const w = await MjWorld.create(buildWorldXml(meta, robot.buildXml(meta.spawn)));
  robot.attach(w);
  const props = mjProps(w, meta, kitchen.scene, new THREE.Group());
  const impacts = new MjImpactMonitor(w, props, robot.colliderHandles());
  log(`ready in ${(performance.now() - t0).toFixed(0)} ms`);
  log(`model: ${w.model.nbody} bodies, ${w.model.ngeom} shapes, ${w.model.nu} motors`);

  // the robot at work: driving to and fro and turning, both hands sweeping about, the claws opening and closing
  const cmd = zeroCommand();
  const dt = w.timestep;
  let n = 0;
  const step = () => {
    const t = n++ * dt;
    cmd.forward = 0.5 * Math.sin(t * 0.7);
    cmd.turn = 0.5 * Math.cos(t * 0.5);
    cmd.gripL = cmd.gripR = 0.5 + 0.5 * Math.sin(t * 2);
    for (const s of SIDES) {
      const p = (robot.targets.wristPos[s] ??= new THREE.Vector3());
      p.copy(robot.geo.wristRest[s]).add(_v.set(0.08 * Math.sin(t * 1.3), 0.08 * Math.cos(t * 1.1), 0.06 * Math.sin(t * 0.9)));
      robot.targets.wristQuat[s] ??= robot.geo.wristRestQuat[s].clone();
    }
    robot.grip = { L: cmd.gripL, R: cmd.gripR };
    robot.preStep(cmd, dt);
    impacts.sample(robot.speed, dt);
    w.step();
    impacts.drain();
    robot.postStep();
  };
  for (let i = 0; i < 500; i++) step();
  const results: number[] = [];
  const N = 500;
  for (let run = 0; run < 5; run++) {
    await new Promise((r) => setTimeout(r, 50));
    const t1 = performance.now();
    for (let i = 0; i < N; i++) step();
    results.push((performance.now() - t1) / N);
  }
  results.sort((a, b) => a - b);
  const per = results[2];
  const perFrame = (per * MUJOCO.hz) / FRAME_HZ;
  log(`\nmedian ${per.toFixed(3)} ms per physics step (${w.data.ncon} contacts now)`);
  log(`that is ${(1000 / per).toFixed(0)} steps a second; the trainer needs ${MUJOCO.hz}`);
  log(`physics cost per ${FRAME_HZ} Hz frame: ${perFrame.toFixed(2)} ms  ${perFrame <= BUDGET_MS ? 'GO' : 'too slow'}`);
  log(`\nbudget: ${BUDGET_MS} ms per frame`);
}
const _v = new THREE.Vector3();
main().catch((e) => log('FAILED: ' + (e?.message ?? e)));
