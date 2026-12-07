// TEMPORARY Phase 0 benchmark page: how much MuJoCo physics costs on this device.
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { loadMujoco } from './physics/mujoco/loadMujoco';
import { readSceneMeta } from './physics/sceneMeta';
import { buildWorldXml } from './physics/mujoco/buildWorldXml';
import { standInRobot } from './physics/mujoco/benchScene';

const out = document.getElementById('out')!;
const log = (s: string) => (out.textContent += s + '\n');

async function main() {
  const t0 = performance.now();
  const mj: any = await loadMujoco();
  log(`MuJoCo loaded in ${(performance.now() - t0).toFixed(0)} ms`);
  const gltf = await new GLTFLoader().loadAsync('./assets/kitchen.glb');
  const meta = readSceneMeta(gltf.scene);
  const m = mj.MjModel.from_xml_string(buildWorldXml(meta, standInRobot()));
  const d = new mj.MjData(m);
  log(`model: ${m.nbody} bodies, ${m.ngeom} shapes, ${m.nu} motors`);
  for (let i = 0; i < 500; i++) mj.mj_step(m, d);
  const results: number[] = [];
  for (let run = 0; run < 5; run++) {
    await new Promise((r) => setTimeout(r, 50));
    const N = 500;
    const t1 = performance.now();
    for (let i = 0; i < N; i++) {
      const c = d.ctrl;
      for (let k = 0; k < c.length; k++) c[k] = 0.3 * Math.sin((run * N + i) * 0.004 + k);
      mj.mj_step(m, d);
    }
    results.push((performance.now() - t1) / N);
  }
  results.sort((a, b) => a - b);
  const per = results[2];
  const at = (hz: number) => (per * (500 / hz) * (hz / 90)).toFixed(2);
  log(`\nmedian ${per.toFixed(3)} ms per physics step (${d.ncon} contacts now)`);
  log(`physics cost per 90 Hz frame:`);
  log(`  at 500 Hz physics: ${(per * 500 / 90).toFixed(2)} ms  ${per * 500 / 90 <= 4 ? 'GO' : 'too slow'}`);
  log(`  at 240 Hz physics: ${(per * 240 / 90).toFixed(2)} ms  ${per * 240 / 90 <= 4 ? 'GO' : 'too slow'}`);
  void at;
  log(`\nbudget: 4 ms per frame`);
}
main().catch((e) => log('FAILED: ' + (e?.message ?? e)));
