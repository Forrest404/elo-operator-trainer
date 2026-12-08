import { join } from 'node:path';
import { statSync } from 'node:fs';
import type { Server } from 'node:http';
import { loadGlbFile } from './loadGlb';
import { SimHost } from './SimHost';
import { attachSim } from './attachSim';
import { freshHost } from './freshHost';
import { hapticsLink } from './hapticsLink';
import { HAPTICS } from '../src/config';

/** Called by the Vite dev server in `npm run mac`: load the kitchen and put the simulator online. */
export async function start(http: Server, root: string, log: (s: string) => void) {
  const files = ['kitchen.glb', 'robot.glb'].map((n) => join(root, 'public/assets', n));
  const stamp = () => files.map((f) => { const s = statSync(f); return `${s.mtimeMs}:${s.size}`; }).join();
  // checked each time a headset connects, so a kitchen rebuilt while this runs is picked up
  const source = freshHost(async () => SimHost.create(await loadGlbFile(files[0]), await loadGlbFile(files[1])), stamp, log);
  await source();
  // ELO_HAPTICS_URL: a control program somewhere other than the usual address (e.g. its simulator)
  const haptics = HAPTICS.enabled ? hapticsLink({ ...HAPTICS, url: process.env.ELO_HAPTICS_URL ?? HAPTICS.url }, log) : undefined;
  attachSim(http, source, log, haptics);
  log('MuJoCo ready: physics runs on this computer');
}
