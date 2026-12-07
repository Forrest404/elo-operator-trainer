import { join } from 'node:path';
import type { Server } from 'node:http';
import { loadGlbFile } from './loadGlb';
import { SimHost } from './SimHost';
import { attachSim } from './attachSim';

/** Called by the Vite dev server in `npm run mac`: load the kitchen and put the simulator online. */
export async function start(http: Server, root: string, log: (s: string) => void) {
  const asset = (n: string) => loadGlbFile(join(root, 'public/assets', n));
  const host = await SimHost.create(await asset('kitchen.glb'), await asset('robot.glb'));
  attachSim(http, host, log);
  log('MuJoCo ready: physics runs on this Mac');
}
