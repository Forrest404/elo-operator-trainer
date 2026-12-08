// Starts each way of running the trainer the way the README says, checks it answers, and stops it.
// Works on macOS, Windows and Linux: `node scripts/smoke.mjs`.
import { spawn, execSync } from 'node:child_process';
import http from 'node:http';
import https from 'node:https';

const WIN = process.platform === 'win32';
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

function get(url) {
  return new Promise((resolve) => {
    const lib = url.startsWith('https') ? https : http;
    const req = lib.get(url, { rejectUnauthorized: false }, (res) => {
      let body = '';
      res.on('data', (d) => (body += d));
      res.on('end', () => resolve({ status: res.statusCode, body }));
    });
    req.on('error', () => resolve({ status: 0, body: '' }));
    req.setTimeout(5000, () => req.destroy());
  });
}

function stop(child) {
  try {
    if (WIN) execSync(`taskkill /pid ${child.pid} /T /F`, { stdio: 'ignore' });
    else process.kill(-child.pid, 'SIGTERM');
  } catch {}
}

/** the first message the physics host sends a headset */
function hello(url) {
  return new Promise((resolve, reject) => {
    const ws = new WebSocket(url);
    const timer = setTimeout(() => reject(new Error('no hello from the physics host')), 20000);
    ws.onmessage = (e) => {
      clearTimeout(timer);
      ws.close();
      resolve(JSON.parse(e.data));
    };
    ws.onerror = () => reject(new Error('could not open the headset link'));
  });
}

async function check({ script, url, physics, ws }) {
  const child = spawn(`npm run ${script}`, { shell: true, detached: !WIN, stdio: ['ignore', 'pipe', 'pipe'] });
  let out = '';
  child.stdout.on('data', (d) => (out += d));
  child.stderr.on('data', (d) => (out += d));
  try {
    let page = { status: 0 };
    for (let i = 0; i < 120 && page.status !== 200; i++) {
      await sleep(500);
      page = await get(url);
    }
    if (page.status !== 200) throw new Error(`the page never answered at ${url}\n${out}`);
    if (!page.body.includes('id="start-btn"')) throw new Error('the page has no Start button');
    const main = await get(url + 'src/main.ts');
    const want = `"VITE_PHYSICS": "${physics ? 'mac' : ''}"`;
    if (main.status !== 200 || !main.body.includes(want)) throw new Error(`the page was not told who runs the physics (wanted ${want})`);
    if (physics && !out.includes('MuJoCo ready')) throw new Error(`MuJoCo did not start\n${out}`);
    if (ws) {
      const msg = await hello(ws);
      if (msg.t !== 'hello' || !msg.props?.length) throw new Error(`unexpected first message: ${JSON.stringify(msg).slice(0, 200)}`);
      console.log(`  headset link: hello with ${msg.props.length} things and ${msg.parts.length} doors and drawers`);
    }
    console.log(`ok   npm run ${script}`);
  } finally {
    stop(child);
    await sleep(1500);
  }
}

const runs = [
  { script: 'dev:local', url: 'http://localhost:5174/', physics: false },
  { script: 'quest:usb', url: 'http://127.0.0.1:5174/', physics: true, ws: 'ws://127.0.0.1:5174/sim' },
  { script: 'quest', url: 'https://localhost:5173/', physics: true },
  { script: 'mac', url: 'https://localhost:5173/', physics: true },
];
for (const r of runs) {
  try {
    await check(r);
  } catch (e) {
    console.error(`FAIL npm run ${r.script}: ${e.message}`);
    process.exit(1);
  }
}
console.log('all ways of starting the trainer work');
process.exit(0);
