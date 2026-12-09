// Renders the test walk (walk.html) in headless Chrome and saves the photos plus the true camera
// poses. Usage: node tools/roomscan/render_walk.mjs <page url> <out folder> [max photos]
import { spawn } from 'node:child_process';
import { mkdirSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { tmpdir } from 'node:os';

const [url, out, max = '400'] = process.argv.slice(2);
const PORT = 9341;
const chrome = spawn('/Applications/Google Chrome.app/Contents/MacOS/Google Chrome', [
  '--headless=new', `--remote-debugging-port=${PORT}`, `--user-data-dir=${join(tmpdir(), 'elo-walk-chrome')}`,
  '--window-size=1280,720', '--use-angle=metal', '--no-first-run', 'about:blank'], { stdio: 'ignore' });
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let ws;
try {
  let target;
  for (let i = 0; i < 40 && !target; i++) { await sleep(250); try { target = (await (await fetch(`http://127.0.0.1:${PORT}/json`)).json()).find((t) => t.type === 'page'); } catch {} }
  ws = new WebSocket(target.webSocketDebuggerUrl);
  await new Promise((r) => (ws.onopen = r));
  let id = 0; const pending = new Map();
  ws.onmessage = (m) => { const d = JSON.parse(m.data); if (d.id && pending.has(d.id)) { pending.get(d.id)(d); pending.delete(d.id); } };
  const send = (method, params = {}) => new Promise((r) => { pending.set(++id, r); ws.send(JSON.stringify({ id, method, params })); });
  const ev = async (expr) => { const r = await send('Runtime.evaluate', { expression: expr, awaitPromise: true, returnByValue: true }); if (r.result?.exceptionDetails) throw new Error(JSON.stringify(r.result.exceptionDetails).slice(0, 400)); return r.result?.result?.value; };
  await send('Runtime.enable');
  await send('Page.navigate', { url });
  for (let i = 0; i < 120 && !(await ev('!!window.walk?.ready')); i++) await sleep(500);
  const poses = await ev('window.walk.plan(7)');
  const keep = poses.length > +max ? poses.filter((_, i) => i % Math.ceil(poses.length / +max) === 0) : poses;
  mkdirSync(join(out, 'images'), { recursive: true });
  const truth = { intrinsics: await ev('window.walk.intrinsics()'), worktopBoxes: await ev('window.walk.worktops()'), frames: [] };
  for (let i = 0; i < keep.length; i++) {
    const idx = poses.indexOf(keep[i]);
    const b64 = await ev(`window.walk.shot(${idx})`);
    const name = `walk_${String(i).padStart(3, '0')}.jpg`;
    writeFileSync(join(out, 'images', name), Buffer.from(b64, 'base64'));
    truth.frames.push({ file: name, camToWorld: keep[i].camToWorld });
  }
  writeFileSync(join(out, 'truth.json'), JSON.stringify(truth));
  console.log(`${keep.length} photos (of ${poses.length} poses) in ${out}`);
} finally { try { ws?.close(); } catch {} chrome.kill(); }
