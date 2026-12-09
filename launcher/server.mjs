// `npm start`: the launch page. A web page cannot start programs, so this small server does it:
// it serves the page on this computer only and starts the trainer in the way you pick.
import http from 'node:http';
import https from 'node:https';
import os from 'node:os';
import { spawn } from 'node:child_process';
import { readFile } from 'node:fs/promises';
import { existsSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { findAdb, adb, parseDevices, pickHeadset, openUrlCommands } from '../scripts/adb.mjs';

const HERE = dirname(fileURLToPath(import.meta.url));
const ROOT = dirname(HERE);
const PORT = Number(process.env.LAUNCH_PORT) || 8760;
const WEB_URL = 'https://elo-kitchen-trainer.vercel.app';
const HAPTICS_DIR = process.env.ELO_HAPTICS_DIR || join(ROOT, '..', 'quest-haptics');
const HAPTICS_URL = process.env.ELO_HAPTICS_URL || 'http://127.0.0.1:8740';
const ROOM_PORT = Number(process.env.ROOM_PORT) || 8790;
const ROOMSCAN = process.env.ELO_ROOMSCAN || join(os.homedir(), '.cache', 'elo-roomscan');
const WIN = process.platform === 'win32';
const say = (s) => console.log(`[launch] ${s}`);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

/** The three ways this computer can run the trainer, each one of the project's Vite modes, and the
 * experimental room scanner (roomscan/server.mjs, as `npm run room`). */
const MODES = {
  cable: { vite: ['--mode', 'questusb', '--host', '127.0.0.1'], port: 5174, tls: false, physics: true },
  wifi: { vite: ['--mode', 'quest', '--host'], port: 5173, tls: true, physics: true },
  computer: { vite: ['--mode', 'laptop'], port: 5176, tls: false, physics: false },
  room: { port: ROOM_PORT, tls: false, physics: false, scanner: true },
};

/** state: idle | starting | waiting (for the headset) | running | error */
const runs = Object.fromEntries(Object.keys(MODES).map((k) => [k, { state: 'idle', message: '', url: '', child: null, run: 0, serial: null }]));

// ---------- looking around ----------

function fetchText(url, { headers, method = 'GET', body, timeout = 4000 } = {}) {
  return new Promise((resolve) => {
    const lib = url.startsWith('https') ? https : http;
    // the Wi-Fi mode signs its own certificate; this only ever asks this computer
    const req = lib.request(url, { method, headers, rejectUnauthorized: false }, (res) => {
      let text = '';
      res.on('data', (d) => { text += d; });
      res.on('end', () => resolve({ status: res.statusCode, text }));
    });
    req.on('error', () => resolve(null));
    req.setTimeout(timeout, () => req.destroy());
    req.end(body);
  });
}

const base = (m) => `${m.tls ? 'https' : 'http'}://127.0.0.1:${m.port}`;

/** What is on a mode's port: nothing, the trainer in the right mode, or something else. */
async function whatIsThere(m) {
  const page = await fetchText(`${base(m)}/`);
  if (!page) return 'nothing';
  if (!page.text.includes('ELO Operator Trainer')) return 'other';
  // Vite writes the mode it was started in at the top of each module it serves
  const main = await fetchText(`${base(m)}/src/main.ts`);
  const mode = /"MODE"\s*:\s*"([^"]+)"/.exec(main?.text ?? '')?.[1];
  return mode === m.vite[1] ? 'trainer' : 'other';
}

function lanAddress() {
  const found = [];
  for (const [name, list] of Object.entries(os.networkInterfaces())) {
    for (const a of list ?? []) {
      if (a.family === 'IPv4' && !a.internal && !a.address.startsWith('169.254.')) found.push({ name, address: a.address });
    }
  }
  const real = found.find((f) => /^(en\d|wlan|wl|Wi-?Fi|Ethernet|eth)/i.test(f.name));
  return (real ?? found[0])?.address ?? null;
}

const adbPath = findAdb();
let headsetCache = { at: 0, value: null };
function headset() {
  if (!adbPath) return { serial: null, problem: 'no-adb' };
  if (Date.now() - headsetCache.at > 1500) {
    headsetCache = { at: Date.now(), value: pickHeadset(parseDevices(adb(adbPath, ['devices', '-l']).text)) };
  }
  return headsetCache.value;
}

// ---------- the trigger motor (optional) ----------

let spring = null;

async function motorStatus() {
  const r = await fetchText(`${HAPTICS_URL}/state`, { headers: { 'X-Spring': '1' }, timeout: 800 });
  if (!r) return existsSync(join(HAPTICS_DIR, 'spring.py')) ? 'idle' : 'absent';
  try {
    return JSON.parse(r.text).live === true ? 'ready' : 'no-board';
  } catch {
    return 'idle';
  }
}

/** Start quest-haptics' control program. It only opens the board; the trainer starts the motor. */
async function startMotorProgram() {
  if (spring || !existsSync(join(HAPTICS_DIR, 'spring.py'))) return;
  if (await fetchText(`${HAPTICS_URL}/state`, { headers: { 'X-Spring': '1' }, timeout: 800 })) return;
  spring = spawn(WIN ? 'python' : 'python3', ['spring.py', '--no-open'], { cwd: HAPTICS_DIR, stdio: 'ignore' });
  spring.on('error', () => { spring = null; });
  spring.on('exit', () => { spring = null; });
}

async function motorOff() {
  await fetchText(`${HAPTICS_URL}/cmd`, { method: 'POST', headers: { 'X-Spring': '1' }, body: 'X', timeout: 800 });
}

// ---------- starting and stopping ----------

function openHere(url) {
  if (process.env.NO_OPEN) return;
  const [cmd, args] = process.platform === 'darwin' ? ['open', [url]] : WIN ? ['cmd', ['/c', 'start', '', url]] : ['xdg-open', [url]];
  spawn(cmd, args, { stdio: 'ignore', detached: true }).on('error', () => {}).unref();
}

async function launch(name) {
  const m = MODES[name];
  const r = runs[name];
  if (r.state === 'starting' || r.state === 'waiting') return;
  if (r.state === 'running') {
    if (name === 'computer' || name === 'room') openHere(r.url);
    if (name === 'cable') r.serial = null; // open it in the headset again
    return;
  }
  const mine = ++r.run;
  const stale = () => mine !== r.run;
  Object.assign(r, { state: 'starting', message: m.scanner ? 'Starting the room scanner…' : 'Starting the trainer…', url: '', serial: null });

  const fail = (message) => {
    if (stale()) return;
    r.child?.kill();
    Object.assign(r, { state: 'error', message, child: null });
  };
  if (m.scanner) return launchScanner(r, stale, fail);

  let address = null;
  if (name === 'wifi') {
    address = lanAddress();
    if (!address) return fail('This computer is not on a network. Join the same Wi-Fi as the headset and try again.');
  }
  if (name === 'cable' && !adbPath) return fail('adb is not installed. Install Android platform-tools, then try again.');

  const there = await whatIsThere(m);
  if (stale()) return;
  if (there === 'other') return fail(`Port ${m.port} is being used by another program. Close it and try again.`);
  if (m.physics) await startMotorProgram();
  if (there === 'nothing') {
    const vite = join(ROOT, 'node_modules', 'vite', 'bin', 'vite.js');
    if (!existsSync(vite)) return fail('The trainer is not installed yet. Run "npm install" once, then try again.');
    const child = spawn(process.execPath, [vite, ...m.vite, '--port', String(m.port), '--strictPort'], { cwd: ROOT, stdio: 'ignore' });
    r.child = child;
    child.on('exit', () => {
      if (stale() || r.child !== child) return;
      r.child = null;
      Object.assign(r, { state: 'error', message: 'The trainer stopped unexpectedly. Try again.' });
    });
    for (let i = 0; i < 120 && (await whatIsThere(m)) !== 'trainer'; i++) {
      if (stale() || r.child !== child) return;
      await sleep(500);
    }
    if ((await whatIsThere(m)) !== 'trainer') return fail('The trainer did not start. Try again.');
  }
  if (stale()) return;

  if (name === 'computer') {
    r.url = `http://localhost:${m.port}/`;
    Object.assign(r, { state: 'running', message: 'Running. Press Start in the new tab.' });
    openHere(r.url);
  } else if (name === 'wifi') {
    r.url = `https://${address}:${m.port}/`;
    Object.assign(r, { state: 'running', message: 'Running. Type this address into the headset’s browser.' });
  } else {
    r.url = `http://localhost:${m.port}/`;
    watchCable(mine);
  }
  say(`${name}: ${r.url}`);
}

/** What is on the room scanner's port: nothing, the scanner, or something else. */
async function scannerThere() {
  const page = await fetchText(`http://127.0.0.1:${ROOM_PORT}/room.html`);
  if (!page) return 'nothing';
  return page.text.includes('Build your own space') ? 'scanner' : 'other';
}

/** The experimental room scanner: builds the pages, then runs roomscan/server.mjs, which loads the 3D
 * model and opens a public link for the phone. Mac with Apple silicon only (the model runs on its GPU). */
async function launchScanner(r, stale, fail) {
  const there = await scannerThere();
  if (stale()) return;
  if (there === 'other') return fail(`Port ${ROOM_PORT} is being used by another program. Close it and try again.`);
  if (there === 'nothing') {
    if (process.platform !== 'darwin' || process.arch !== 'arm64') return fail('The room scanner needs a Mac with Apple silicon.');
    if (!existsSync(join(ROOMSCAN, 'venv', 'bin', 'python'))) {
      return fail('The room scanner needs a one-time setup first: see “Build your own space” in the README.');
    }
    const vite = join(ROOT, 'node_modules', 'vite', 'bin', 'vite.js');
    if (!existsSync(vite)) return fail('The trainer is not installed yet. Run "npm install" once, then try again.');

    r.message = 'Preparing the pages…';
    const build = spawn(process.execPath, [vite, 'build', '--logLevel', 'error'], { cwd: ROOT, stdio: 'ignore' });
    r.child = build;
    const built = await new Promise((done) => { build.on('exit', (code) => done(code === 0)); build.on('error', () => done(false)); });
    if (stale() || r.child !== build) return;
    r.child = null;
    if (!built) return fail('Could not prepare the pages. Run "npm run build" in a terminal to see why.');

    r.message = 'Opening a link for your phone…';
    const child = spawn(process.execPath, [join(ROOT, 'roomscan', 'server.mjs')], {
      cwd: ROOT, env: { ...process.env, PORT: String(ROOM_PORT), ELO_ROOMSCAN: ROOMSCAN }, stdio: ['ignore', 'pipe', 'pipe'],
    });
    r.child = child;
    let said = '';
    const hear = (d) => { said = (said + d).slice(-4000); };
    child.stdout.on('data', hear);
    child.stderr.on('data', hear);
    child.on('exit', () => {
      if (stale() || r.child !== child) return;
      r.child = null;
      const why = /cloudflared is not installed/.test(said) ? 'The phone link needs cloudflared: run "brew install cloudflared", then try again.'
        : 'The room scanner stopped unexpectedly. Try again.';
      Object.assign(r, { state: 'error', message: why });
    });
    for (let i = 0; i < 120 && !said.includes('Room scanner ready'); i++) {
      if (stale() || r.child !== child) return;
      await sleep(500);
    }
    if (!said.includes('Room scanner ready')) return fail('The room scanner did not start. Try again.');
  }
  if (stale()) return;
  r.url = `http://localhost:${ROOM_PORT}/room.html`;
  Object.assign(r, { state: 'running', message: 'Running. Scan the code on the page with your phone. The first time, the 3D model takes a few minutes to download.' });
  openHere(r.url);
  say(`room: ${r.url}`);
}

/** Keep the headset linked while the cable mode runs, including after the cable is pulled and put back. */
async function watchCable(mine) {
  const r = runs.cable;
  const port = String(MODES.cable.port);
  while (r.run === mine) {
    const h = headset();
    if (!h.serial) {
      r.serial = null;
      r.state = 'waiting';
      r.message = h.problem === 'unauthorized'
        ? 'Put the headset on and choose “Allow” on the USB debugging box.'
        : 'Waiting for the headset. Plug it in and switch it on.';
    } else if (h.serial !== r.serial || !adb(adbPath, ['-s', h.serial, 'reverse', '--list']).text.includes(`tcp:${port}`)) {
      const linked = adb(adbPath, ['-s', h.serial, 'reverse', `tcp:${port}`, `tcp:${port}`]).ok;
      if (!linked) {
        r.state = 'waiting';
        r.message = 'Could not link the headset. Unplug it and plug it in again.';
      } else {
        const opened = openUrlCommands(h.serial, r.url).some((args) => adb(adbPath, args).ok);
        r.serial = h.serial;
        r.state = 'running';
        r.message = opened ? 'Opened in the headset. Put it on and press Start.' : `In the headset’s browser, go to ${r.url}`;
      }
    }
    await sleep(2500);
  }
}

async function stop(name) {
  const r = runs[name];
  r.run++;
  if (name === 'cable' && r.serial) adb(adbPath, ['-s', r.serial, 'reverse', '--remove', `tcp:${MODES.cable.port}`]);
  const child = r.child;
  Object.assign(r, { state: 'idle', message: '', url: '', child: null, serial: null });
  if (child) {
    child.kill();
    await new Promise((done) => (child.exitCode !== null || child.signalCode !== null ? done() : child.once('exit', done)));
  }
  const headsetModeLeft = ['cable', 'wifi'].some((k) => runs[k].state !== 'idle' && runs[k].state !== 'error');
  if (MODES[name].physics && !headsetModeLeft) {
    await motorOff();
    spring?.kill();
  }
}

async function status() {
  const h = headset();
  return {
    headset: h.serial ? 'connected' : h.problem,
    motor: await motorStatus(),
    web: WEB_URL,
    modes: Object.fromEntries(Object.entries(runs).map(([k, r]) => [k, { state: r.state, message: r.message, url: r.url, ours: !!r.child }])),
  };
}

// ---------- the page and its three requests ----------

const FILES = {
  '/': ['index.html', 'text/html; charset=utf-8'],
  '/style.css': ['style.css', 'text/css; charset=utf-8'],
  '/app.js': ['app.js', 'text/javascript; charset=utf-8'],
  '/img/robot.jpg': ['img/robot.jpg', 'image/jpeg'],
  '/img/view.jpg': ['img/view.jpg', 'image/jpeg'],
  '/img/grip.jpg': ['img/grip.jpg', 'image/jpeg'],
  '/img/sink.jpg': ['img/sink.jpg', 'image/jpeg'],
  '/img/logo.svg': ['img/logo.svg', 'image/svg+xml'],
};

const server = http.createServer(async (req, res) => {
  const reply = (code, body, type = 'application/json') => {
    res.writeHead(code, {
      'Content-Type': type,
      'Cache-Control': 'no-store',
      'X-Content-Type-Options': 'nosniff',
      'Content-Security-Policy': "default-src 'self'; frame-ancestors 'none'",
    });
    res.end(typeof body === 'string' || Buffer.isBuffer(body) ? body : JSON.stringify(body));
  };
  // only this computer, by its own names: stops other websites reaching in through DNS tricks
  if (![`127.0.0.1:${PORT}`, `localhost:${PORT}`].includes(req.headers.host)) return reply(403, { error: 'wrong host' });
  const path = new URL(req.url, 'http://x').pathname;

  if (req.method === 'GET' && path === '/api/status') return reply(200, await status());
  if (req.method === 'POST' && (path === '/api/launch' || path === '/api/stop')) {
    // a header other websites cannot send without being allowed to, and nothing here allows them
    if (req.headers['x-elo'] !== '1') return reply(403, { error: 'missing header' });
    let body = '';
    for await (const chunk of req) {
      body += chunk;
      if (body.length > 200) return reply(413, { error: 'too long' });
    }
    if (!Object.hasOwn(MODES, body)) return reply(400, { error: 'unknown mode' });
    if (path === '/api/launch') launch(body).catch((e) => say(`${body}: ${e.message}`));
    else await stop(body);
    return reply(200, await status());
  }
  if (req.method === 'GET' && Object.hasOwn(FILES, path)) {
    const [file, type] = FILES[path];
    return reply(200, await readFile(join(HERE, file)), type);
  }
  return reply(404, { error: 'not found' });
});

let leaving = false;
async function leave() {
  if (leaving) return;
  leaving = true;
  say('Stopping…');
  for (const name of Object.keys(MODES)) if (runs[name].state !== 'idle') await stop(name);
  process.exit(0);
}
for (const sig of ['SIGINT', 'SIGTERM', 'SIGHUP']) process.on(sig, leave);

server.on('error', (e) => {
  if (e.code === 'EADDRINUSE') {
    say(`The launch page is already open at http://127.0.0.1:${PORT}/`);
    openHere(`http://127.0.0.1:${PORT}/`);
    process.exit(0);
  }
  throw e;
});
server.listen(PORT, '127.0.0.1', () => {
  say(`Launch page: http://127.0.0.1:${PORT}/   (Ctrl + C here stops everything)`);
  openHere(`http://127.0.0.1:${PORT}/`);
});
