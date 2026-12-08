// `npm run headset`: one command for a Quest on a USB cable.
// This computer runs the physics; the headset shows the kitchen. It starts the trainer, links the
// headset to it through the cable, and opens the page in the headset's browser.
import { spawn, execSync } from 'node:child_process';
import http from 'node:http';
import net from 'node:net';
import { findAdb, adb, parseDevices, pickHeadset, openUrlCommands } from './adb.mjs';

// `npm run headset -- 5180` uses another port, if 5174 is taken
const PORT = Number(process.argv[2]) || 5174;
const URL = `http://localhost:${PORT}/`;
const WIN = process.platform === 'win32';
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const say = (s) => console.log(`[headset] ${s}`);

const adbPath = findAdb();
if (!adbPath) {
  say('This needs adb, the tool that talks to the headset over USB.');
  say(WIN || process.platform === 'linux'
    ? 'Install "SDK Platform-Tools" from https://developer.android.com/tools/releases/platform-tools and run this again.'
    : 'Install it with:  brew install android-platform-tools   then run this again.');
  process.exit(1);
}

const headset = () => pickHeadset(parseDevices(adb(adbPath, ['devices', '-l']).text));
const linked = (serial) => adb(adbPath, ['-s', serial, 'reverse', '--list']).text.includes(`tcp:${PORT}`);
const link = (serial) => adb(adbPath, ['-s', serial, 'reverse', `tcp:${PORT}`, `tcp:${PORT}`]).ok;

async function waitForHeadset() {
  let told = '';
  for (;;) {
    const h = headset();
    if (h.serial) return h.serial;
    const msg = h.problem === 'unauthorized'
      ? 'The headset is plugged in but has not allowed this computer. Put it on and choose "Allow" on the USB debugging box.'
      : 'Waiting for the headset: plug it in with a USB cable and switch it on. (It needs developer mode turned on.)';
    if (msg !== told) say(msg);
    told = msg;
    await sleep(2000);
  }
}

function pageUp() {
  return new Promise((resolve) => {
    const req = http.get(`http://127.0.0.1:${PORT}/`, (res) => { res.resume(); resolve(res.statusCode === 200); });
    req.on('error', () => resolve(false));
    req.setTimeout(2000, () => req.destroy());
  });
}

function openInHeadset(serial) {
  for (const args of openUrlCommands(serial, URL)) if (adb(adbPath, args).ok) return true;
  return false;
}

/** is anything already listening on the port, on any address? */
function portTaken(host) {
  return new Promise((resolve) => {
    const s = net.createServer();
    s.once('error', (e) => resolve(e.code === 'EADDRINUSE'));
    s.once('listening', () => s.close(() => resolve(false)));
    s.listen(PORT, host);
  });
}
if ((await portTaken('127.0.0.1')) || (await portTaken('::'))) {
  say(`Port ${PORT} is already in use, probably by another copy of the trainer.`);
  say(`Stop that one (Ctrl + C in its window) and run this again, or use another port:  npm run headset -- ${PORT + 6}`);
  process.exit(1);
}

// 1. the trainer, with the physics on this computer
const server = spawn(`npx vite --mode questusb --host 127.0.0.1 --port ${PORT} --strictPort`, { shell: true, detached: !WIN, stdio: 'inherit' });
let stopping = false;
function stop() {
  if (stopping) return;
  stopping = true;
  const h = headset();
  if (h.serial) adb(adbPath, ['-s', h.serial, 'reverse', '--remove', `tcp:${PORT}`]);
  try {
    if (WIN) execSync(`taskkill /pid ${server.pid} /T /F`, { stdio: 'ignore' });
    else process.kill(-server.pid, 'SIGTERM');
  } catch {}
  process.exit(0);
}
process.on('SIGINT', stop);
process.on('SIGTERM', stop);
server.on('exit', (code) => { if (!stopping) { say('The trainer stopped.'); process.exit(code ?? 1); } });

for (let i = 0; i < 120 && !(await pageUp()); i++) await sleep(500);
if (!(await pageUp())) { say(`The trainer did not start on port ${PORT}. Is something else using it?`); stop(); }

// 2. the headset, through the cable; 3. the page, in its browser
let current = null;
for (;;) {
  const serial = await waitForHeadset();
  if (serial !== current || !linked(serial)) {
    if (!link(serial)) { say('Could not link the headset through the cable. Unplug it, plug it in again.'); await sleep(3000); continue; }
    if (openInHeadset(serial)) say('Opened the trainer in the headset. Put it on and press Start.');
    else say(`Linked. In the headset, open the browser and go to ${URL} then press Start.`);
    say('Leave this window open while you play. Press Ctrl + C here to stop.');
    current = serial;
  }
  await sleep(3000); // if the cable is pulled and put back, link and open again
}
