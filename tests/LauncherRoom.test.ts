// The launch page's experimental room scanner card: `npm start` starts the room scanner (or finds it
// already running) and says plainly when this computer can't run it yet.
import { afterEach, describe, expect, it } from 'vitest';
import { spawn, type ChildProcess } from 'node:child_process';
import http from 'node:http';
import { mkdtempSync, mkdirSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import type { AddressInfo } from 'node:net';

const ROOT = resolve(__dirname, '..');
const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));

async function freePort(): Promise<number> {
  const s = http.createServer();
  await new Promise<void>((r) => s.listen(0, '127.0.0.1', r));
  const { port } = s.address() as AddressInfo;
  await new Promise((r) => s.close(r));
  return port;
}

const cleanup: (() => unknown)[] = [];
afterEach(async () => {
  for (const f of cleanup.splice(0)) await f();
});

/** A launcher on spare ports; roomscan: the scanner's data folder (with or without its Python). */
async function launcher(o: { roomPort: number; python: boolean }) {
  const base = mkdtempSync(join(tmpdir(), 'elo-launch-room-'));
  cleanup.push(() => rmSync(base, { recursive: true, force: true }));
  if (o.python) {
    mkdirSync(join(base, 'venv', 'bin'), { recursive: true });
    writeFileSync(join(base, 'venv', 'bin', 'python'), '');
  }
  const port = await freePort();
  const child: ChildProcess = spawn(process.execPath, [join(ROOT, 'launcher', 'server.mjs')], {
    cwd: ROOT,
    env: { ...process.env, LAUNCH_PORT: String(port), ROOM_PORT: String(o.roomPort), ELO_ROOMSCAN: base, NO_OPEN: '1', ELO_HAPTICS_DIR: join(base, 'none') },
    stdio: 'ignore',
  });
  cleanup.push(() => new Promise((r) => (child.exitCode !== null ? r(null) : (child.once('exit', r), child.kill()))));
  const url = `http://127.0.0.1:${port}`;
  for (let i = 0; i < 50; i++) {
    try {
      if ((await fetch(`${url}/api/status`)).ok) break;
    } catch { /* not up yet */ }
    await sleep(100);
  }
  const call = async (path: string, body?: string) =>
    (await (await fetch(`${url}${path}`, body ? { method: 'POST', headers: { 'X-Elo': '1' }, body } : undefined)).json()) as {
      modes: Record<string, { state: string; message: string; url: string }>;
    };
  const settle = async () => {
    for (let i = 0; i < 100; i++) {
      const s = (await call('/api/status')).modes.room;
      if (!['starting', 'waiting'].includes(s.state)) return s;
      await sleep(100);
    }
    throw new Error('the room scanner card never settled');
  };
  return { call, settle };
}

/** Something on a port: the room scanner's page, or another program. */
async function serve(page: string) {
  const s = http.createServer((_, res) => res.end(page));
  await new Promise<void>((r) => s.listen(0, '127.0.0.1', r));
  cleanup.push(() => new Promise((r) => s.close(r)));
  return (s.address() as AddressInfo).port;
}

const appleSilicon = process.platform === 'darwin' && process.arch === 'arm64';

describe('the launch page: the experimental room scanner', () => {
  it('is one of the cards, idle until pressed', async () => {
    const l = await launcher({ roomPort: await freePort(), python: false });
    expect((await l.call('/api/status')).modes.room).toMatchObject({ state: 'idle' });
  });

  it.skipIf(!appleSilicon)('says the one-time setup is needed when the 3D model is not installed', async () => {
    const l = await launcher({ roomPort: await freePort(), python: false });
    await l.call('/api/launch', 'room');
    const s = await l.settle();
    expect(s.state).toBe('error');
    expect(s.message).toMatch(/one-time setup/);
  });

  it('finds a room scanner already running and opens it', async () => {
    const roomPort = await serve('<!doctype html><title>Build your own space · ELO Operator Trainer</title>');
    const l = await launcher({ roomPort, python: false });
    await l.call('/api/launch', 'room');
    const s = await l.settle();
    expect(s).toMatchObject({ state: 'running', url: `http://localhost:${roomPort}/room.html` });
    expect(s.message).toMatch(/phone/);
  });

  it.skipIf(!appleSilicon)('will not start over another program on its port', async () => {
    const roomPort = await serve('<!doctype html><title>Something else</title>');
    const l = await launcher({ roomPort, python: true });
    await l.call('/api/launch', 'room');
    const s = await l.settle();
    expect(s.state).toBe('error');
    expect(s.message).toMatch(new RegExp(`Port ${roomPort} is being used by another program`));
  });
});
