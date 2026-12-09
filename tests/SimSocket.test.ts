import { describe, it, expect, afterEach } from 'vitest';
import { createServer } from 'node:http';
import { loadGlb } from './helpers/assets';
import { SimHost } from '../server/SimHost';
import { attachSim } from '../server/attachSim';
import type { HapticsLink } from '../server/hapticsLink';
import { SIM_PATH, type ServerMsg } from '../src/net/protocol';
import { zeroCommand } from '../src/app/Controls';
import { ROBOT_ID } from '../src/robot/elo/model';

const open: (() => void)[] = [];
afterEach(() => {
  while (open.length) open.pop()!();
});

async function serve(haptics?: HapticsLink, said: string[] = []) {
  const host = await SimHost.create(await loadGlb('kitchen.glb'), await loadGlb('robot.glb'));
  const http = createServer();
  const stop = attachSim(http, host, (line) => said.push(line), haptics);
  await new Promise<void>((r) => http.listen(0, '127.0.0.1', r));
  open.push(() => (stop(), http.close(), host.dispose()));
  const url = `ws://127.0.0.1:${(http.address() as any).port}${SIM_PATH}`;
  return { host, url };
}

function connect(url: string) {
  const ws = new WebSocket(url);
  const got: ServerMsg[] = [];
  ws.onmessage = (e) => got.push(JSON.parse(String(e.data)));
  open.push(() => ws.close());
  return { ws, got };
}

const until = async (ok: () => boolean) => {
  for (let i = 0; i < 300 && !ok(); i++) await new Promise((r) => setTimeout(r, 10));
  expect(ok()).toBe(true);
};

const input = JSON.stringify({ t: 'input', robot: ROBOT_ID, ts: 1, pan: 0, tilt: 0, lean: 0, wrist: { L: null, R: null }, grip: { L: 0, R: 0 }, cmd: { ...zeroCommand(), forward: 1 } });

describe('the Mac simulator on the network', () => {
  it('greets the headset, then runs in real time and streams snapshots', async () => {
    const { host, url } = await serve();
    const a = connect(url);
    await until(() => a.got.length > 0);
    expect(a.got[0].t).toBe('hello');
    const drive = setInterval(() => a.ws.send(input), 11);
    open.push(() => clearInterval(drive));
    const t0 = host.simTime;
    const n0 = a.got.length;
    await new Promise((r) => setTimeout(r, 1000));
    expect(host.simTime - t0).toBeGreaterThan(0.9);
    expect(host.simTime - t0).toBeLessThan(1.1);
    expect(a.got.length - n0).toBeGreaterThan(70);
    expect(host.robot.speed).toBeGreaterThan(0.1);
  });

  it('tells the trigger motor how hard the claw squeezes while a headset drives, and rests it when the headset leaves', async () => {
    const calls: (number | 'rest')[] = [];
    const { url } = await serve({ set: (s) => calls.push(s), rest: () => calls.push('rest'), stop: () => {} });
    const a = connect(url);
    await until(() => a.got.length > 0);
    const drive = setInterval(() => a.ws.send(input), 11);
    open.push(() => clearInterval(drive));
    await until(() => calls.filter((c) => c !== 'rest').length > 20);
    const squeezes = calls.filter((c): c is number => c !== 'rest');
    expect(squeezes.every((s) => s >= 0 && s <= 1)).toBe(true);
    expect(Math.max(...squeezes), 'nothing is in the claw').toBeLessThan(0.05);
    clearInterval(drive);
    a.ws.close();
    await until(() => calls[calls.length - 1] === 'rest');
    const n = calls.length;
    await new Promise((r) => setTimeout(r, 60));
    expect(calls.length, 'nothing more once the headset has gone').toBe(n);
  });

  it('turns a second headset away while one is driving, and ignores junk', async () => {
    const { url } = await serve();
    const a = connect(url);
    await until(() => a.got.length > 0);
    a.ws.send('not json');
    a.ws.send(input);
    const b = connect(url);
    await until(() => b.got.length > 0);
    expect(b.got[0].t).toBe('busy');
    expect(a.ws.readyState).toBe(WebSocket.OPEN);
  });

  it('a headset whose page is for another robot does not drive this one, and the terminal says so once, not ninety times a second', async () => {
    const said: string[] = [];
    const { host, url } = await serve(undefined, said);
    const a = connect(url);
    await until(() => a.got.length > 0);
    const other = JSON.stringify({ ...JSON.parse(input), robot: 'another' });
    for (let i = 0; i < 20; i++) a.ws.send(i % 2 ? other : 'not json');
    await new Promise((r) => setTimeout(r, 300));
    expect(host.robot.speed).toBeLessThan(0.01);
    expect(said.filter((line) => line.includes('cannot use')).length).toBe(1);
    const drive = setInterval(() => a.ws.send(input), 11);
    open.push(() => clearInterval(drive));
    await until(() => host.robot.speed > 0.1);
  });

  it('lets a new headset take over from a silent one', async () => {
    const { url } = await serve();
    const a = connect(url);
    await until(() => a.got.length > 0);
    await new Promise((r) => setTimeout(r, 2100));
    const b = connect(url);
    await until(() => b.got.length > 0);
    expect(b.got[0].t).toBe('hello');
    await until(() => a.ws.readyState === WebSocket.CLOSED);
  });
});
