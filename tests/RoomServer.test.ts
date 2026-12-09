import { describe, it, expect, beforeEach, afterEach } from 'vitest';
import { mkdtempSync, mkdirSync, writeFileSync, existsSync, readdirSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import type { AddressInfo } from 'node:net';
import { request } from 'node:http';
// @ts-expect-error plain JS module
import { createRoomServer } from '../roomscan/server.mjs';

/** a stand-in for the Python pipeline: writes status.json and the room files after a moment */
const FAKE_PIPELINE = `
const fs = require('fs'), path = require('path');
const dir = process.argv[2];
const st = (o) => fs.writeFileSync(path.join(dir, 'status.json'), JSON.stringify(o));
st({ stage: '3d', percent: 15, message: 'working' });
setTimeout(() => {
  if (fs.readdirSync(path.join(dir, 'images')).length === 14) return setInterval(() => {}, 1000); // hangs
  if (fs.readdirSync(path.join(dir, 'images')).length === 13) { st({ stage: 'failed', percent: 100, message: 'no floor found' }); process.exit(1); }
  fs.writeFileSync(path.join(dir, 'layout.json'), '{"version":1}');
  fs.writeFileSync(path.join(dir, 'scan.glb'), 'glb');
  st({ stage: 'done', percent: 100, message: 'your room is ready' });
}, 150);
`;
const JPEG = Buffer.concat([Buffer.from([0xff, 0xd8, 0xff, 0xe0]), Buffer.alloc(2000, 7)]);

let root: string;
let server: any;
let base: string;
async function start(o: Record<string, unknown> = {}) {
  root = mkdtempSync(join(tmpdir(), 'roomserver-'));
  const dist = join(root, 'dist');
  mkdirSync(dist);
  writeFileSync(join(dist, 'index.html'), '<!doctype html>trainer');
  writeFileSync(join(dist, 'room.html'), '<!doctype html>room page');
  writeFileSync(join(dist, 'sw.js'), 'self.x=1');
  writeFileSync(join(root, 'fake.cjs'), FAKE_PIPELINE);
  server = createRoomServer({ dist, rooms: join(root, 'rooms'), pipeline: ['node', join(root, 'fake.cjs')], publicUrl: () => 'https://example.test', minPhotos: 12, ...o });
  await new Promise<void>((r) => server.listen(0, '127.0.0.1', r));
  base = `http://127.0.0.1:${(server.address() as AddressInfo).port}`;
}
afterEach(async () => {
  await new Promise((r) => server.close(r));
});
const post = (path: string, body?: Buffer | string, headers: Record<string, string> = {}) => fetch(base + path, { method: 'POST', body: body as BodyInit | undefined, headers });
const json = async (r: Promise<Response> | Response) => (await r).json();
/** a request with any headers (fetch will not send a foreign Host) */
function raw(method: string, path: string, headers: Record<string, string>): Promise<number> {
  return new Promise((ok, fail) => {
    const req = request(base + path, { method, headers }, (res) => {
      res.resume();
      ok(res.statusCode ?? 0);
    });
    req.on('error', fail);
    req.end();
  });
}
async function newSession() {
  return json(post('/api/session'));
}
async function upload(s: { id: string; token: string }, n: number) {
  let r: any;
  for (let i = 0; i < n; i++) r = await json(post(`/api/session/${s.id}/photo`, JPEG, { 'x-token': s.token, 'content-type': 'image/jpeg' }));
  return r;
}
async function waitFor(id: string, done: (s: any) => boolean) {
  for (let i = 0; i < 100; i++) {
    const s = await json(fetch(`${base}/api/session/${id}`));
    if (done(s)) return s;
    await new Promise((r) => setTimeout(r, 50));
  }
  throw new Error('timed out');
}

describe('room server', () => {
  beforeEach(() => start());

  it('makes a session with a QR code for the phone, the link carrying the upload token', async () => {
    const s = await newSession();
    expect(s.id).toMatch(/^[a-z0-9]{8,}$/);
    expect(s.token.length).toBeGreaterThanOrEqual(20);
    expect(s.scanUrl).toBe(`https://example.test/scan.html?s=${s.id}&t=${s.token}`);
    const qr = await fetch(`${base}/api/session/${s.id}/qr.svg`);
    expect(qr.headers.get('content-type')).toContain('svg');
    expect(await qr.text()).toContain('<svg');
    expect(await json(fetch(`${base}/api/session/${s.id}`))).toMatchObject({ state: 'waiting', photos: 0 });
  });

  it('takes photos only with the token, only JPEGs, only up to the size limit', async () => {
    const s = await newSession();
    expect((await post(`/api/session/${s.id}/photo`, JPEG, { 'x-token': 'wrong' })).status).toBe(403);
    expect((await post(`/api/session/${s.id}/photo`, Buffer.from('<html>'), { 'x-token': s.token })).status).toBe(400);
    expect((await post(`/api/session/${s.id}/photo`, Buffer.alloc(3.2e6, 0xff), { 'x-token': s.token })).status).toBe(413);
    expect(await upload(s, 2)).toMatchObject({ photos: 2 });
    expect(await json(fetch(`${base}/api/session/${s.id}`))).toMatchObject({ state: 'uploading', photos: 2 });
    expect((await post('/api/session/nosuchthing/photo', JPEG, { 'x-token': s.token })).status).toBe(404);
  });

  it('will not finish with too few photos, then processes the room and serves it', async () => {
    const s = await newSession();
    await upload(s, 3);
    expect((await post(`/api/session/${s.id}/finish`, '', { 'x-token': s.token })).status).toBe(400);
    await upload(s, 9);
    expect((await post(`/api/session/${s.id}/finish`, '', { 'x-token': s.token })).status).toBe(200);
    const done = await waitFor(s.id, (x) => x.state === 'done');
    expect(done.room).toMatch(/^[a-z0-9]{8,}$/);
    expect(done.status.message).toBe('your room is ready');
    expect(await (await fetch(`${base}/rooms/${done.room}/layout.json`)).text()).toBe('{"version":1}');
    expect((await post(`/api/session/${s.id}/photo`, JPEG, { 'x-token': s.token })).status).toBe(409);
  });

  it('reports a failed room with the pipeline message', async () => {
    const s = await newSession();
    await upload(s, 13);
    await post(`/api/session/${s.id}/finish`, '', { 'x-token': s.token });
    const f = await waitFor(s.id, (x) => x.state === 'failed');
    expect(f.status.message).toBe('no floor found');
  });

  it('processes one room at a time', async () => {
    const a = await newSession();
    const b = await newSession();
    await upload(a, 12);
    await upload(b, 12);
    await post(`/api/session/${a.id}/finish`, '', { 'x-token': a.token });
    await post(`/api/session/${b.id}/finish`, '', { 'x-token': b.token });
    expect((await json(fetch(`${base}/api/session/${b.id}`))).state).toBe('queued');
    await waitFor(b.id, (x) => x.state === 'done');
    expect((await json(fetch(`${base}/api/session/${a.id}`))).state).toBe('done');
  });

  it('serves the built pages but nothing outside them, and no offline cache worker', async () => {
    expect(await (await fetch(`${base}/`)).text()).toContain('trainer');
    expect(await (await fetch(`${base}/room.html`)).text()).toContain('room page');
    expect((await fetch(`${base}/sw.js`)).status).toBe(404);
    expect((await fetch(`${base}/..%2f..%2ffake.cjs`)).status).toBe(404);
    expect((await fetch(`${base}/rooms/..%2f..%2ffake.cjs/layout.json`)).status).toBe(404);
  });

  it('lists and deletes rooms only for this computer, not through the public link', async () => {
    const s = await newSession();
    await upload(s, 12);
    await post(`/api/session/${s.id}/finish`, '', { 'x-token': s.token });
    const { room } = await waitFor(s.id, (x) => x.state === 'done');
    expect((await fetch(`${base}/api/rooms`, { headers: { 'cf-ray': 'abc' } })).status).toBe(403);
    const list = await json(fetch(`${base}/api/rooms`));
    expect(list.rooms.map((r: any) => r.id)).toEqual([room]);
    expect(list.rooms[0]).toMatchObject({ photos: 12, stage: 'done' });
    expect((await fetch(`${base}/api/rooms/${room}`, { method: 'DELETE', headers: { 'cf-ray': 'abc' } })).status).toBe(403);
    expect((await fetch(`${base}/api/rooms/${room}`, { method: 'DELETE' })).status).toBe(200);
    expect(existsSync(join(root, 'rooms', room))).toBe(false);
  });
});

describe('room server sessions', () => {
  it('expire when unused', async () => {
    await start({ sessionTtlMs: 100 });
    const s = await newSession();
    await new Promise((r) => setTimeout(r, 250));
    expect((await fetch(`${base}/api/session/${s.id}`)).status).toBe(404);
    expect(readdirSync(join(root, 'rooms'))).toEqual([]);
  });

  it('starts a scan only for this computer: not through the public link, not for another site pointed at it', async () => {
    await start();
    const port = new URL(base).port;
    expect(await raw('POST', '/api/session', { 'cf-ray': 'abc-LHR' })).toBe(403);
    // DNS rebinding: a web page whose own name now points at 127.0.0.1
    expect(await raw('POST', '/api/session', { host: `evil.example:${port}` })).toBe(403);
    expect(await raw('GET', '/api/rooms', { host: `evil.example:${port}` })).toBe(403);
    expect(await raw('POST', '/api/session', { host: `localhost:${port}` })).toBe(200);
    expect(await raw('GET', '/api/rooms', { host: `127.0.0.1:${port}` })).toBe(200);
  });

  it('a room left half built when the server stopped shows as failed after a restart, so it can be deleted', async () => {
    const left = mkdtempSync(join(tmpdir(), 'roomserver-left-'));
    for (const [id, stage] of [['aaaaaaaaaaaa', '3d'], ['bbbbbbbbbbbb', 'queued'], ['cccccccccccc', 'done']]) {
      mkdirSync(join(left, id));
      writeFileSync(join(left, id, 'room.json'), JSON.stringify({ id, created: 1, photos: 30 }));
      writeFileSync(join(left, id, 'status.json'), JSON.stringify({ stage, percent: 50, message: 'x' }));
    }
    writeFileSync(join(left, 'dddddddddddd'), 'not a room'); // stray file
    await start({ rooms: left });
    const { rooms } = await json(fetch(`${base}/api/rooms`));
    const stage = Object.fromEntries(rooms.map((r: any) => [r.id, r.stage]));
    expect(stage).toEqual({ aaaaaaaaaaaa: 'failed', bbbbbbbbbbbb: 'failed', cccccccccccc: 'done' });
    expect(rooms.find((r: any) => r.id === 'aaaaaaaaaaaa').message).toMatch(/stopped/);
    expect((await fetch(`${base}/api/rooms/aaaaaaaaaaaa`, { method: 'DELETE' })).status).toBe(200);
  });

  it('stops a room that takes far too long, and the next one still runs', async () => {
    await start({ pipelineTimeoutMs: 400 });
    const a = await newSession();
    await upload(a, 14);
    await post(`/api/session/${a.id}/finish`, undefined, { 'x-token': a.token });
    const b = await newSession();
    await upload(b, 12);
    await post(`/api/session/${b.id}/finish`, undefined, { 'x-token': b.token });
    const sa = await waitFor(a.id, (s) => s.state === 'failed');
    expect(sa.status.message).toMatch(/too long/);
    await waitFor(b.id, (s) => s.state === 'done');
  });
});
