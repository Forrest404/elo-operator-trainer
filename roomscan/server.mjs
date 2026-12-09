// The room scanner's server. It serves the built trainer and its two room pages, takes the phone's
// photos, runs the pipeline on them one room at a time, and serves the finished rooms.
//
//   npm run room        on this computer, plus a public https link for the phone (Cloudflare quick tunnel)
//   npm run room:local  on this computer only (the phone camera needs https, so this is for testing)
//
// Who can do what:
//   - anyone with the link: open the pages, start a scan session, open a room whose random id they know
//   - only the phone that scanned the session's QR code: upload photos and finish (the code carries a secret token)
//   - only this computer (not through the public link): list and delete earlier rooms
import { createServer } from 'node:http';
import { spawn } from 'node:child_process';
import { randomBytes } from 'node:crypto';
import { createWriteStream, existsSync, mkdirSync, readFileSync, readdirSync, renameSync, rmSync, statSync, writeFileSync } from 'node:fs';
import { homedir, networkInterfaces } from 'node:os';
import { dirname, extname, join, resolve, sep } from 'node:path';
import { fileURLToPath } from 'node:url';
import QRCode from 'qrcode';

const TYPES = {
  '.html': 'text/html; charset=utf-8', '.js': 'text/javascript', '.mjs': 'text/javascript', '.css': 'text/css', '.json': 'application/json',
  '.glb': 'model/gltf-binary', '.wasm': 'application/wasm', '.png': 'image/png', '.jpg': 'image/jpeg', '.svg': 'image/svg+xml',
  '.webmanifest': 'application/manifest+json', '.ktx2': 'image/ktx2', '.hdr': 'application/octet-stream', '.bin': 'application/octet-stream',
};
const ID = /^[a-z0-9]{8,40}$/;
const hex = (n) => randomBytes(n).toString('hex');

/**
 * @param {object} o
 * @param {string} o.dist        the built trainer (npm run build)
 * @param {string} o.rooms       where rooms are kept
 * @param {string[]} o.pipeline  the command that processes a room; the room's folder is added at the end
 * @param {() => string} o.publicUrl  the address the phone and the headset use
 * @param {string[]} [o.preview] the command that maps a scan while it is filmed (the room's folder is
 *   added); one runs at a time, for the newest scan still filming, and never while a room is built
 */
export function createRoomServer({ dist, rooms, pipeline, preview = null, publicUrl, minPhotos = 20, maxPhotos = 200, maxBytes = 3e6, sessionTtlMs = 3600e3, pipelineTimeoutMs = 30 * 60e3, log = () => {} }) {
  dist = resolve(dist);
  rooms = resolve(rooms);
  mkdirSync(rooms, { recursive: true });
  // a room still queued or being built belongs to a server that has stopped: nothing will finish it
  for (const id of readdirSync(rooms)) {
    const dir = join(rooms, id);
    if (!ID.test(id) || !existsSync(join(dir, 'room.json'))) continue;
    let stage;
    try {
      stage = JSON.parse(readFileSync(join(dir, 'status.json'), 'utf8')).stage;
    } catch {}
    if (stage !== 'done' && stage !== 'failed')
      writeFileSync(join(dir, 'status.json'), JSON.stringify({ stage: 'failed', percent: 100, message: 'the room scanner was stopped while this room was being built: scan again' }));
  }
  /** id -> { id, token, room, dir, photos, state, touched } ; state: waiting | uploading | queued | processing | done | failed */
  const sessions = new Map();
  const queue = [];
  let running = null;
  let child = null;
  /** the map maker: { s, proc, stopping } */
  let mapper = null;

  /** the newest scan still filming gets the map maker; no one does while a room is queued or built */
  function wantMapper() {
    if (!preview) return;
    const building = running || queue.length;
    let target = null;
    if (!building)
      for (const s of sessions.values())
        if (s.state === 'uploading' && !s.mapFailed && (!target || s.created > target.created)) target = s;
    if (mapper && mapper.s !== target) stopMapper();
    if (!mapper && target) startMapper(target);
  }
  function startMapper(s) {
    const log = createWriteStream(join(s.dir, 'preview.log'), { flags: 'a' });
    const proc = spawn(preview[0], [...preview.slice(1), s.dir], { stdio: ['pipe', 'pipe', 'pipe'], env: { ...process.env, PYTORCH_ENABLE_MPS_FALLBACK: '1' } });
    proc.stdout.pipe(log, { end: false });
    proc.stderr.pipe(log, { end: false });
    proc.stdin.on('error', () => {});
    const m = (mapper = { s, proc, stopping: false });
    const gone = () => {
      if (m.gone) return;
      m.gone = true;
      log.end();
      if (!m.stopping) s.mapFailed = true;
      if (mapper === m) mapper = null;
      // a build waiting for the map maker to go can start now; or another scan can have it
      runNext();
      wantMapper();
    };
    proc.on('error', gone);
    proc.on('exit', gone);
  }
  function stopMapper() {
    const m = mapper;
    if (!m || m.stopping) return;
    m.stopping = true;
    m.proc.kill('SIGTERM');
    setTimeout(() => m.gone || m.proc.kill('SIGKILL'), 3000).unref();
  }

  const statusOf = (dir) => {
    try {
      return JSON.parse(readFileSync(join(dir, 'status.json'), 'utf8'));
    } catch {
      return null;
    }
  };

  function sweep() {
    const now = Date.now();
    for (const s of sessions.values()) {
      if (now - s.touched < sessionTtlMs) continue;
      sessions.delete(s.id);
      if (mapper?.s === s) stopMapper();
      // photos of a scan that was never finished are not kept
      if (s.state === 'waiting' || s.state === 'uploading') rmSync(s.dir, { recursive: true, force: true });
    }
  }
  const sweeper = setInterval(sweep, Math.min(60e3, sessionTtlMs)).unref();

  function runNext() {
    if (running || !queue.length) return;
    // the map maker holds the 3D model: the build waits until it has gone
    if (mapper) return stopMapper();
    const s = (running = queue.shift());
    s.state = 'processing';
    log(`room ${s.room}: processing ${s.photos} photos`);
    const out = createWriteStream(join(s.dir, 'run.log'));
    const p = spawn(pipeline[0], [...pipeline.slice(1), s.dir], { stdio: ['ignore', 'pipe', 'pipe'], env: { ...process.env, PYTORCH_ENABLE_MPS_FALLBACK: '1' } });
    child = p;
    p.stdout.pipe(out, { end: false });
    p.stderr.pipe(out, { end: false });
    let tooLong = false;
    const timer = setTimeout(() => {
      tooLong = true;
      p.kill('SIGKILL');
    }, pipelineTimeoutMs);
    timer.unref();
    const finish = (code) => {
      if (running !== s) return;
      clearTimeout(timer);
      child = null;
      out.end();
      const st = statusOf(s.dir);
      s.state = st?.stage === 'done' && code === 0 ? 'done' : 'failed';
      if (s.state === 'failed' && (tooLong || st?.stage !== 'failed'))
        writeFileSync(join(s.dir, 'status.json'), JSON.stringify({ stage: 'failed', percent: 100, message: tooLong ? `building the room took too long (over ${Math.round(pipelineTimeoutMs / 60e3)} min) and was stopped` : `processing stopped (code ${code}); see run.log` }));
      log(`room ${s.room}: ${s.state}${s.state === 'failed' ? ` (${statusOf(s.dir)?.message})` : ''}`);
      running = null;
      runNext();
      wantMapper();
    };
    p.on('error', () => finish(-1));
    p.on('exit', finish);
  }

  const send = (res, code, body, type = 'application/json') => {
    res.writeHead(code, { 'Content-Type': type, 'Cache-Control': 'no-store' });
    res.end(typeof body === 'string' || Buffer.isBuffer(body) ? body : JSON.stringify(body));
  };
  /** this computer: from loopback, not through the tunnel (Cloudflare adds cf-ray), and addressed by a
   * local name (a web page whose own name was pointed at 127.0.0.1 sends its own name as Host) */
  const isLocal = (req) =>
    !req.headers['cf-ray'] &&
    ['127.0.0.1', '::1', '::ffff:127.0.0.1'].includes(req.socket.remoteAddress) &&
    /^(localhost|127\.0\.0\.1|\[::1\])(:\d+)?$/i.test(req.headers.host ?? '');
  const session = (id) => {
    const s = ID.test(id) ? sessions.get(id) : null;
    if (s) s.touched = Date.now();
    return s;
  };

  function readBody(req, res, limit) {
    return new Promise((ok) => {
      if (Number(req.headers['content-length'] ?? 0) > limit) {
        send(res, 413, { error: 'photo too big' });
        req.resume();
        return ok(null);
      }
      const parts = [];
      let n = 0;
      req.on('data', (c) => {
        n += c.length;
        if (n <= limit) parts.push(c);
      });
      req.on('end', () => {
        if (n > limit) {
          send(res, 413, { error: 'photo too big' });
          return ok(null);
        }
        ok(Buffer.concat(parts));
      });
      req.on('error', () => ok(null));
    });
  }

  function listRooms() {
    const out = [];
    for (const id of readdirSync(rooms)) {
      const dir = join(rooms, id);
      if (!ID.test(id) || !existsSync(join(dir, 'room.json'))) continue;
      let meta;
      try {
        meta = JSON.parse(readFileSync(join(dir, 'room.json'), 'utf8'));
      } catch {
        continue;
      }
      out.push({ ...meta, stage: statusOf(dir)?.stage ?? 'queued', message: statusOf(dir)?.message ?? '' });
    }
    return out.sort((a, b) => b.created - a.created);
  }

  async function api(req, res, path) {
    let m;
    if (path === '/api/info' && req.method === 'GET') return send(res, 200, { public: publicUrl(), local: isLocal(req) });
    if (path === '/api/session' && req.method === 'POST') {
      if (!isLocal(req)) return send(res, 403, { error: 'start a scan on the computer running the room scanner: open http://localhost' + (req.socket.localPort ? `:${req.socket.localPort}` : '') + '/room.html there' });
      sweep();
      const s = { id: hex(6), token: hex(18), room: hex(6), photos: 0, state: 'waiting', touched: Date.now(), created: Date.now(), headings: {} };
      s.dir = join(rooms, s.room);
      sessions.set(s.id, s);
      return send(res, 200, { id: s.id, token: s.token, scanUrl: `${publicUrl()}/scan.html?s=${s.id}&t=${s.token}` });
    }
    if ((m = /^\/api\/session\/([^/]+)(\/[a-z.]+)?$/.exec(path))) {
      const s = session(m[1]);
      if (!s) return send(res, 404, { error: 'this scan has expired: start again on the computer' });
      const what = m[2] ?? '';
      if (what === '' && req.method === 'GET') {
        const st = statusOf(s.dir);
        return send(res, 200, { state: s.state, photos: s.photos, room: s.state === 'done' ? s.room : undefined, status: st, queued: s.state === 'queued' ? queue.indexOf(s) + (running ? 1 : 0) : 0 });
      }
      if (what === '/preview' && req.method === 'GET') {
        let map = null;
        try {
          map = JSON.parse(readFileSync(join(s.dir, 'preview.json'), 'utf8'));
        } catch {}
        const state = !preview ? 'off' : s.mapFailed ? 'failed' : mapper?.s === s ? (map ? 'working' : 'starting') : running || queue.length ? 'paused' : s.photos ? 'starting' : 'waiting';
        return send(res, 200, { state: s.state === 'waiting' && state !== 'off' ? 'waiting' : state, map });
      }
      if (what === '/qr.svg' && req.method === 'GET') {
        const svg = await QRCode.toString(`${publicUrl()}/scan.html?s=${s.id}&t=${s.token}`, { type: 'svg', margin: 1, errorCorrectionLevel: 'M' });
        return send(res, 200, svg, 'image/svg+xml');
      }
      if (req.method !== 'POST') return send(res, 405, { error: 'method' });
      if (req.headers['x-token'] !== s.token) {
        req.resume();
        return send(res, 403, { error: 'not this scan’s phone' });
      }
      if (what === '/photo') {
        const body = await readBody(req, res, maxBytes);
        if (!body) return;
        if (s.state !== 'waiting' && s.state !== 'uploading') return send(res, 409, { error: 'this scan is already finished' });
        if (s.photos >= maxPhotos) return send(res, 429, { error: `that is enough photos (${maxPhotos}): press Finish` });
        if (!(body.length > 3 && body[0] === 0xff && body[1] === 0xd8 && body[2] === 0xff)) return send(res, 400, { error: 'not a JPEG photo' });
        mkdirSync(join(s.dir, 'images'), { recursive: true });
        s.photos++;
        s.state = 'uploading';
        const name = `${String(s.photos).padStart(4, '0')}.jpg`;
        writeFileSync(join(s.dir, 'images', name), body);
        // which way the phone pointed (its own frame, degrees): heading 0-360, pitch -90 (down) to 90
        const h = Number(req.headers['x-heading']);
        const t = Number(req.headers['x-pitch']);
        if (req.headers['x-heading'] !== undefined && Number.isFinite(h)) {
          s.headings[name] = [Math.round((((h % 360) + 360) % 360) * 10) / 10, Number.isFinite(t) && Math.abs(t) <= 90 ? Math.round(t * 10) / 10 : null];
          writeFileSync(join(s.dir, 'images', 'headings.tmp'), JSON.stringify(s.headings));
          renameSync(join(s.dir, 'images', 'headings.tmp'), join(s.dir, 'images', 'headings.json'));
        }
        wantMapper();
        return send(res, 200, { photos: s.photos });
      }
      if (what === '/finish') {
        req.resume();
        if (s.state !== 'uploading') return send(res, 409, { error: s.state === 'waiting' ? 'no photos yet' : 'already finished' });
        if (s.photos < minPhotos) return send(res, 400, { error: `take at least ${minPhotos} photos (${s.photos} so far)` });
        s.state = 'queued';
        writeFileSync(join(s.dir, 'room.json'), JSON.stringify({ id: s.room, created: Date.now(), photos: s.photos }));
        writeFileSync(join(s.dir, 'status.json'), JSON.stringify({ stage: 'queued', percent: 0, message: 'waiting for the room before it' }));
        queue.push(s);
        log(`room ${s.room}: ${s.photos} photos in, queued`);
        runNext();
        return send(res, 200, { state: s.state });
      }
      return send(res, 404, { error: 'no such thing' });
    }
    if (path === '/api/rooms' && req.method === 'GET') {
      if (!isLocal(req)) return send(res, 403, { error: 'only on the computer running the server' });
      return send(res, 200, { rooms: listRooms() });
    }
    if ((m = /^\/api\/rooms\/([a-z0-9]+)$/.exec(path)) && req.method === 'DELETE') {
      if (!isLocal(req)) return send(res, 403, { error: 'only on the computer running the server' });
      if (!ID.test(m[1]) || !existsSync(join(rooms, m[1]))) return send(res, 404, { error: 'no such room' });
      if (running?.room === m[1] || queue.some((s) => s.room === m[1])) return send(res, 409, { error: 'this room is still being processed' });
      rmSync(join(rooms, m[1]), { recursive: true, force: true });
      for (const s of sessions.values()) if (s.room === m[1]) sessions.delete(s.id);
      return send(res, 200, { deleted: m[1] });
    }
    return send(res, 404, { error: 'no such thing' });
  }

  function file(res, full, extraHeaders = {}) {
    try {
      if (!statSync(full).isFile()) throw new Error();
    } catch {
      return send(res, 404, 'not found', 'text/plain');
    }
    res.writeHead(200, { 'Content-Type': TYPES[extname(full)] ?? 'application/octet-stream', ...extraHeaders });
    res.end(readFileSync(full));
  }

  const server = createServer(async (req, res) => {
    res.setHeader('X-Content-Type-Options', 'nosniff');
    res.setHeader('Referrer-Policy', 'no-referrer'); // the scan page's address carries the upload token
    let path;
    try {
      path = decodeURIComponent((req.url ?? '/').split('?')[0]);
    } catch {
      return send(res, 400, 'bad address', 'text/plain');
    }
    if (path.includes('..') || path.includes('\0') || path.includes('\\')) return send(res, 404, 'not found', 'text/plain');
    try {
      if (path.startsWith('/api/')) return await api(req, res, path);
      const room = /^\/rooms\/([a-z0-9]{8,40})\/(layout\.json|scan\.glb)$/.exec(path);
      if (room) return file(res, join(rooms, room[1], room[2]), { 'Cache-Control': 'no-store' });
      // the built site's offline worker would answer every page with the trainer and cache the API: not here
      if (path === '/sw.js') return send(res, 404, 'not found', 'text/plain');
      const full = resolve(dist, '.' + (path.endsWith('/') ? path + 'index.html' : path));
      if (!full.startsWith(dist + sep)) return send(res, 404, 'not found', 'text/plain');
      return file(res, full);
    } catch (e) {
      log(`error on ${req.method} ${path}: ${e?.stack ?? e}`);
      if (!res.headersSent) send(res, 500, { error: 'server error' });
    }
  });
  /** stops the room being built, if any (the server is shutting down) */
  server.stopPipeline = () => {
    child?.kill('SIGKILL');
    mapper?.proc.kill('SIGKILL');
  };
  server.on('close', () => {
    clearInterval(sweeper);
    server.stopPipeline();
  });
  return server;
}

// ---------------------------------------------------------------------------------- run it

function lanAddress() {
  for (const list of Object.values(networkInterfaces())) for (const a of list ?? []) if (a.family === 'IPv4' && !a.internal) return a.address;
  return 'localhost';
}

/** A Cloudflare quick tunnel to `port`: resolves with its https address. */
function tunnel(port) {
  return new Promise((ok, fail) => {
    const p = spawn('cloudflared', ['tunnel', '--no-autoupdate', '--url', `http://localhost:${port}`], { stdio: ['ignore', 'pipe', 'pipe'] });
    let seen = '';
    const look = (c) => {
      seen += c;
      const m = /https:\/\/[a-z0-9-]+\.trycloudflare\.com/.exec(seen);
      if (m) ok({ url: m[0], proc: p });
    };
    p.stdout.on('data', look);
    p.stderr.on('data', look);
    p.on('error', () => fail(new Error('cloudflared is not installed (brew install cloudflared), or use npm run room:local')));
    p.on('exit', (c) => fail(new Error(`cloudflared stopped (code ${c})`)));
    setTimeout(() => fail(new Error('no tunnel address from cloudflared after 40 s')), 40e3).unref();
  });
}

if (process.argv[1] && resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  const here = dirname(fileURLToPath(import.meta.url));
  const repo = resolve(here, '..');
  const port = Number(process.env.PORT ?? 8790);
  const local = process.argv.includes('--local');
  const dist = join(repo, 'dist');
  if (!existsSync(join(dist, 'room.html'))) {
    console.error('Build the trainer first: npm run build');
    process.exit(1);
  }
  const base = process.env.ELO_ROOMSCAN ?? join(homedir(), '.cache', 'elo-roomscan');
  const python = join(base, 'venv', 'bin', 'python');
  if (!existsSync(python)) console.warn(`warning: no Python at ${python}; rooms will fail to process`);
  let publicBase = `http://${lanAddress()}:${port}`;
  const server = createRoomServer({
    dist, rooms: join(base, 'rooms'), pipeline: [python, join(here, 'pipeline', 'run.py')], preview: [python, join(here, 'pipeline', 'preview.py')], publicUrl: () => publicBase,
    log: (s) => console.log(`[room] ${s}`),
  });
  server.listen(port, async () => {
    let cf = null;
    if (!local) {
      try {
        console.log('[room] opening the public link…');
        cf = await tunnel(port);
        publicBase = cf.url;
      } catch (e) {
        console.error(`[room] ${e.message}`);
        process.exit(1);
      }
    }
    console.log(`\n  Room scanner ready.\n  On this computer open:  http://localhost:${port}/room.html\n  Public link:            ${publicBase}/room.html${local ? '  (no https: a phone camera will not open)' : ''}\n`);
    const stop = () => {
      server.stopPipeline();
      cf?.proc.kill();
      process.exit(0);
    };
    process.on('SIGINT', stop);
    process.on('SIGTERM', stop);
  });
}
