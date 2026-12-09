import { defineConfig, type Plugin } from 'vite';
import basicSsl from '@vitejs/plugin-basic-ssl';
import { createHash } from 'node:crypto';
import { readdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { join, relative, sep } from 'node:path';
import { homedir } from 'node:os';

/**
 * Offline support: after the build, write dist/sw.js, a service worker that pre-caches every file of
 * this build (app code, physics engine, kitchen + robot models, icons). Its version is a hash of the
 * build, so a new deploy installs a fresh cache in the background and takes over on the next launch.
 */
function offlineCache(): Plugin {
  let outDir = 'dist';
  return {
    name: 'elo-offline-cache',
    apply: 'build',
    configResolved(c) {
      outDir = c.build.outDir;
    },
    closeBundle() {
      const files: string[] = [];
      const walk = (dir: string) => {
        for (const f of readdirSync(dir)) {
          const p = join(dir, f);
          if (statSync(p).isDirectory()) walk(p);
          else files.push(relative(outDir, p).split(sep).join('/'));
        }
      };
      walk(outDir);
      const precache = files.filter((f) => f !== 'sw.js' && !f.startsWith('.well-known/')).sort();
      const hash = createHash('sha256').update(SW_TEMPLATE);
      for (const f of precache) hash.update(f).update(readFileSync(join(outDir, f)));
      const version = hash.digest('hex').slice(0, 12);
      const urls = ['./', ...precache.map((f) => './' + f)];
      writeFileSync(join(outDir, 'sw.js'), SW_TEMPLATE.replace('__VERSION__', version).replace('__URLS__', JSON.stringify(urls)));
      console.log(`offline cache: ${precache.length} files, version ${version}`);
    },
  };
}

const SW_TEMPLATE = `/* ELO Operator Trainer offline cache (generated at build time) */
const CACHE = 'elo-__VERSION__';
const URLS = __URLS__;

self.addEventListener('install', (e) => {
  // download this whole version in the background; it takes over on the next launch
  e.waitUntil(caches.open(CACHE).then((c) => c.addAll(URLS)));
});

self.addEventListener('activate', (e) => {
  e.waitUntil(
    caches.keys()
      .then((keys) => Promise.all(keys.filter((k) => k.startsWith('elo-') && k !== CACHE).map((k) => caches.delete(k))))
      .then(() => self.clients.claim()),
  );
});

self.addEventListener('fetch', (e) => {
  const req = e.request;
  if (req.method !== 'GET' || new URL(req.url).origin !== self.location.origin) return;
  // the app shell for page loads; everything else straight from the cache, network as a fallback
  // a page of this build (bench.html) is served as itself; any other address opens the trainer
  const page = './' + new URL(req.url).pathname.split('/').pop();
  const key = req.mode === 'navigate' ? (page.endsWith('.html') && URLS.includes(page) ? page : './index.html') : req;
  e.respondWith(
    caches.open(CACHE).then((c) =>
      c.match(key, { ignoreSearch: true, ignoreVary: true }).then((hit) => hit || fetch(req).then((res) => {
        if (res.ok && req.mode !== 'navigate') c.put(req, res.clone());
        return res;
      })),
    ),
  );
});
`;

/** `npm run quest`: this computer runs the physics and the headset only draws (see server/). */
function macPhysics(): Plugin {
  return {
    name: 'elo-mac-physics',
    apply: 'serve',
    async configureServer(server) {
      const { start } = await server.ssrLoadModule('/server/start.ts');
      await start(server.httpServer, server.config.root, (s: string) => server.config.logger.info(`[sim] ${s}`));
    },
  };
}

/**
 * Dev server only: scanned rooms (`?room=<id>`) from the room scanner's folder, so the trainer can be
 * worked on against a real room without `npm run room`. Only a room's layout.json and scan.glb.
 */
function scannedRooms(): Plugin {
  return {
    name: 'elo-scanned-rooms',
    apply: 'serve',
    configureServer(server) {
      const dir = process.env.ELO_ROOMS ?? join(homedir(), '.cache', 'elo-roomscan', 'rooms');
      server.middlewares.use((req, res, next) => {
        const m = /\/rooms\/([a-z0-9-]{4,40})\/(layout\.json|scan\.glb)$/.exec((req.url ?? '').split('?')[0]);
        if (!m) return next();
        try {
          const body = readFileSync(join(dir, m[1], m[2]));
          res.setHeader('Content-Type', m[2].endsWith('.json') ? 'application/json' : 'model/gltf-binary');
          res.end(body);
        } catch {
          res.statusCode = 404;
          res.end('no such room');
        }
      });
    },
  };
}

/**
 * Modes (`vite --mode <name>`), so the npm scripts need no shell-specific syntax and run the same on
 * macOS, Windows and Linux:
 * - quest:    this computer runs the physics, a headset on the same Wi-Fi draws it (HTTPS)
 * - questusb: the same over a USB cable (plain HTTP on localhost)
 * - laptop:   this computer only (plain HTTP)
 * The older environment variables (VITE_PHYSICS=mac, NO_SSL=1) still work.
 */
export default defineConfig(({ command, mode }) => {
  const host = mode === 'quest' || mode === 'questusb' || process.env.VITE_PHYSICS === 'mac';
  const plainHttp = mode === 'questusb' || mode === 'laptop' || process.env.NO_SSL === '1';
  return {
  base: './',
  // HTTPS is required for WebXR on the Quest browser when served over the LAN.
  plugins: [...(command === 'serve' && !plainHttp ? [basicSsl()] : []), offlineCache(), scannedRooms(), ...(host ? [macPhysics()] : [])],
  // tells the page that the computer serving it runs the physics (see src/app/engine.ts)
  define: { 'import.meta.env.VITE_PHYSICS': JSON.stringify(host ? 'mac' : '') },
  server: { port: 5173, host: true },
  build: {
    target: 'es2022',
    chunkSizeWarningLimit: 4000,
    // bench.html: how fast the physics runs on the device that opens it
    rollupOptions: { input: { main: 'index.html', bench: 'bench.html', room: 'room.html', scan: 'scan.html' } },
  },
  optimizeDeps: { exclude: ['@mujoco/mujoco'] },
  test: { environment: 'node', testTimeout: 30000 },
  };
});
