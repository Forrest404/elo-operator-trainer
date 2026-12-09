import type { Server } from 'node:http';
import type { Http2SecureServer } from 'node:http2';
import { WebSocketServer, WebSocket } from 'ws';
import { SIM_PATH } from '../src/net/protocol';
import type { SimHost } from './SimHost';
import type { HapticsLink } from './hapticsLink';
import { HAPTICS } from '../src/config';

const TICK_MS = 4;
const SEND_EVERY_MS = 8;
/** A headset quiet for this long can be replaced (it was taken off or its page went away). */
const IDLE_TAKEOVER_MS = 2000;
const REPORT_MS = 5000;
/** The trigger motor goes back to its free level when the headset has been quiet this long. */
const HAPTICS_QUIET_MS = 500;

/**
 * Put the simulator on `http` at SIM_PATH. It only runs while a headset is connected.
 * `source` gives the world to use for each new connection (see freshHost: it reloads a changed kitchen).
 * `haptics`, if given, is told how hard the claw squeezes (see HAPTICS in config.ts).
 */
export function attachSim(http: Server | Http2SecureServer, source: SimHost | (() => Promise<SimHost>), log: (s: string) => void, haptics?: HapticsLink) {
  const current = typeof source === 'function' ? source : async () => source;
  let host: SimHost;
  const wss = new WebSocketServer({ noServer: true });
  let operator: WebSocket | null = null;
  let heard = 0;
  let timer: ReturnType<typeof setInterval> | null = null;

  const stopLoop = () => {
    if (timer) clearInterval(timer);
    timer = null;
    haptics?.rest();
  };

  const startLoop = () => {
    stopLoop();
    let last = performance.now();
    let sent = 0;
    let report = { at: last, sim: host.simTime, busy: 0 };
    timer = setInterval(() => {
      const now = performance.now();
      host.advance((now - last) / 1000);
      last = now;
      report.busy += performance.now() - now;
      if (haptics) {
        if (now - heard < HAPTICS_QUIET_MS) haptics.set(host.robot.squeeze(HAPTICS.side));
        else haptics.rest();
      }
      if (now - sent >= SEND_EVERY_MS && operator?.readyState === WebSocket.OPEN) {
        sent = now;
        operator.send(JSON.stringify(host.snapshot()));
      }
      if (now - report.at >= REPORT_MS) {
        const wall = (now - report.at) / 1000;
        log(`speed ${((host.simTime - report.sim) / wall).toFixed(2)}x real time, physics using ${Math.round((report.busy / (wall * 1000)) * 100)}% of one core`);
        report = { at: now, sim: host.simTime, busy: 0 };
      }
    }, TICK_MS);
  };

  const onUpgrade = (req: any, socket: any, head: any) => {
    if (req.url !== SIM_PATH) return; // not ours (e.g. Vite's own reload socket)
    wss.handleUpgrade(req, socket, head, async (ws) => {
      if (operator && performance.now() - heard < IDLE_TAKEOVER_MS) {
        ws.send(JSON.stringify({ t: 'busy' }));
        ws.close();
        return;
      }
      operator?.close();
      operator = ws;
      heard = performance.now();
      stopLoop();
      try {
        host = await current();
      } catch (e) {
        log(`could not load the kitchen: ${(e as Error).message}`);
        ws.close();
        return;
      }
      if (ws !== operator) return; // replaced while loading
      if (ws.readyState !== WebSocket.OPEN) {
        operator = null; // gone while loading
        return;
      }
      heard = performance.now();
      ws.send(JSON.stringify(host.hello()));
      log('headset connected');
      startLoop();
      let refused = false;
      ws.on('message', (data) => {
        if (ws !== operator) return;
        let m: unknown = null;
        try {
          m = JSON.parse(String(data));
        } catch {
          // not JSON: refused below
        }
        if (host.handle(m)) heard = performance.now();
        else if (!refused) {
          refused = true; // said once: a page for another robot sends ninety of these a second
          log('ignoring messages this robot cannot use: they are damaged, or the page in the headset is for a different robot (reload it)');
        }
      });
      ws.on('close', () => {
        if (ws !== operator) return;
        operator = null;
        host.hold();
        stopLoop();
        log('headset disconnected');
      });
    });
  };
  http.on('upgrade', onUpgrade);

  return () => {
    stopLoop();
    haptics?.stop();
    http.off('upgrade', onUpgrade);
    for (const c of wss.clients) c.terminate();
  };
}
