import { ease, torqueFor, type Eased, type TorqueRange } from '../src/app/haptics';

export interface HapticsConfig extends TorqueRange {
  url: string;
  smoothing: number;
  sendEveryMs: number;
  step: number;
  retryMs: number;
  /** spring stiffness (V/rad) and damping (V per rad/s) the board is kept at */
  stiffness: number;
  damping: number;
  /** start a stopped spring again once the claw is empty */
  autoStart: boolean;
}

export interface HapticsLink {
  /** How hard the claw is squeezing now (0..1). Call it often; it also keeps the link awake. */
  set(squeeze: number): void;
  /** Nobody is driving: back to the free level, then leave the control program alone. */
  rest(): void;
  stop(): void;
}

/** How often the control program is asked for its status while a claw is being driven (ms). */
const STATUS_EVERY_MS = 400;
const TIMEOUT_MS = 500;
const HEADERS = { 'X-Spring': '1' };

/** A stopped spring is started again at most this often (ms). */
const START_EVERY_MS = 2000;

/**
 * Talks to the trigger motor through quest-haptics' control program (`python3 spring.py`), the same
 * way its own page does, and only after the program has answered with a status that is recognisably
 * the motor's. It sets the maximum torque ("M <volts>") from the claw's squeeze, keeps the spring's
 * stiffness and damping at the configured values (the board forgets them when it restarts), and, if
 * allowed, starts a stopped spring again while the torque is at the empty-claw level. The status
 * requests are also what keeps that program talking to the board, so they stop when the claw is not
 * being driven.
 */
export function hapticsLink(cfg: HapticsConfig, log: (s: string) => void): HapticsLink {
  let timer: ReturnType<typeof setInterval> | null = null;
  let busy = false;
  const level: Eased = { value: 0, rate: 0 };
  let levelAt = 0;
  let want = cfg.freeVolts;
  /** what the board was last told; NaN = it must be told again */
  let sent = NaN;
  let found = false;
  let live = false;
  let springOn: boolean | null = null;
  /** the board's own latest report */
  let board: { state?: unknown; k?: unknown; d?: unknown; fault?: unknown; error?: unknown } = {};
  let startedAt = -Infinity;
  let saidMissing = false;
  let statusAt = -Infinity;
  let retryAt = -Infinity;

  const call = async (path: string, body?: string) => {
    const res = await fetch(cfg.url + path, {
      method: body === undefined ? 'GET' : 'POST',
      headers: HEADERS,
      body,
      signal: AbortSignal.timeout(TIMEOUT_MS),
    });
    if (!res.ok) throw new Error(`answered ${res.status}`);
    return (await res.json()) as Record<string, unknown>;
  };

  const readStatus = async () => {
    const s = await call('/state');
    statusAt = performance.now();
    const isMotor = typeof s.live === 'boolean' && typeof s.problem === 'string';
    if (isMotor && !found) log('trigger motor: control program found');
    if (!isMotor && !saidMissing) {
      saidMissing = true;
      log(`trigger motor: the program at ${cfg.url} is not the motor's control program; leaving it alone`);
    }
    found = isMotor;
    if (!found) return;
    saidMissing = false;
    live = s.live === true;
    board = s;
    const on = live && s.state === 'on';
    if (on !== springOn) {
      springOn = on;
      const why = typeof s.fault === 'string' && s.fault ? ` (${s.fault})` : '';
      const next = cfg.autoStart ? 'It is started again once the claw is empty' : 'Press Start spring on its page';
      log(on ? 'trigger motor: spring is on, the claw now sets how hard it pushes' : `trigger motor: spring is off${why}. ${next}`);
    }
    // the board forgets the torque when it restarts, and the page's slider can change it
    // (its status is rounded and a moment old, so allow for that)
    if (typeof s.m === 'number' && Math.abs(s.m - sent) > Math.max(cfg.step, 0.02) && Math.abs(s.m - want) > Math.max(cfg.step, 0.02)) sent = NaN;
  };

  const sendTorque = async () => {
    const v = want;
    await call('/cmd', `M ${v.toFixed(2)}`);
    sent = v;
  };

  /** The board forgets stiffness and damping when it restarts, and its page can change them. */
  const keepSettings = async () => {
    if (typeof board.k === 'number' && Math.abs(board.k - cfg.stiffness) > 0.01) await call('/cmd', `K ${cfg.stiffness}`);
    if (typeof board.d === 'number' && Math.abs(board.d - cfg.damping) > 0.0005) await call('/cmd', `D ${cfg.damping}`);
  };

  /** A stopped spring (never started, or cut off by one of the board's own checks) is started again,
   *  but only while the claw is empty, so it comes back with the torque at its lowest. */
  const startIfStopped = async () => {
    if (!cfg.autoStart || board.state !== 'off') return;
    if (want !== cfg.freeVolts || sent !== want) return;
    const now = performance.now();
    if (now - startedAt < START_EVERY_MS) return;
    startedAt = now;
    await call('/cmd', 'A');
  };

  /** A real change, or the last small step onto one of the two end values. */
  const worthSending = () =>
    !(Math.abs(want - sent) < cfg.step) || (want !== sent && (want === cfg.freeVolts || want === cfg.maxVolts));

  const tick = async () => {
    if (busy) return;
    const now = performance.now();
    if (!found && now < retryAt) return;
    busy = true;
    try {
      const fresh = !found || now - statusAt >= STATUS_EVERY_MS;
      if (fresh) await readStatus();
      if (found && live) {
        if (fresh) await keepSettings();
        if (worthSending()) await sendTorque();
        if (fresh) await startIfStopped();
      }
    } catch {
      if (!saidMissing) {
        saidMissing = true;
        log(`trigger motor: control program not found at ${cfg.url} (start it with "python3 spring.py" in quest-haptics). The trainer runs without it`);
      }
      found = false;
      springOn = null;
      sent = NaN;
      retryAt = performance.now() + cfg.retryMs;
    } finally {
      busy = false;
    }
  };

  const sleep = () => {
    if (timer) clearInterval(timer);
    timer = null;
  };

  return {
    set(squeeze) {
      const now = performance.now();
      const x = Number.isFinite(squeeze) ? squeeze : 0;
      // after a pause (first call, or back from resting) it still eases in instead of jumping
      ease(level, x, Math.min((now - levelAt) / 1000, 0.02), cfg.smoothing);
      levelAt = now;
      want = torqueFor(level.value, cfg);
      if (!timer) {
        timer = setInterval(tick, cfg.sendEveryMs);
        timer.unref?.();
        void tick();
      }
    },
    rest() {
      if (!timer) return;
      sleep();
      level.value = level.rate = 0;
      want = cfg.freeVolts;
      if (!found) return;
      // one last word, even if a request is in flight: wait for it, then say it
      const say = async () => {
        for (let i = 0; i < 100 && busy; i++) await new Promise((r) => setTimeout(r, 5));
        try {
          await sendTorque();
        } catch {
          sent = NaN;
        }
      };
      void say();
    },
    stop() {
      sleep();
    },
  };
}
