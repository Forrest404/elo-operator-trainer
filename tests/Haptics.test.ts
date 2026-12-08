import { describe, it, expect, afterEach } from 'vitest';
import { createServer, type Server } from 'node:http';
import type { AddressInfo } from 'node:net';
import { torqueFor, ease } from '../src/app/haptics';
import { hapticsLink, type HapticsLink } from '../server/hapticsLink';

const CFG = { url: '', freeVolts: 0.5, maxVolts: 2.0, curve: 1, smoothing: 0, sendEveryMs: 5, step: 0.03, retryMs: 20, stiffness: 40, damping: 0.2, autoStart: true };

describe('trigger motor: torque for a squeeze', () => {
  it('is the free level for an empty claw and the maximum at the hardest squeeze', () => {
    expect(torqueFor(0, CFG)).toBe(0.5);
    expect(torqueFor(1, CFG)).toBe(2.0);
  });
  it('with curve 1 it rises in a straight line', () => {
    expect(torqueFor(0.5, CFG)).toBeCloseTo(1.25, 6);
    expect(torqueFor(0.1, CFG)).toBeCloseTo(0.65, 6);
  });
  it('with a curve below 1 a light squeeze is already felt, and it still rises all the way to a full one', () => {
    const c = { ...CFG, freeVolts: 0, maxVolts: 3, curve: 0.5 };
    expect(torqueFor(0, c)).toBe(0);
    expect(torqueFor(0.1, c), 'a tenth of the way into the squeeze').toBeGreaterThan(0.9);
    expect(torqueFor(0.5, c)).toBeLessThan(2.4);
    expect(torqueFor(1, c)).toBe(3);
    let last = 0;
    for (let s = 0.02; s <= 1; s += 0.02) {
      const v = torqueFor(s, c);
      expect(v, `squeeze ${s.toFixed(2)}`).toBeGreaterThan(last);
      last = v;
    }
  });
  it('never leaves the allowed range, whatever it is given', () => {
    for (const s of [-1, 5, NaN, Infinity]) {
      const v = torqueFor(s, CFG);
      expect(v).toBeGreaterThanOrEqual(0.5);
      expect(v).toBeLessThanOrEqual(2.0);
    }
    expect(torqueFor(NaN, CFG)).toBe(0.5);
  });
});

describe('trigger motor: easing the squeeze', () => {
  const follow = (target: number, seconds: number, time = 0.06, from = 0) => {
    const st = { value: from, rate: 0 };
    const out: number[] = [];
    for (let t = 0; t < seconds; t += 0.004) out.push(ease(st, target, 0.004, time));
    return out;
  };
  it('starts gently, never overshoots, and arrives exactly', () => {
    const up = follow(1, 0.5);
    expect(up[0], 'no jump at the start').toBeLessThan(0.01);
    for (let i = 1; i < up.length; i++) expect(up[i]).toBeGreaterThanOrEqual(up[i - 1]);
    expect(Math.max(...up)).toBe(1);
    expect(up[up.length - 1]).toBe(1);
    const biggest = Math.max(...up.map((v, i) => v - (up[i - 1] ?? 0)));
    expect(biggest, 'no step bigger than a few percent').toBeLessThan(0.06);
  });
  it('gets most of the way there in about a tenth of a second', () => {
    const up = follow(1, 0.5);
    expect(up[Math.round(0.12 / 0.004)]).toBeGreaterThan(0.75);
  });
  it('eases back down the same way, to exactly the target', () => {
    const down = follow(0, 0.5, 0.06, 1);
    expect(down[0]).toBeGreaterThan(0.99);
    for (let i = 1; i < down.length; i++) expect(down[i]).toBeLessThanOrEqual(down[i - 1]);
    expect(down[down.length - 1]).toBe(0);
  });
  it('with no easing time it follows at once', () => {
    expect(follow(0.7, 0.004, 0)[0]).toBe(0.7);
  });
});

/** A stand-in for quest-haptics' spring.py: the same two addresses, the same header check. */
type Board = { state: string; fault: string; m: number; k: number; d: number };
function fakeSpring(status: (b: Board) => object = (b) => ({ live: true, ...b, problem: '', error: '', board: 'test' }), start: Partial<Board> = {}) {
  const got: string[] = [];
  const b: Board = { state: 'on', fault: '', m: 1.5, k: 40, d: 0.2, ...start };
  let polls = 0;
  const server = createServer((req, res) => {
    const json = (o: object, code = 200) => {
      res.writeHead(code, { 'Content-Type': 'application/json' });
      res.end(JSON.stringify(o));
    };
    if (req.headers['x-spring'] !== '1') return json({ error: 'not allowed' }, 403);
    if (req.method === 'GET' && req.url === '/state') {
      polls++;
      return json(status(b));
    }
    let body = '';
    req.on('data', (d) => (body += d));
    req.on('end', () => {
      got.push(body);
      const v = /^([MKD]) (\S+)$/.exec(body);
      if (v) b[v[1].toLowerCase() as 'm' | 'k' | 'd'] = Number(v[2]);
      if (body === 'A') (b.state = 'on'), (b.fault = '');
      json({});
    });
  });
  return new Promise<{ url: string; got: string[]; polls: () => number; server: Server; board: Board }>((ok) =>
    server.listen(0, '127.0.0.1', () => ok({ url: `http://127.0.0.1:${(server.address() as AddressInfo).port}`, got, polls: () => polls, server, board: b })),
  );
}

const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));
const until = async (ok: () => boolean) => {
  for (let i = 0; i < 400 && !ok(); i++) await sleep(5);
  expect(ok()).toBe(true);
};

describe('trigger motor: link to its control program', () => {
  const closers: (() => void)[] = [];
  afterEach(() => {
    while (closers.length) closers.pop()!();
  });
  const open = (url: string, log: string[] = []) => {
    const link: HapticsLink = hapticsLink({ ...CFG, url }, (s) => log.push(s));
    closers.push(() => link.stop());
    return link;
  };

  it('tightens the motor as the claw squeezes, and only speaks when the torque changes', async () => {
    const spring = await fakeSpring();
    closers.push(() => spring.server.close());
    const log: string[] = [];
    const link = open(spring.url, log);
    link.set(0);
    await until(() => spring.got.includes('M 0.50'));
    link.set(1);
    await until(() => spring.got.includes('M 2.00'));
    const n = spring.got.length;
    for (let i = 0; i < 20; i++) {
      link.set(1);
      await sleep(5);
    }
    expect(spring.got.length, 'nothing new to say while the squeeze is steady').toBe(n);
    expect(spring.got.every((c) => /^M \d\.\d\d$/.test(c)), 'a started, well-set motor only ever hears a new maximum torque').toBe(true);
    expect(log.join('\n')).toMatch(/trigger motor/i);
  });

  it('with smoothing on, still arrives at exactly the maximum and exactly the free level', async () => {
    const spring = await fakeSpring();
    closers.push(() => spring.server.close());
    const link: HapticsLink = hapticsLink({ ...CFG, url: spring.url, smoothing: 0.03 }, () => {});
    closers.push(() => link.stop());
    let squeeze = 1;
    const keep = setInterval(() => link.set(squeeze), 4);
    closers.push(() => clearInterval(keep));
    await until(() => spring.got[spring.got.length - 1] === 'M 2.00');
    expect(spring.got.length, 'it ramps up rather than jumping').toBeGreaterThan(2);
    squeeze = 0;
    await until(() => spring.got[spring.got.length - 1] === 'M 0.50');
  });

  it('goes back to the free level when told to rest, then leaves the control program alone', async () => {
    const spring = await fakeSpring();
    closers.push(() => spring.server.close());
    const link = open(spring.url);
    link.set(1);
    await until(() => spring.got.includes('M 2.00'));
    link.rest();
    await until(() => spring.got[spring.got.length - 1] === 'M 0.50');
    await sleep(30);
    const polls = spring.polls();
    await sleep(60);
    expect(spring.polls(), 'no more status requests while resting').toBe(polls);
  });

  it('sets the torque again if the board forgot it (it restarts with its own default)', async () => {
    let forget = false;
    const spring = await fakeSpring((b) => ({ live: true, ...b, m: forget ? 1.5 : b.m, problem: '', error: '', board: 'test' }));
    closers.push(() => spring.server.close());
    const link = open(spring.url);
    link.set(1);
    await until(() => spring.got.includes('M 2.00'));
    const n = spring.got.length;
    forget = true;
    const keep = setInterval(() => link.set(1), 5);
    closers.push(() => clearInterval(keep));
    await until(() => spring.got.length > n);
    expect(spring.got[spring.got.length - 1]).toBe('M 2.00');
  });

  it('keeps the spring firm and well damped: sets stiffness and damping once if the board has other values', async () => {
    const spring = await fakeSpring(undefined, { k: 20, d: 0.03 });
    closers.push(() => spring.server.close());
    const link = open(spring.url);
    const keep = setInterval(() => link.set(0), 5);
    closers.push(() => clearInterval(keep));
    await until(() => spring.got.includes('K 40') && spring.got.includes('D 0.2'));
    await sleep(900); // two more status reads
    expect(spring.got.filter((c) => c.startsWith('K ')).length, 'not repeated once the board has it').toBe(1);
    expect(spring.got.filter((c) => c.startsWith('D ')).length).toBe(1);
  });

  it('starts a stopped spring by itself, but only with the torque at the empty-claw level', async () => {
    const spring = await fakeSpring(undefined, { state: 'off', fault: 'shaking: lower the stiffness', m: 2.0 });
    closers.push(() => spring.server.close());
    const link = open(spring.url);
    let squeeze = 1;
    const keep = setInterval(() => link.set(squeeze), 5);
    closers.push(() => clearInterval(keep));
    await sleep(900);
    expect(spring.got.includes('A'), 'never while the claw is squeezing').toBe(false);
    squeeze = 0;
    await until(() => spring.got.includes('A'));
    expect(spring.board.m, 'torque was at the empty-claw level when it started').toBe(0.5);
    await sleep(900);
    expect(spring.got.filter((c) => c === 'A').length, 'once').toBe(1);
  });

  it('leaves starting to the person when told to', async () => {
    const spring = await fakeSpring(undefined, { state: 'off' });
    closers.push(() => spring.server.close());
    const link: HapticsLink = hapticsLink({ ...CFG, url: spring.url, autoStart: false }, () => {});
    closers.push(() => link.stop());
    const keep = setInterval(() => link.set(0), 5);
    closers.push(() => clearInterval(keep));
    await sleep(1000);
    expect(spring.got.includes('A')).toBe(false);
  });

  it('says nothing to a program on that address that is not the motor’s', async () => {
    const other = await fakeSpring(() => ({ hello: 'world' }));
    closers.push(() => other.server.close());
    const link = open(other.url);
    for (let i = 0; i < 20; i++) {
      link.set(1);
      await sleep(5);
    }
    expect(other.polls()).toBeGreaterThan(0);
    expect(other.got).toEqual([]);
  });

  it('carries on quietly when the control program is not running, and finds it once it starts', async () => {
    const spring = await fakeSpring();
    const { port } = spring.server.address() as AddressInfo;
    await new Promise((r) => spring.server.close(r));
    const log: string[] = [];
    const link = open(spring.url, log);
    for (let i = 0; i < 30; i++) {
      link.set(1);
      await sleep(5);
    }
    expect(log.filter((l) => /not running|not found/i.test(l)).length, 'said once, not every try').toBe(1);
    const again = createServer((req, res) => {
      if (req.method === 'POST') again.emit('cmd');
      res.writeHead(200, { 'Content-Type': 'application/json' });
      res.end(JSON.stringify({ live: true, state: 'off', m: 1.5, problem: '', error: '', board: 'test' }));
    });
    closers.push(() => again.close());
    let cmds = 0;
    again.on('cmd', () => cmds++);
    await new Promise<void>((r) => again.listen(port, '127.0.0.1', r));
    const keep = setInterval(() => link.set(1), 5);
    closers.push(() => clearInterval(keep));
    await until(() => cmds > 0);
  });
});
