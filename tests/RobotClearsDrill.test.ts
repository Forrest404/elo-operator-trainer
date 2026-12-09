import { describe, it, expect, beforeAll, afterEach } from 'vitest';
import * as THREE from 'three';
import { writeFileSync } from 'node:fs';
import objects from '../kitchen/objects.json';
import { loadGlb } from './helpers/assets';
import { geomName } from './helpers/eloWorld';
import { readSceneMeta, type SceneMeta, type ShapeDef } from '../src/physics/sceneMeta';
import { buildWorldXml } from '../src/physics/mujoco/buildWorldXml';
import { MjWorld } from '../src/physics/mujoco/MjWorld';
import { mjProps } from '../src/physics/mujoco/mjProps';
import { MjImpactMonitor } from '../src/physics/mujoco/MjImpacts';
import type { Prop, Zone } from '../src/physics/props';
import { MjRobot } from '../src/robot/MjRobot';
import { CleanupTask, inZone, type TaskItem } from '../src/task/CleanupTask';
import { TASK } from '../src/config';
import { BASE_RADIUS, reaches, type Claw } from '../src/robot/elo/reach';
import type { Side } from '../src/robot/elo/model';
import { Operator, SHOULDER, type Posture } from './helpers/operator';
import { BODY } from '../src/config';
import { BODY_RANGE } from '../src/robot/elo/body';
import { FloorMap, blobsOf, boxOf, outlineOf, type Blob, type Outline, type Spot } from './helpers/floor';

/**
 * The robot itself clears the drill: it drives to each piece of trash and each dish, grips it in
 * its claw, carries it across the kitchen and lets it go in the bin, the dish rack or the sink.
 * Nothing is moved for it. At the end the drill's own scoring counts every one as done.
 */
let kitchen: THREE.Group;
let robotModel: THREE.Group;
beforeAll(async () => {
  kitchen = await loadGlb('kitchen.glb');
  robotModel = await loadGlb('robot.glb');
});
const worlds: MjWorld[] = [];
afterEach(() => {
  while (worlds.length) worlds.pop()!.dispose();
});

type How = 'side' | 'top' | 'rim';
const GRIP = objects.props as Record<string, { grip?: How }>;
/** side: round its body, the claw level. top: across it from above. rim: its upright rim pinched from above. */
const CLAW: Record<How, Claw> = { side: 'forward', top: 'down', rim: 'down' };
/** how far back from where it works the robot stops first, to get its claw ready (m) */
const BACK = 0.3;
/** the fingertips reach this far past the point the claw is steered by (m), plus a little */
const TIP = 0.019;
const UP = new THREE.Vector3(0, 1, 0);
const DIRS = [new THREE.Vector3(1, 0, 0), new THREE.Vector3(-1, 0, 0), new THREE.Vector3(0, 0, 1), new THREE.Vector3(0, 0, -1)];
const up = (s: ShapeDef) => (s.kind === 'box' ? s.hy : s.kind === 'cyl' ? s.hh : s.r);
const fmt = (v: THREE.Vector3) => v.toArray().map((n) => n.toFixed(2)).join(',');

/** What an object is like where it lies now: its middle, its bottom and top, and its rim if it has one. */
function shapeOf(meta: SceneMeta, prop: Prop) {
  const def = meta.props.find((p) => p.name === prop.name)!;
  const t = prop.body.translation();
  const r = prop.body.rotation();
  const pos = new THREE.Vector3(t.x, t.y, t.z);
  const quat = new THREE.Quaternion(r.x, r.y, r.z, r.w);
  const all = def.shapes.filter((s) => !/Handle|Neck/.test(s.name)).map((s) => ({ s, c: s.pos.clone().applyQuaternion(quat).add(pos) }));
  const floor = all.filter((a) => /_Bottom$/.test(a.s.name));
  const walls = all.filter((a) => /_w\d+$/.test(a.s.name));
  const mid = (floor.length ? floor : all).reduce((a, b) => a.add(b.c), new THREE.Vector3()).divideScalar((floor.length ? floor : all).length);
  const bottom = Math.min(...all.map((a) => a.c.y - up(a.s)));
  const top = Math.max(...all.map((a) => a.c.y + up(a.s)));
  return {
    mid,
    bottom,
    top,
    rim: walls.length ? walls.reduce((a, b) => a + Math.hypot(b.c.x - mid.x, b.c.z - mid.z), 0) / walls.length : 0,
    rimTop: walls.length ? Math.max(...walls.map((a) => a.c.y + up(a.s))) : 0,
    floorTop: floor.length ? Math.max(...floor.map((a) => a.c.y + up(a.s))) : bottom,
  };
}

interface Plan {
  side: Side;
  /** out from what it works at, towards where the robot stands */
  out: THREE.Vector3;
  yaw: number;
  /** where the claw goes, in the room */
  at: THREE.Vector3;
  stand: Spot;
  back: Spot;
  posture: Posture;
  way: Spot[];
}

/** The robot as it stands, for finding room: its outline all round (all of it; its base and body only), and its parts one by one. */
interface Shape {
  all: Outline;
  body: Outline;
  blobs: Blob[];
}

const reach = new Map<string, Posture[]>();
/**
 * Every way of standing from which the claw, turned this way, reaches each of these heights: the
 * lift, the lean, how far ahead of the front of the base the claw is, and how much nearer or
 * further it could be and still reach (`play`).
 */
function reachFor(heights: number[], claw: Claw): Posture[] {
  const key = `${heights.map((h) => h.toFixed(2))}|${claw}`;
  let out = reach.get(key);
  if (out) return out;
  reach.set(key, (out = []));
  const at = new THREE.Vector3();
  const STEP = 0.02;
  for (const lean of [0, 0.5, 1].map((k) => k * BODY.lean.max)) {
    for (let lift = BODY_RANGE.lift[0]; lift <= BODY_RANGE.lift[1] + 1e-6; lift += 0.05) {
      const ok: boolean[] = [];
      for (let d = STEP; d <= 0.56; d += STEP) ok.push(heights.every((h) => reaches('R', at.set(SHOULDER, h, -(BASE_RADIUS + d)), claw, lift, lean)));
      ok.forEach((good, i) => {
        if (!good) return;
        let play = 0;
        while (ok[i - play - 1] && ok[i + play + 1]) play++;
        out!.push({ lift, lean, ahead: STEP * (i + 1), play: play * STEP });
      });
    }
  }
  return out;
}

/**
 * Where to stand to put a claw at a point in the room: from each of the four sides and with each
 * arm, the place that is quickest to get set at (the lift is slow) with room to spare in the reach;
 * of those the quickest to get to. `point(right, sign)` gives the point for a robot whose right is
 * `right`, using its right (+1) or left (-1) claw. Returns the plan, or why there is none.
 */
function planFor(floor: FloorMap, robot: MjRobot, shape: Shape, claw: Claw, point: (right: THREE.Vector3, sign: number) => THREE.Vector3, extra: number[], sides: readonly Side[] = ['R', 'L']): Plan | string {
  const b = robot.base.translation();
  const lift = robot.state.lift;
  let best: (Plan & { time: number }) | null = null;
  const why = { 'no room to stand': 0, 'out of reach': 0, 'no way there': 0 };
  for (const out of DIRS) {
    const yaw = Math.atan2(out.x, out.z);
    const right = new THREE.Vector3(Math.cos(yaw), 0, -Math.sin(yaw));
    for (const side of sides) {
      const sign = side === 'R' ? 1 : -1;
      const at = point(right, sign);
      const ways = reachFor([at.y, ...extra.map((e) => at.y + e)], claw);
      if (!ways.length) why['out of reach']++;
      // at work the arm that works is out in front; the rest of the robot is as it is now
      const working = shape.blobs.filter((p) => p.part !== side && p.part !== 'held');
      let here: (Omit<Plan, 'way'> & { time: number }) | null = null;
      let tight = 0;
      for (const posture of ways) {
        const time = Math.abs(posture.lift - lift) / 0.03 + (posture.lean > 0 ? 3 : 0) - Math.min(posture.play, 0.06) * 100;
        if (here && time >= here.time) continue;
        const c = at.clone().addScaledVector(out, BASE_RADIUS + posture.ahead).addScaledVector(right, -sign * SHOULDER);
        const s = c.clone().addScaledVector(out, BACK);
        const rise = posture.lift - lift;
        if (floor.fits(c.x, c.z, yaw, working, rise) < 0.005 || [0, 0.5, 1].some((k) => floor.fits(s.x, s.z, yaw, shape.blobs, rise * k) < 0.01)) {
          tight++;
          continue;
        }
        here = { side, out, yaw, at, stand: { x: c.x, z: c.z }, back: { x: s.x, z: s.z }, posture, time };
      }
      if (!here && tight) why['no room to stand']++;
      if (!here || (best && here.time >= best.time)) continue;
      const way = floor.route({ x: b.x, z: b.z }, here.back, shape.all, shape.body);
      if (!way) {
        why['no way there']++;
        continue;
      }
      let len = 0;
      way.reduce((p, q) => ((len += Math.hypot(q.x - p.x, q.z - p.z)), q), { x: b.x, z: b.z });
      if (!best || here.time + len / 0.2 < best.time) best = { ...here, way, time: here.time + len / 0.2 };
    }
  }
  return best ?? Object.entries(why).filter(([, n]) => n).map(([k, n]) => `${k} (${n} of ${DIRS.length * sides.length})`).join(', ');
}

interface Outcome {
  label: string;
  fault: string | null;
  note: string;
}

describe('the robot clears the drill', () => {
  it('picks up every piece of trash and every dish, carries it, and puts it in the bin, the rack or the sink', async () => {
    const scene = kitchen.clone(true);
    const meta = readSceneMeta(scene);
    const floor = new FloorMap(meta);
    const robot = new MjRobot(robotModel.clone(true));
    const w = await MjWorld.create(buildWorldXml(meta, robot.buildXml(meta.spawn)));
    worlds.push(w);
    robot.attach(w);
    const props = mjProps(w, meta, scene, new THREE.Group());
    const op = new Operator(w, robot);
    const broken: string[] = [];
    const mon = new MjImpactMonitor(w, props, robot.colliderHandles());
    mon.onBreak = (p) => broken.push(p.label);
    op.beforeStep = () => mon.sample(robot.speed, w.timestep);
    op.afterStep = () => mon.drain();
    const zone = (name: string) => meta.zones.find((z) => z.name === name)!;
    const posOf = (p: Prop) => new THREE.Vector3().copy(p.body.translation() as THREE.Vector3);
    const speedOf = (p: Prop) => new THREE.Vector3().copy(p.body.linvel() as THREE.Vector3).length();
    const log: string[] = [];
    const say = (s: string) => {
      log.push(`${op.time.toFixed(1)} ${s}`);
      if (process.env.TRACE) writeFileSync(process.env.TRACE, log.join('\n') + '\n');
    };

    /** What the robot and the things in its claws are touching now, the floor under its wheels left out. */
    const touching = (also: number[] = []) => {
      const pairs = new Set<string>();
      for (const c of w.contacts()) {
        if (c.depth < 0) continue;
        const a = geomName(w, c.geom1);
        const b = geomName(w, c.geom2);
        if (!/^r[gw]_/.test(a) && !/^r[gw]_/.test(b) && !also.includes(c.geom1) && !also.includes(c.geom2)) continue;
        if (/^rw_/.test(a) || /^rw_/.test(b)) continue;
        pairs.add(`${a}+${b}`);
      }
      return [...pairs].join(' ') || 'nothing';
    };

    op.tuck('L');
    op.tuck('R');
    op.stand = { x: meta.spawn.x, z: meta.spawn.z, yaw: 0 };
    op.run(1.0);

    /** Go and stand a step back from where the plan works, with the lift and the lean set. */
    const goTo = (plan: Plan, as: Shape) => {
      const from = robot.base.translation();
      const start = `${from.x.toFixed(2)},${from.z.toFixed(2)}`;
      if (!op.driveAlong(plan.way, plan.yaw)) {
        const rooms = plan.way.map((p) => `${p.x.toFixed(2)},${p.z.toFixed(2)} (room ${floor.room(p.x, p.z, as.all).toFixed(2)})`).join(' > ');
        const wide = [...as.all].map((r, k) => (r > 0.3 ? `${(k * 0.05).toFixed(2)}:${r.toFixed(2)}` : '')).filter(Boolean).join(' ');
        return `it did not get to ${plan.back.x.toFixed(2)},${plan.back.z.toFixed(2)} (${op.offStand.toFixed(2)} m off; touching ${touching()}; the way from ${start} was ${rooms}; outline ${wide})`;
      }
      if (!op.posture(plan.posture, 22)) return `the lift or the lean did not get where it was sent (lift ${robot.state.lift.toFixed(2)} for ${plan.posture.lift.toFixed(2)})`;
      return null;
    };
    /** The claw's place in the robot's own frame for a point in the room, once the robot stands where the plan says. */
    const inRobot = (plan: Plan, y: number) => new THREE.Vector3((plan.side === 'R' ? 1 : -1) * SHOULDER, y - robot.state.lift, -(BASE_RADIUS + plan.posture.ahead));
    /** The robot's outline as it stands, with what it holds: all of it, and its base and body without the arms. */
    const shape = (held: number[] = []): Shape => ({ all: outlineOf(w, robot, null, held), body: outlineOf(w, robot, ['base', 'column', 'torso', 'head']), blobs: blobsOf(w, robot, held) });
    /**
     * Where to carry something: the nearest to its own front the robot can hold this claw without
     * leaning, turned this way, at about the height it is at now. In the robot's own frame.
     */
    const carryAt = (claw: Claw, from: THREE.Vector3) => {
      const at = new THREE.Vector3();
      const lift = robot.state.lift;
      for (let a = 0.04; a < 0.5; a += 0.02) {
        for (const dy of [0, -0.05, 0.05, -0.1, 0.1, -0.15, 0.15, -0.2, -0.25, -0.3]) {
          const y = from.y + lift + dy;
          if ([a - 0.01, a + 0.03].every((d) => reaches('R', at.set(SHOULDER, y, -(BASE_RADIUS + d)), claw, lift, 0))) return new THREE.Vector3(from.x, from.y + dy, -(BASE_RADIUS + a + 0.01));
        }
      }
      return from.clone();
    };

    function clear(prop: Prop, where: string): string | null {
      const how = GRIP[prop.label].grip!;
      const claw = CLAW[how];
      const sh = shapeOf(meta, prop);
      const gripAt = (right: THREE.Vector3, sign: number) => {
        if (how === 'side') return new THREE.Vector3(sh.mid.x, (sh.bottom + sh.top) / 2, sh.mid.z);
        if (how === 'top') return new THREE.Vector3(sh.mid.x, Math.max(sh.bottom + TIP, sh.top - 0.02), sh.mid.z);
        return new THREE.Vector3(sh.mid.x, Math.max(sh.rimTop - 0.012, sh.floorTop + TIP), sh.mid.z).addScaledVector(right, sign * sh.rim);
      };
      const over = how === 'side' ? 0.05 : 0.1; // how far it is lifted clear, and (from above) how far over it the claw comes in

      // ---- pick it up
      const empty = shape();
      const pick = planFor(floor, robot, empty, claw, gripAt, [over]);
      if (typeof pick === 'string') return `there is nowhere to stand from which a claw reaches it: ${pick}`;
      const side = pick.side;
      say(`${prop.label}: ${how} grip with the ${side} claw at ${fmt(pick.at)}, standing at ${pick.stand.x.toFixed(2)},${pick.stand.z.toFixed(2)}, lift ${pick.posture.lift.toFixed(2)} lean ${((pick.posture.lean * 180) / Math.PI).toFixed(0)} claw ${pick.posture.ahead.toFixed(2)} ahead`);
      let fault = goTo(pick, empty);
      if (fault) return fault;
      const ready = inRobot(pick, pick.at.y + (how === 'side' ? 0 : over));
      if (!op.reach(side, ready, claw, 1.5, 0.025)) return `the claw did not get ready (${op.clawInRobot(side).distanceTo(ready).toFixed(3)} m short)`;
      if (!op.driveAlong([pick.stand], pick.yaw, 0.15)) return `it could not get up to it (${op.offStand.toFixed(2)} m off; touching ${touching()})`;
      if (!op.clawTo(side, pick.at, claw, how === 'side' ? 0.4 : 0.9)) return `the claw did not get onto it (${robot.tcp(side).distanceTo(pick.at).toFixed(3)} m off)`;
      op.grip(side, 1);
      op.run(0.8);
      if (robot.opening(side) < 0.003) return 'the claw closed on nothing';
      op.clawTo(side, pick.at.clone().addScaledVector(UP, over), claw, 0.8, 0.02);
      const held = () => posOf(prop).distanceTo(robot.tcp(side)) < sh.rim + 0.1;
      if (!held() || posOf(prop).y < sh.mid.y + over * 0.5) return 'it did not come up with the claw';
      // back away, then stand up straight and bring it in close
      op.holdAt(side, op.clawInRobot(side), claw);
      op.driveAlong([pick.back], pick.yaw, 0.15);
      robot.targets.lean = 0;
      op.run(1.0);
      op.reach(side, carryAt(claw, op.clawInRobot(side)), claw, 2.0, 0.03);
      if (!held()) return 'it was dropped on the way out';

      // ---- carry it over and let it go
      const z = zone(where);
      const lowest = Math.min(...prop.geoms!.map((g) => boxOf(w, g)).map((b) => b.mid[1] - b.half[1]));
      const below = robot.tcp(side).y - lowest; // from the claw down to the lowest part of what it holds
      const rimTop = where === 'Bin' ? z.center.y + z.half.y : 0.98; // the bin's rim; the worktop and the rack's sides
      const release = rimTop + 0.05 + below;
      const low = where === 'Sink' ? z.center.y - z.half.y + 0.05 + below : release;
      const dropAt = (right: THREE.Vector3, sign: number) => {
        const p = new THREE.Vector3(z.center.x, release, z.center.z);
        if (where === 'Bin') p.x += 0.04;
        else p.z += 0.04;
        if (where === 'Rack') p.x += prop.label === 'Mug' ? -0.1 : 0.1;
        if (how === 'rim') p.addScaledVector(right, sign * sh.rim); // its middle over the middle of the sink
        return p;
      };
      const laden = shape(prop.geoms);
      const drop = planFor(floor, robot, laden, claw, dropAt, [low - release], [side]);
      if (typeof drop === 'string') return `there is nowhere to stand from which the ${side} claw reaches the ${where.toLowerCase()}: ${drop}`;
      say(`${prop.label}: to the ${where.toLowerCase()} at ${fmt(drop.at)}, standing at ${drop.stand.x.toFixed(2)},${drop.stand.z.toFixed(2)}, lift ${drop.posture.lift.toFixed(2)} lean ${((drop.posture.lean * 180) / Math.PI).toFixed(0)} claw ${drop.posture.ahead.toFixed(2)} ahead`);
      fault = goTo(drop, laden);
      if (fault) return fault;
      if (!held()) return 'it was dropped on the way';
      if (!op.reach(side, inRobot(drop, release), claw, 2.0, 0.03)) return `the claw did not get ready over the ${where.toLowerCase()} (${op.clawInRobot(side).distanceTo(inRobot(drop, release)).toFixed(3)} m short)`;
      if (!op.driveAlong([drop.stand], drop.yaw, 0.15)) return `it could not get up to the ${where.toLowerCase()} (${op.offStand.toFixed(2)} m off; touching ${touching(prop.geoms)})`;
      if (low < release - 0.01) op.moveHold(side, inRobot(drop, low), 1.5, 0.03);
      if (!held()) return `it was dropped before the ${where.toLowerCase()}`;
      op.grip(side, 0);
      op.run(0.7);
      op.moveHold(side, inRobot(drop, release + 0.03), 0.8, 0.04);
      op.driveAlong([drop.back], drop.yaw, 0.15);
      robot.targets.lean = 0;
      op.run(0.5);
      op.stow(side);
      if (!inZone(posOf(prop), z)) return `it ended at ${fmt(posOf(prop))}, not in the ${where.toLowerCase()}`;
      if (speedOf(prop) > TASK.restSpeed) return 'it is still moving';
      return null;
    }

    const only = process.env.ONLY?.split(',');
    const jobs = props
      .filter((p) => p.kind === 'trash' || p.kind === 'dish')
      .filter((p) => !only || only.some((o) => p.label.includes(o)))
      .map((p) => ({ prop: p, where: p.kind === 'trash' ? 'Bin' : GRIP[p.label].grip === 'rim' ? 'Sink' : 'Rack' }));
    const outcomes: Outcome[] = [];
    for (const job of jobs) {
      const fault = clear(job.prop, job.where);
      const at = robot.base.translation();
      say(`${job.prop.label}: ${fault ?? 'done'} [robot at ${at.x.toFixed(2)},${at.z.toFixed(2)}, lift ${robot.state.lift.toFixed(2)}, ${op.upright ? 'upright' : 'TIPPED'}]`);
      outcomes.push({ label: job.prop.label, fault, note: `ended at ${fmt(posOf(job.prop))}` });
      if (fault) {
        // let go of whatever it has and stand clear, so the next one starts clean
        op.grip('L', 0);
        op.grip('R', 0);
        robot.targets.lean = 0;
        op.run(1.0);
        op.stow('L');
        op.stow('R');
      }
    }
    if (process.env.REPORT) writeFileSync(process.env.REPORT, outcomes.map((o) => `${o.fault ? 'FAIL' : 'ok  '} ${o.label}: ${o.fault ?? ''} [${o.note}]`).join('\n') + `\nbroken: ${broken.join(', ') || 'nothing'}; ${op.time.toFixed(0)} s\n`);
    expect(outcomes.filter((o) => o.fault).map((o) => `${o.label}: ${o.fault} [${o.note}]`)).toEqual([]);
    expect(broken).toEqual([]);
    expect(op.upright).toBe(true);

    if (!only) {
      // the drill's own count
      const items = (): TaskItem[] => props.map((p) => ({ name: p.name, label: p.label, kind: p.kind, pos: posOf(p), speed: speedOf(p), broken: broken.includes(p.label) }));
      const task = new CleanupTask(meta.zones as Zone[], items());
      task.start();
      task.update(w.timestep, items());
      expect(task.total).toBe(9);
      expect(task.done).toBe(9);
      expect(task.lost).toBe(0);
    }
  }, 1_200_000);
});
