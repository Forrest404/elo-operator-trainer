import { describe, it, expect, beforeAll, afterEach } from 'vitest';
import * as THREE from 'three';
import { writeFileSync } from 'node:fs';
import { loadGlb } from './helpers/assets';
import { readSceneMeta } from '../src/physics/sceneMeta';
import { buildWorldXml } from '../src/physics/mujoco/buildWorldXml';
import { MjWorld } from '../src/physics/mujoco/MjWorld';
import { mjProps } from '../src/physics/mujoco/mjProps';
import { mjParts } from '../src/physics/mujoco/mjParts';
import { MjRobot } from '../src/robot/MjRobot';
import { geomName } from './helpers/eloWorld';
import { Operator, SHOULDER, handlePath, stationFor } from './helpers/operator';
import { BASE_RADIUS } from '../src/robot/elo/reach';

/**
 * The robot itself opens and shuts every door and drawer in the kitchen: it grips the handle in
 * its claw, backs away along the path the handle takes, comes back in, and lets go. Nothing is
 * moved for it.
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

const deg = (r: number) => (r * 180) / Math.PI;
const BODY_PARTS = new Set(['base', 'column', 'torso', 'head', 'L', 'R'] as const);
/** how far back from where it works the robot starts (m) */
const BACK = 0.3;
/** how fast the handle is drawn along its path at the most (m/s) */
const PULL = 0.12;

interface Outcome {
  name: string;
  /** what went wrong, if anything */
  fault: string | null;
  note: string;
}

async function openAndShut(name: string): Promise<Outcome> {
  const scene = kitchen.clone(true);
  const meta = readSceneMeta(scene);
  // where to stand is worked out from the kitchen alone, before there is a robot in it
  const probe = await MjWorld.create(buildWorldXml(meta));
  const probed = mjParts(probe, meta).find((p) => p.name === name)!;
  const st = stationFor(meta, probed);
  const probeOut = probed.outward(new THREE.Vector3());
  probe.dispose();

  const robot = new MjRobot(robotModel.clone(true));
  // it starts a step back from where it will work, hands at rest
  const back = probeOut.clone().multiplyScalar(BACK);
  const w = await MjWorld.create(buildWorldXml(meta, robot.buildXml(new THREE.Vector3(st.x + back.x, 0, st.z + back.z), st.yaw)));
  worlds.push(w);
  robot.attach(w);
  // the lift takes ten seconds over its travel: it starts at the height it will work at
  robot.setBodyPose({ lift: st.posture.lift, lean: 0, pan: 0, tilt: 0 });
  mjProps(w, meta, scene, new THREE.Group());
  const part = mjParts(w, meta).find((p) => p.name === name)!;
  const op = new Operator(w, robot);
  const path = handlePath(w, part);
  const out = part.outward(new THREE.Vector3());
  const right = new THREE.Vector3(Math.cos(st.yaw), 0, -Math.sin(st.yaw));
  const h0 = path(0);
  const far = part.joint === 'hinge' ? Math.min(part.range[1], (70 * Math.PI) / 180) : part.range[1] * 0.85;
  const length = part.joint === 'hinge' ? far * Math.hypot(h0.x - part.closed.pos.x, h0.z - part.closed.pos.z) : far;
  const note = () => `${st.side} arm, ${st.claw}, lift ${st.posture.lift.toFixed(2)}, lean ${deg(st.posture.lean).toFixed(0)}, claw ${st.posture.ahead.toFixed(2)} +- ${st.posture.play.toFixed(2)} ahead; got to ${part.joint === 'hinge' ? deg(part.q).toFixed(0) + ' deg' : part.q.toFixed(2) + ' m'}`;
  const fail = (fault: string): Outcome => ({ name, fault, note: note() });
  const trace: string[] = [];
  const see = (what: string) => {
    if (!process.env.TRACE) return;
    const b = robot.base.translation();
    const touching = [...BODY_PARTS].filter((g) => robot.depth(new Set([g])) > 0).join('');
    const r = robot.base.rotation();
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w));
    if (process.env.CONTACTS) {
      const names = w.contacts().map((c, i) => `${geomName(w, c.geom1)}~${geomName(w, c.geom2)}(${w.contactNormalForce(i).toFixed(0)}N)`).filter((n) => !/wheel|roller|floor/i.test(n));
      what += ` contacts ${[...new Set(names)].join(' ')}`;
    }
    what += ` yaw ${deg(robot.yaw).toFixed(1)} tilt ${deg(Math.acos(Math.min(1, up.y))).toFixed(1)} toward ${up.x.toFixed(2)},${up.z.toFixed(2)} sticks ${op.cmd.forward.toFixed(2)} ${op.cmd.strafe.toFixed(2)} ${op.cmd.turn.toFixed(2)} lift ${robot.state.lift.toFixed(3)} base y ${b.y.toFixed(3)}`;
    trace.push(`${name} ${op.time.toFixed(2)} ${what}: q ${part.q.toFixed(3)} claw-handle ${robot.tcp(st.side).sub(part.handleWorld()).toArray().map((v) => v.toFixed(3))} claw-target ${op.hand[st.side] ? robot.tcp(st.side).distanceTo(op.hand[st.side]!.point).toFixed(3) : '-'} opening ${robot.opening(st.side).toFixed(4)} base ${b.x.toFixed(3)},${b.z.toFixed(3)} want ${op.stand ? op.stand.x.toFixed(3) + ',' + op.stand.z.toFixed(3) : '-'} touching [${touching}] blocked ${JSON.stringify(robot.blocked)}`);
    writeFileSync(process.env.TRACE, trace.join('\n') + '\n', { flag: 'a' });
    trace.length = 0;
  };

  op.stand = { x: st.x + back.x, z: st.z + back.z, yaw: st.yaw };
  op.tuck('L');
  op.tuck('R');
  op.run(1.0);
  if (robot.depth(BODY_PARTS) > 0.002) return fail('the robot does not fit a step back from where it works');
  if (!op.posture(st.posture)) return fail(`the lift or the lean did not get where it was sent (lift ${robot.state.lift.toFixed(3)}, lean ${deg(robot.state.lean).toFixed(1)})`);
  // the claw up in front of it at the handle's height, then drive in
  const ready = (x: number, z: number) => new THREE.Vector3(x, h0.y, z).addScaledVector(out, -(BASE_RADIUS + st.posture.ahead) + 0.1).addScaledVector(right, st.side === 'R' ? SHOULDER : -SHOULDER);
  if (!op.clawTo(st.side, ready(st.x + back.x, st.z + back.z), st.claw, 2.0, 0.02)) return fail(`the claw did not get up to the handle's height (${robot.tcp(st.side).distanceTo(op.hand[st.side]!.point).toFixed(3)} m short)`);
  op.stand = { x: st.x, z: st.z, yaw: st.yaw };
  const b = () => robot.base.translation();
  const pre = h0.clone().addScaledVector(out, 0.1);
  for (let i = 0; i < 8; i++) {
    op.until(() => {
      op.hand[st.side]!.point.copy(ready(b().x, b().z));
      return Math.hypot(b().x - st.x, b().z - st.z) < 0.01;
    }, 0.5);
    see(`driving in, sticks ${op.cmd.forward.toFixed(2)} ${op.cmd.strafe.toFixed(2)} ${op.cmd.turn.toFixed(2)} speed ${robot.speed.toFixed(3)}`);
  }
  see('driven in');
  if (Math.hypot(b().x - st.x, b().z - st.z) > 0.03) return fail(`the robot could not get to where it works (${Math.hypot(b().x - st.x, b().z - st.z).toFixed(2)} m short)`);
  if (robot.depth(BODY_PARTS) > 0.002) return fail('the robot does not fit where it has to stand');

  // in front of the handle with the claw open, then onto it, then squeeze
  if (!op.clawTo(st.side, pre, st.claw, 0.6, 0.02)) return fail(`the claw did not get in front of the handle (${robot.tcp(st.side).distanceTo(pre).toFixed(3)} m short)`);
  // the bar in the middle of the pads: pushed further on, a pad meets the door as the door turns in the grip
  const grip = (q: number) => path(q);
  if (!op.clawTo(st.side, grip(0), st.claw, 0.8)) return fail(`the claw did not get onto the handle (${robot.tcp(st.side).distanceTo(h0).toFixed(3)} m away)`);
  see('on the handle');
  op.grip(st.side, 1);
  op.run(0.8);
  see('squeezed');

  // draw the handle along its path, the base keeping its place behind the claw
  const hand = op.hand[st.side]!;
  const lead = new THREE.Vector3(st.x - h0.x, 0, st.z - h0.z);
  const follow = (q: number) => {
    hand.point.copy(grip(q));
    const p = path(q);
    op.stand = { x: p.x + lead.x, z: p.z + lead.z, yaw: st.yaw };
  };
  // gently away and gently to a stop: with the lift up the robot is tall, and a jerk rocks it
  const ease = (k: number) => k * k * (3 - 2 * k);
  for (let i = 0; i < 8; i++) {
    op.run((1.5 * length) / PULL / 8, (k) => follow(far * ease((i + k) / 8)));
    see(`pulled ${i + 1}/8`);
  }
  op.run(0.5);
  const opened = part.q;
  if (!op.upright) return fail('the robot tipped over');
  if (opened < far * 0.85) return fail('it did not open far enough');
  if (robot.tcp(st.side).distanceTo(part.handleWorld()) > 0.04) return fail('the handle slipped out of the claw');

  // back in, let go, and stand clear
  op.run((1.5 * length) / PULL, (k) => follow(far * ease(1 - k)));
  see('back in');
  op.run(0.4);
  see('settled');
  op.grip(st.side, 0);
  op.run(0.5);
  see('let go');
  // back the robot away with the claw held where it is in front of it: drawing the claw in towards
  // the body instead takes it to the near edge of its reach, where the elbow swings out to the side
  op.holdAt(st.side, op.clawInRobot(st.side), robot.wristInCarriage(st.side).quat);
  op.driveAlong([{ x: st.x + out.x * 0.1, z: st.z + out.z * 0.1 }], st.yaw, 0.1);
  see('backed away');
  op.run(1.0);
  see('end');
  if (!op.upright) return fail('the robot tipped over');
  if (part.q > (part.joint === 'hinge' ? 0.02 : 0.004)) return fail('it did not shut');
  return { name, fault: null, note: `${note()}; opened to ${part.joint === 'hinge' ? deg(opened).toFixed(0) + ' deg' : opened.toFixed(2) + ' m'}` };
}

describe('the robot opens the kitchen', () => {
  it('grips each handle, opens the door or drawer most of the way, and shuts it again until it catches', async () => {
    const meta = readSceneMeta(kitchen.clone(true));
    const only = process.env.ONLY?.split(',');
    const names = meta.parts.map((p) => p.name).filter((n) => !only || only.some((o) => n.includes(o)));
    const outcomes: Outcome[] = [];
    for (const n of names) outcomes.push(await openAndShut(n));
    if (process.env.REPORT) writeFileSync(process.env.REPORT, outcomes.map((o) => `${o.fault ? 'FAIL' : 'ok  '} ${o.name}: ${o.fault ?? ''} [${o.note}]`).join('\n'));
    expect(outcomes.filter((o) => o.fault).map((o) => `${o.name}: ${o.fault} [${o.note}]`)).toEqual([]);
    if (!only) expect(outcomes.length).toBe(27);
  }, 600_000);
});
