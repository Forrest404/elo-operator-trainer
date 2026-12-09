import * as THREE from 'three';
import { readSceneMeta, type Zone } from '../physics/sceneMeta';
import type { Prop } from '../physics/props';
import type { RobotCommand } from '../app/Controls';
import { RemoteRobot } from './RemoteRobot';
import { remoteProps, type RemoteBody } from './RemoteProps';
import { showPart, viewParts, type ViewPart } from '../physics/parts';
import { LOST_AFTER_MS, PROP_STRIDE, type ClientMsg, type Pose, type ServerMsg, type StateMsg } from './protocol';
import { ROBOT_ID, type Side } from '../robot/elo/model';

/** 'mismatch': the Mac has a different kitchen or a different robot loaded than this page, so nothing it sends can be shown */
export type LinkStatus = 'connecting' | 'ok' | 'lost' | 'busy' | 'mismatch';

/**
 * The headset's side of "physics on the Mac": sends the operator's input, receives snapshots and
 * moves the robot and props to match, smoothing over one snapshot interval.
 */
export class RemoteSim {
  readonly robot: RemoteRobot;
  readonly props: Prop[];
  /** doors and drawers, posed from the Mac's joint values */
  readonly parts: ViewPart[];
  readonly zones: Zone[];
  /** round trip headset -> Mac -> headset (ms) */
  rtt = 0;
  onBreak: (p: Prop, speed: number) => void = () => {};
  onBump: (speed: number) => void = () => {};
  private epoch = 0;
  private prev: StateMsg | null = null;
  private next: StateMsg | null = null;
  private arrived = 0;
  private busy = false;
  private mismatch = false;

  constructor(kitchen: THREE.Object3D, robotModel: THREE.Object3D, propRoot: THREE.Object3D, private out: (data: string) => void) {
    const meta = readSceneMeta(kitchen);
    this.props = remoteProps(meta, kitchen, propRoot);
    this.parts = viewParts(meta, propRoot);
    this.zones = meta.zones;
    this.robot = new RemoteRobot(robotModel, meta.spawn);
    this.robot.onReset = () => {
      this.epoch++;
      this.prev = this.next = null;
      this.post({ t: 'reset', robot: ROBOT_ID, epoch: this.epoch });
    };
  }

  /** Nothing is sent to a Mac that has another kitchen or robot: what the operator does here would mean something else there. */
  private post(m: ClientMsg) {
    if (!this.mismatch) this.out(JSON.stringify(m));
  }

  /** Send what the operator wants right now (once per frame). */
  send(cmd: RobotCommand, now: number) {
    const T = this.robot.targets;
    const pose = (s: Side): Pose | null => {
      const p = T.wristPos[s];
      const q = T.wristQuat[s];
      return p && q ? [p.x, p.y, p.z, q.x, q.y, q.z, q.w] : null;
    };
    this.post({ t: 'input', robot: ROBOT_ID, ts: now, pan: T.pan, tilt: T.tilt, lean: T.lean, wrist: { L: pose('L'), R: pose('R') }, grip: this.robot.grip, cmd });
  }

  receive(data: string, now: number) {
    const m = JSON.parse(data) as ServerMsg;
    if (m.t === 'busy') {
      this.busy = true;
      return;
    }
    if (m.t === 'hello') {
      this.busy = false;
      // things are matched to the Mac's by position in these lists: if the lists differ, every pose
      // would land on the wrong thing (bowls in mid air, chairs inside the table), so show none of it
      // (and the robot's joints by their order in its description: a Mac running another robot would bend this one's arms with the wrong numbers)
      const mine = this.props.map((p) => p.name).join();
      this.mismatch = m.robot !== ROBOT_ID || m.props.join() !== mine || (m.parts ?? []).join() !== this.parts.map((p) => p.name).join();
      this.prev = this.next = null;
      if (this.mismatch) return;
      // reset while we were disconnected: tell the Mac now. Otherwise adopt its count.
      if (this.epoch > m.epoch) this.post({ t: 'reset', robot: ROBOT_ID, epoch: this.epoch });
      else this.epoch = m.epoch;
      this.prev = this.next = null;
      return;
    }
    if (this.mismatch || m.epoch !== this.epoch) return;
    this.prev = this.next ?? m;
    this.next = m;
    this.arrived = now;
    if (m.echo > 0) this.rtt = Math.max(0, now - m.echo);
    this.apply(m);
  }

  /** The things that must not be smoothed or skipped: events, flags and broken dishes. */
  private apply(m: StateMsg) {
    for (const s of ['L', 'R'] as const) this.robot.engaged[s] = m.engaged[s];
    for (const e of m.events) {
      if (e.e === 'bump') this.onBump(e.speed);
      else if (e.e === 'paused') this.robot.onArmPaused(e.side, e.why);
      else this.robot.onArmResumed(e.side);
    }
    this.props.forEach((p, i) => {
      if (p.broken || !m.props[i * PROP_STRIDE + 10]) return;
      p.broken = true;
      const o = i * PROP_STRIDE;
      const was = this.prev!.props;
      this.onBreak(p, Math.hypot(was[o + 7], was[o + 8], was[o + 9]));
    });
  }

  /** Move the robot and props for this rendered frame. */
  frame(now: number) {
    const a = this.prev;
    const b = this.next;
    if (!a || !b) return;
    const gap = (b.time - a.time) * 1000;
    const k = gap > 0 ? Math.min(1, Math.max(0, (now - this.arrived) / gap)) : 1;
    this.robot.show(a, b, k);
    this.props.forEach((p, i) => {
      const o = i * PROP_STRIDE;
      const body = p.body as RemoteBody;
      const x = a.props;
      const y = b.props;
      body.p.set(x[o], x[o + 1], x[o + 2]).lerp(_v.set(y[o], y[o + 1], y[o + 2]), k);
      body.q.set(x[o + 3], x[o + 4], x[o + 5], x[o + 6]).slerp(_q.set(y[o + 3], y[o + 4], y[o + 5], y[o + 6]), k);
      body.v.set(y[o + 7], y[o + 8], y[o + 9]);
      p.object.position.copy(body.p);
      p.object.quaternion.copy(body.q);
      p.prev.pos.copy(body.p);
      p.prev.quat.copy(body.q);
    });
    this.parts.forEach((p, i) => {
      const x = a.parts?.[i] ?? 0;
      showPart(p, x + ((b.parts?.[i] ?? 0) - x) * k);
    });
  }

  status(now: number): LinkStatus {
    if (this.mismatch) return 'mismatch';
    if (this.busy) return 'busy';
    if (!this.arrived) return 'connecting';
    return now - this.arrived > LOST_AFTER_MS ? 'lost' : 'ok';
  }
}

const _v = new THREE.Vector3();
const _q = new THREE.Quaternion();
