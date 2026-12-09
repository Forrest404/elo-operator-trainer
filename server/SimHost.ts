import * as THREE from 'three';
import { MUJOCO } from '../src/config';
import { zeroCommand, type RobotCommand } from '../src/app/Controls';
import { FixedStepper } from '../src/physics/FixedStepper';
import { resetProp, type Prop } from '../src/physics/props';
import { readSceneMeta } from '../src/physics/sceneMeta';
import { buildWorldXml } from '../src/physics/mujoco/buildWorldXml';
import { MjWorld } from '../src/physics/mujoco/MjWorld';
import { mjProps } from '../src/physics/mujoco/mjProps';
import { MjImpactMonitor } from '../src/physics/mujoco/MjImpacts';
import { closeParts, mjParts, type MjPart } from '../src/physics/mujoco/mjParts';
import { MjRobot } from '../src/robot/MjRobot';
import { INPUT_TIMEOUT, usable, type ServerMsg, type SimEvent, type StateMsg } from '../src/net/protocol';
import { ROBOT_ID, SIDES, type Side } from '../src/robot/elo/model';

const ARMS_ONLY: ReadonlySet<Side> = new Set(SIDES);

/** The whole simulation, on the Mac: MuJoCo world, robot motors and impact detection. */
export class SimHost {
  private stepper = new FixedStepper(MUJOCO.hz, MUJOCO.maxSubsteps);
  private cmd: RobotCommand = zeroCommand();
  private events: SimEvent[] = [];
  private epoch = 0;
  private time = 0;
  private quiet = 0;
  private echo = 0;

  private constructor(
    private w: MjWorld,
    readonly robot: MjRobot,
    readonly props: Prop[],
    readonly parts: MjPart[],
    readonly impacts: MjImpactMonitor,
  ) {
    impacts.onBump = (speed) => this.events.push({ e: 'bump', speed });
    robot.onArmPaused = (side, why) => this.events.push({ e: 'paused', side, why });
    robot.onArmResumed = (side) => this.events.push({ e: 'resumed', side });
  }

  /** `kitchen` and `robotModel` are loaded GLB scenes; they are taken over by the simulation. */
  static async create(kitchen: THREE.Object3D, robotModel: THREE.Object3D) {
    const meta = readSceneMeta(kitchen);
    const robot = new MjRobot(robotModel);
    const w = await MjWorld.create(buildWorldXml(meta, robot.buildXml(meta.spawn)));
    robot.attach(w);
    const props = mjProps(w, meta, kitchen, new THREE.Group());
    return new SimHost(w, robot, props, mjParts(w, meta), new MjImpactMonitor(w, props, robot.colliderHandles()));
  }

  hello(): ServerMsg {
    return { t: 'hello', epoch: this.epoch, robot: ROBOT_ID, props: this.props.map((p) => p.name), parts: this.parts.map((p) => p.name) };
  }

  /**
   * Take in what a headset sent. False if it cannot be used, and then nothing changes: a damaged
   * message, or one from a page that draws a different robot (its joints would mean other things).
   */
  handle(m: unknown): boolean {
    if (!usable(m, ROBOT_ID)) return false;
    if (m.t === 'reset') {
      this.epoch = m.epoch;
      this.props.forEach(resetProp);
      closeParts(this.parts);
      this.robot.reset();
      this.w.forward();
      this.cmd = zeroCommand();
      this.events.length = 0;
      return true;
    }
    this.quiet = 0;
    this.echo = m.ts;
    this.cmd = m.cmd;
    const T = this.robot.targets;
    T.pan = m.pan;
    T.tilt = m.tilt;
    T.lean = m.lean;
    for (const s of SIDES) {
      const p = m.wrist[s];
      T.wristPos[s] = p ? (T.wristPos[s] ?? new THREE.Vector3()).set(p[0], p[1], p[2]) : null;
      T.wristQuat[s] = p ? (T.wristQuat[s] ?? new THREE.Quaternion()).set(p[3], p[4], p[5], p[6]) : null;
    }
    this.robot.grip = { ...m.grip };
    return true;
  }

  /** The headset is gone or quiet: stop driving and hold the arms. The claws keep their grip. */
  hold() {
    this.cmd = { ...zeroCommand(), gripL: this.cmd.gripL, gripR: this.cmd.gripR };
    this.robot.targets.wristPos = { L: null, R: null };
  }

  /** Advance the simulation by `dt` seconds of wall time. */
  advance(dt: number) {
    this.quiet += dt;
    if (this.quiet > INPUT_TIMEOUT) this.hold();
    this.stepper.advance(dt, (h) => {
      this.robot.preStep(this.cmd, h);
      this.impacts.sample(this.robot.speed, h);
      this.w.step();
      this.impacts.drain();
      this.robot.postStep();
      this.time += h;
    });
  }

  /** Simulated time so far (s). */
  get simTime() {
    return this.time;
  }

  /** What the world looks like now; events are handed over exactly once. */
  snapshot(): StateMsg {
    const r = this.robot;
    const p = r.base.translation();
    const q = r.base.rotation();
    const v = r.base.linvel();
    const a = r.base.angvel();
    const props: number[] = [];
    for (const prop of this.props) {
      const t = prop.body.translation();
      const o = prop.body.rotation();
      const l = prop.body.linvel();
      props.push(t.x, t.y, t.z, o.x, o.y, o.z, o.w, l.x, l.y, l.z, prop.broken ? 1 : 0);
    }
    return {
      t: 'state',
      epoch: this.epoch,
      time: this.time,
      echo: this.echo,
      q: [...r.q],
      base: [p.x, p.y, p.z, q.x, q.y, q.z, q.w],
      vel: [v.x, v.y, v.z, a.x, a.y, a.z],
      props,
      parts: this.parts.map((p) => p.q),
      blocked: r.blocked,
      engaged: r.engaged,
      reached: r.reached,
      armTouching: r.depth(ARMS_ONLY) > 0,
      events: this.events.splice(0),
    };
  }

  dispose() {
    this.w.dispose();
  }
}
