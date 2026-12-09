/**
 * Messages between the headset and the Mac when the physics runs on the Mac (`npm run mac`).
 * Plain JSON over a WebSocket. The headset sends what the operator wants; the Mac sends back
 * what the world actually did.
 *
 * `epoch` counts world resets: snapshots from before the latest reset are dropped.
 */
import { zeroCommand, type RobotCommand } from '../app/Controls';
import { SIDES, type Side } from '../robot/elo/model';

export const SIM_PATH = '/sim';
/** The Mac stops the robot if the headset is quiet this long (s). */
export const INPUT_TIMEOUT = 0.2;
/** The headset says the Mac is gone after this long without a snapshot (ms). */
export const LOST_AFTER_MS = 500;

/** [x, y, z, qx, qy, qz, qw] */
export type Pose = number[];

/** `robot` names the robot the headset's page draws (ROBOT_ID): the Mac acts only on messages for the robot it simulates. */
export type ClientMsg =
  | {
      t: 'input';
      robot: string;
      /** headset clock (ms), echoed back to measure the round trip */
      ts: number;
      /** where the head is asked to look and how far the hip is asked to lean forward (rad) */
      pan: number;
      tilt: number;
      lean: number;
      /** hand targets in the carriage frame, null = no target */
      wrist: Record<Side, Pose | null>;
      grip: Record<Side, number>;
      cmd: RobotCommand;
    }
  | { t: 'reset'; robot: string; epoch: number };

const num = (x: unknown): x is number => typeof x === 'number' && Number.isFinite(x);
const pose = (p: unknown) => p === null || (Array.isArray(p) && p.length === 7 && p.every(num));
const COMMAND = Object.keys(zeroCommand()) as (keyof RobotCommand)[];

/**
 * Can the Mac act on this message? Only if it comes from a page that draws the robot the Mac
 * simulates, and everything in it is there and is a number. A number that is not one, passed on to
 * a motor, makes the physics drop every motor command: the robot would fold up and stay folded.
 */
export function usable(m: unknown, robot: string): m is ClientMsg {
  const o = m as Record<string, any> | null;
  if (!o || typeof o !== 'object' || o.robot !== robot) return false;
  if (o.t === 'reset') return num(o.epoch);
  if (o.t !== 'input') return false;
  if (!num(o.ts) || !num(o.pan) || !num(o.tilt) || !num(o.lean)) return false;
  if (!o.wrist || !o.grip || !o.cmd) return false;
  return SIDES.every((s) => pose(o.wrist[s]) && num(o.grip[s])) && COMMAND.every((k) => num(o.cmd[k]));
}

export type SimEvent =
  | { e: 'bump'; speed: number }
  | { e: 'paused'; side: Side; why: 'stuck' | 'too far' }
  | { e: 'resumed'; side: Side };

/** Numbers per prop in StateMsg.props: pose (7), linear velocity (3), broken (1). */
export const PROP_STRIDE = 11;

export interface StateMsg {
  t: 'state';
  epoch: number;
  /** simulated time (s) */
  time: number;
  /** the `ts` of the latest input the Mac has used */
  echo: number;
  /** every joint of the robot as measured, in the order of its description (rad or m; a wheel: how far it has turned) */
  q: number[];
  base: Pose;
  /** base linear (0..2) and angular (3..5) velocity, world frame */
  vel: number[];
  props: number[];
  /** door and drawer openings (rad or m), in the order of the hello's `parts` */
  parts: number[];
  blocked: Record<'body' | 'lean' | Side | 'base', boolean>;
  engaged: Record<Side, boolean>;
  reached: Record<Side, boolean>;
  armTouching: boolean;
  events: SimEvent[];
}

/** `robot` names the robot the Mac is simulating (ROBOT_ID): the headset must be drawing the same one. */
export type ServerMsg = StateMsg | { t: 'hello'; epoch: number; robot: string; props: string[]; parts: string[] } | { t: 'busy' };
