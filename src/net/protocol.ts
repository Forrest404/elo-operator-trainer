/**
 * Messages between the headset and the Mac when the physics runs on the Mac (`npm run mac`).
 * Plain JSON over a WebSocket. The headset sends what the operator wants; the Mac sends back
 * what the world actually did.
 *
 * `epoch` counts world resets: snapshots from before the latest reset are dropped.
 */
import type { RobotCommand } from '../app/Controls';
import type { JointState } from '../robot/Robot';
import type { Side } from '../robot/ArmIK';

export const SIM_PATH = '/sim';
/** The Mac stops the robot if the headset is quiet this long (s). */
export const INPUT_TIMEOUT = 0.2;
/** The headset says the Mac is gone after this long without a snapshot (ms). */
export const LOST_AFTER_MS = 500;

/** [x, y, z, qx, qy, qz, qw] */
export type Pose = number[];

export type ClientMsg =
  | {
      t: 'input';
      /** headset clock (ms), echoed back to measure the round trip */
      ts: number;
      pan: number;
      tilt: number;
      hip: number;
      /** hand targets in the carriage frame, null = no target */
      wrist: Record<Side, Pose | null>;
      grip: Record<Side, number>;
      cmd: RobotCommand;
    }
  | { t: 'reset'; epoch: number };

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
  joints: JointState;
  /** jaw openings: L-A, L-B, R-A, R-B (m) */
  fingers: number[];
  wheel: number;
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

export type ServerMsg = StateMsg | { t: 'hello'; epoch: number; props: string[]; parts: string[] } | { t: 'busy' };
