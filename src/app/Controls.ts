import type { InputState, ButtonEdges } from '../input/InputState';
import { ROBOT } from '../config';

export type AppState = 'menu' | 'align' | 'run';

/** What the operator is asking the robot to do this frame (normalised -1..1 / 0..1). */
export interface RobotCommand {
  forward: number; // + = drive forward
  strafe: number; // + = drive right
  turn: number; // + = turn left (counter-clockwise from above)
  shaft: number; // + = up, - = down
  gripL: number;
  gripR: number;
}

export const zeroCommand = (): RobotCommand => ({ forward: 0, strafe: 0, turn: 0, shaft: 0, gripL: 0, gripR: 0 });

/** Radial deadzone with rescale so small stick drift never moves the robot. */
export function deadzone(x: number, y: number, dz = ROBOT.base.stickDeadzone): [number, number] {
  const m = Math.hypot(x, y);
  if (m < dz) return [0, 0];
  const s = Math.min(1, (m - dz) / (1 - dz)) / m;
  return [x * s, y * s];
}

/**
 * Control mapping while the simulation runs:
 *  left stick = drive (fwd/back/left/right), right stick X = turn,
 *  A = shaft down, B = shaft up, triggers = grippers.
 */
export function mapControls(s: InputState, out: RobotCommand = zeroCommand()): RobotCommand {
  const [lx, ly] = deadzone(s.left.stickX, s.left.stickY);
  const [rx] = deadzone(s.right.stickX, 0);
  out.forward = -ly; // gamepad Y is -1 when pushed forward
  out.strafe = lx;
  out.turn = -rx;
  out.shaft = (s.right.secondary ? 1 : 0) - (s.right.primary ? 1 : 0);
  out.gripL = s.left.trigger;
  out.gripR = s.right.trigger;
  return out;
}

export interface Transition {
  next: AppState;
  calibrate?: boolean;
  resetWorld?: boolean;
  toggleCamera?: boolean;
}

/**
 * App flow: Menu -> (Start) -> Align -> (A when hands aligned) -> Run.
 * X returns to the menu from anywhere. A only starts the sim on the Align screen;
 * while running, A/B drive the shaft instead.
 */
export function transition(
  state: AppState,
  e: ButtonEdges['pressed'],
  /** autoAlign: no headset, so no hands to line up: the Align step passes as soon as it is aligned */
  ctx: { startClicked: boolean; aligned: boolean; autoAlign?: boolean },
): Transition {
  if (e.x && state !== 'menu') return { next: 'menu' };
  switch (state) {
    case 'menu':
      return ctx.startClicked || e.a ? { next: 'align', resetWorld: true } : { next: 'menu' };
    case 'align':
      return (e.a || ctx.autoAlign) && ctx.aligned ? { next: 'run', calibrate: true } : { next: 'align' };
    case 'run':
      return { next: 'run', toggleCamera: e.y };
  }
}
