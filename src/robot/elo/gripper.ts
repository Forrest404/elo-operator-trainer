import { HAPTICS } from '../../config';
import { ELO, joint, type Side, type V3 } from './model';

/**
 * The gripper: one servo turns a cam, and a rod from the cam to each finger swings the two fingers
 * against each other. Each finger carries its pad on a second pivot that keeps the pad square, so
 * the two gripping faces stay parallel. This is the geometry of that linkage, from the CAD: what
 * the fingers and the opening are for a cam angle, and back.
 *
 * Angles are joint angles (rad, zero in the CAD pose); the opening is the distance between the two
 * gripping faces (m).
 */

type Jaw = 'u' | 'l';
type P2 = [number, number];

/**
 * A four-bar linkage drawn in one pose: the crank turns about A and carries pin B, the follower
 * turns about D and carries pin C, and a rod of fixed length joins B to C. Returns how far the
 * follower has turned for a crank angle (same sense), or NaN where the rod cannot reach.
 * (The same sums as tools/cad/lib/linkage.mjs, which fitted the curve the physics uses.)
 */
function fourBar({ A, B, C, D }: Record<'A' | 'B' | 'C' | 'D', P2>) {
  const rod = Math.hypot(C[0] - B[0], C[1] - B[1]);
  const r = Math.hypot(C[0] - D[0], C[1] - D[1]);
  const start = Math.atan2(C[1] - D[1], C[0] - D[0]);
  const side = Math.sign((B[0] - D[0]) * (C[1] - D[1]) - (B[1] - D[1]) * (C[0] - D[0])) || 1;
  return (angle: number) => {
    const c = Math.cos(angle), s = Math.sin(angle);
    const bx = A[0] + c * (B[0] - A[0]) - s * (B[1] - A[1]);
    const by = A[1] + s * (B[0] - A[0]) + c * (B[1] - A[1]);
    const dx = bx - D[0], dy = by - D[1];
    const d = Math.hypot(dx, dy);
    if (d > rod + r || d < Math.abs(rod - r) || d === 0) return NaN;
    const along = (r * r - rod * rod + d * d) / (2 * d);
    const off = Math.sqrt(Math.max(0, r * r - along * along));
    const cx = (along * dx - side * off * dy) / d;
    const cy = (along * dy + side * off * dx) / d;
    let turned = Math.atan2(cy, cx) - start;
    while (turned > Math.PI) turned -= 2 * Math.PI;
    while (turned < -Math.PI) turned += 2 * Math.PI;
    return turned;
  };
}

const sub = (a: V3, b: V3): V3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const dot = (a: V3, b: V3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

export class GripperGeometry {
  /** the cam angle with the fingers as far apart as they go, and with the pads met */
  readonly open: number;
  readonly closed: number;
  /** the widest opening (m) */
  readonly widest: number;
  private readonly follow: Record<Jaw, (cam: number) => number>;
  /** each finger's pad pivot from its own pivot: along the way the gripper points, and across the opening */
  private readonly arm: Record<Jaw, P2>;
  private readonly cad: number;

  constructor(readonly side: Side) {
    const a = ELO.arms[side];
    const range = joint(a.grip).range;
    if (!range) throw new Error(`${a.grip} has no range`);
    [this.open, this.closed] = a.closing > 0 ? range : [range[1], range[0]];
    this.cad = a.opening.cad;
    this.follow = { u: fourBar(a.linkage.u), l: fourBar(a.linkage.l) };
    const arm = (k: Jaw): P2 => {
      const r = sub(joint(`${side}_pad_${k}`).pos, joint(`${side}_rod_${k}`).pos);
      return [dot(r, a.approach), dot(r, a.open)];
    };
    this.arm = { u: arm('u'), l: arm('l') };
    this.widest = this.gap(this.open);
  }

  /** How far a finger has swung (rad) with the cam at this angle. */
  finger(k: Jaw, cam: number): number {
    return this.follow[k](cam);
  }

  /** How far a finger's pad has moved across the opening (m) when the finger has swung by t: the pad keeps its attitude. */
  private across(k: Jaw, t: number) {
    const [x, y] = this.arm[k];
    return Math.sin(t) * x + Math.cos(t) * y - y;
  }

  /** The opening (m) with the fingers swung by these angles. */
  gapOfFingers(u: number, l: number): number {
    return this.cad + this.across('u', u) - this.across('l', l);
  }

  /** The opening (m) with the cam at this angle. */
  gap(cam: number): number {
    return this.gapOfFingers(this.finger('u', cam), this.finger('l', cam));
  }

  /** The cam angle for an opening (m); openings wider than it goes, or less than shut, give the ends. */
  camForGap(gap: number): number {
    let wide = this.open;
    let narrow = this.closed;
    if (gap >= this.gap(wide)) return wide;
    if (gap <= this.gap(narrow)) return narrow;
    for (let i = 0; i < 50; i++) {
      const mid = (wide + narrow) / 2;
      if (this.gap(mid) > gap) wide = mid;
      else narrow = mid;
    }
    return (wide + narrow) / 2;
  }

  /** The cam angle the trigger asks for: 0 = wide open, 1 = pads together, evenly in between by opening. */
  camFor(trigger: number): number {
    return this.camForGap(this.widest * (1 - Math.max(0, Math.min(1, trigger))));
  }

  /** The force (N) the pads press with when the motor turns the cam with this torque (N·m), at this cam angle. */
  forceAt(cam: number, torque: number): number {
    const h = 1e-4;
    const perRad = Math.abs(this.gap(cam + h) - this.gap(cam - h)) / (2 * h);
    return torque / perRad;
  }
}

export const GRIPPERS: Record<Side, GripperGeometry> = { L: new GripperGeometry('L'), R: new GripperGeometry('R') };

/** Opening (m) a squeeze takes to go from nothing to full, at least: on a very thin thing it would otherwise jump straight to full. */
const LEAST_SQUEEZE_ROOM = 0.006;

/**
 * How far into a grip a claw is, 0..1 (for the trigger motor), from its opening now and the
 * opening the trigger is asking for. 0 while the fingers are where the trigger wants them (open,
 * moving, or shut on nothing). Once something holds them apart, it is how far the trigger has gone
 * on from that first touch towards a full press: 1 at a full press whatever the size of the thing.
 */
export function squeezeOf(gapNow: number, gapWanted: number): number {
  const touch = 2 * HAPTICS.touch; // each finger held back by HAPTICS.touch
  const over = gapNow - gapWanted - touch;
  if (over <= 0) return 0;
  const room = Math.max(gapNow - touch, LEAST_SQUEEZE_ROOM);
  return Math.min(1, over / room);
}
