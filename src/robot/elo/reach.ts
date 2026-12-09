import * as THREE from 'three';
import { BODY } from '../../config';
import { ARMS } from './kinematics';
import { BODY_RANGE } from './body';
import { ELO, joint, link, BASE_LINK, type Side } from './model';

/**
 * Where the claw can be put, worked out with the arm's own solver. The kitchen is checked against
 * this (tests/KitchenFit.test.ts), so a shelf or handle the robot cannot get to fails a test.
 *
 * Points are in the robot's frame: X right, Y up from the floor, forward along -Z, origin under the
 * centre of the base. The arm's collisions with the robot's own body are not looked at here; the
 * tests that drive the robot in the kitchen do that.
 */
/**
 * Which way the claw points. 'forward': level, its pads closing sideways (it grips an upright bar or
 * the side of a mug). 'flat': level, turned a quarter turn so the pads close up and down (a level
 * bar, such as a drawer handle). 'down': straight down (it picks something up from above).
 */
export type Claw = 'forward' | 'flat' | 'down';

const HIP = joint('hip');
const X = new THREE.Vector3(1, 0, 0);
/** the claw pointing straight down is the CAD pose; pointing ahead is that turned a quarter turn about X */
const CLAW: Record<Claw, THREE.Quaternion> = {
  down: new THREE.Quaternion(),
  forward: new THREE.Quaternion().setFromAxisAngle(X, Math.PI / 2),
  flat: new THREE.Quaternion().setFromAxisAngle(X, Math.PI / 2).multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI / 2)),
};
/** The wrist's turn for a claw pointing this way, in the robot's frame (upright torso). */
export const clawQuat = (claw: Claw) => CLAW[claw].clone();
/** from the wrist to the point between the fingertips, in the wrist's own frame */
const tcpInWrist = (side: Side) => {
  const arm = ELO.arms[side];
  return new THREE.Vector3(...arm.tcp).sub(new THREE.Vector3(...joint(arm.joints[6]).pos));
};

/** how far the base's shell stands out ahead of its centre (m) */
export const BASE_RADIUS = Math.max(...link(BASE_LINK).shapes.map((s) => ('radius' in s ? (s as { radius: number }).radius : 0)), 0.274);

const hip = new THREE.Vector3(...HIP.pos);
const p = new THREE.Vector3();
const q = new THREE.Quaternion();
const lean = new THREE.Quaternion();

/** Can this arm put its claw's centre at `at`, pointing that way, with the lift and lean as given? */
export function reaches(side: Side, at: THREE.Vector3, claw: Claw, lift: number, leanBy: number): boolean {
  const arm = ARMS[side];
  // into the torso's frame: undo the lift, then the lean about the hip (leaning forward is the hip turning the negative way)
  lean.setFromAxisAngle(X, leanBy);
  q.copy(lean).multiply(CLAW[claw]);
  // the wrist, from the claw's centre
  p.copy(tcpInWrist(side)).applyQuaternion(CLAW[claw]).negate().add(at);
  p.y -= lift;
  p.sub(hip).applyQuaternion(lean).add(hip);
  const target = { pos: p, quat: q };
  for (const from of seeds(arm.rest)) if (arm.solve(target, from).ok) return true;
  return false;
}

/** starting postures for the search: at rest, and with the arm raised */
function seeds(rest: number[]): number[][] {
  const s = (d: number[]) => rest.map((v, i) => v + d[i]);
  return [rest, s([-1.6, 0, 0, -0.6, 0, 0, 0])];
}

const LIFTS = Array.from({ length: 7 }, (_, i) => (BODY_RANGE.lift[1] * i) / 6);
const memo = new Map<string, number>();
const at = new THREE.Vector3();

/** the claw's centre this far ahead of the base's centre, in line with the right shoulder: can it be reached with some lift? */
function reachable(height: number, ahead: number, claw: Claw, leanBy: number) {
  at.set(0.19, height, -ahead);
  return LIFTS.some((lift) => reaches('R', at, claw, lift, leanBy));
}

/**
 * How far ahead of the front of the base (m) the right claw's centre gets at this height, using
 * whatever lift suits, upright or leaning as far as the operator can. Negative: it cannot be put at
 * this height at all.
 */
export function reachPastBase(height: number, claw: Claw, leaning = false): number {
  const key = `${Math.round(height * 200)}|${claw}|${leaning}`;
  const known = memo.get(key);
  if (known !== undefined) return known;
  const leanBy = leaning ? BODY.lean.max : 0;
  let far = -1;
  const near = [0.5, 0.4, 0.6, 0.3, 0.7].find((d) => reachable(height, d, claw, leanBy));
  if (near !== undefined) {
    let lo = near;
    let hi = near + 0.64;
    for (let i = 0; i < 6; i++) {
      const mid = (lo + hi) / 2;
      if (reachable(height, mid, claw, leanBy)) lo = mid;
      else hi = mid;
    }
    far = lo - BASE_RADIUS;
  }
  memo.set(key, far);
  return far;
}
