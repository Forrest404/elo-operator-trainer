import * as THREE from 'three';

/**
 * A hand moved by keys has nothing to stop it: when the robot's hand is stopped by a table, the
 * key-driven hand would run on through it. This keeps it on a leash: where the hand should be
 * moved to (at most `max` metres from the robot's hand, in the same direction), or null if it is
 * already that close.
 */
export function leashed(hand: THREE.Vector3, robotHand: THREE.Vector3, max: number): THREE.Vector3 | null {
  const gap = hand.clone().sub(robotHand);
  if (gap.length() <= max) return null;
  return gap.setLength(max).add(robotHand);
}
