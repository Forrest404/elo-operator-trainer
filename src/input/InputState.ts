import * as THREE from 'three';

/** One controller's state for this frame, in the XR rig's local space. */
export interface HandInput {
  connected: boolean;
  pos: THREE.Vector3;
  quat: THREE.Quaternion;
  trigger: number;
  squeeze: number;
  stickX: number;
  stickY: number;
  /** A on the right controller, X on the left. */
  primary: boolean;
  /** B on the right controller, Y on the left. */
  secondary: boolean;
}

export interface InputState {
  head: { pos: THREE.Vector3; quat: THREE.Quaternion };
  left: HandInput;
  right: HandInput;
}

export const newHand = (): HandInput => ({
  connected: false,
  pos: new THREE.Vector3(),
  quat: new THREE.Quaternion(),
  trigger: 0,
  squeeze: 0,
  stickX: 0,
  stickY: 0,
  primary: false,
  secondary: false,
});

export const newInput = (): InputState => ({
  head: { pos: new THREE.Vector3(0, 1.6, 0), quat: new THREE.Quaternion() },
  left: newHand(),
  right: newHand(),
});

/** Rising-edge detection for the four face buttons and both triggers. */
export class ButtonEdges {
  private prev = { a: false, b: false, x: false, y: false, lt: false, rt: false };
  pressed = { a: false, b: false, x: false, y: false, lt: false, rt: false };

  update(s: InputState) {
    const now = {
      a: s.right.primary,
      b: s.right.secondary,
      x: s.left.primary,
      y: s.left.secondary,
      lt: s.left.trigger > 0.7,
      rt: s.right.trigger > 0.7,
    };
    for (const k of Object.keys(now) as (keyof typeof now)[]) {
      this.pressed[k] = now[k] && !this.prev[k];
      this.prev[k] = now[k];
    }
  }
}
