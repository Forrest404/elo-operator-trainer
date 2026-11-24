import * as THREE from 'three';
import type { InputState } from './InputState';
import { newInput } from './InputState';

/**
 * Keyboard + mouse stand-in for the headset, producing the same InputState as XRInput,
 * so the whole sim (calibration, IK, physics) runs identically on a laptop.
 */
export const DESKTOP_HELP = [
  ['Drive', 'W A S D'],
  ['Turn', 'Q / E'],
  ['Shaft up / down', 'R / F'],
  ['Move right hand', 'I J K L (fwd/left/back/right), U / O (down/up)'],
  ['Move left hand', 'hold Shift + the same keys'],
  ['Tilt / roll hands', '[ ]  and  , .  (Shift for left)'],
  ['Claw right / left', 'hold M / N (full squeeze), B / Z (half)'],
  ['Lean forward', 'hold V'],
  ['Look around', 'drag with the mouse'],
  ['A (start) / X (menu) / Y (camera)', 'Enter / Esc / C'],
];

export class DesktopInput {
  readonly state: InputState = newInput();
  private down = new Set<string>();
  private tapped = new Set<string>();
  private yaw = 0;
  private pitch = -0.2;
  private dragging = false;
  private handSpeed = 0.35; // m/s
  private leanAmt = 0;
  private tilt = { left: 0, right: 0 };
  private roll = { left: 0, right: 0 };
  private baseQuat = { left: new THREE.Quaternion(), right: new THREE.Quaternion() };
  private basePos = { left: new THREE.Vector3(), right: new THREE.Vector3() };

  constructor(dom: HTMLElement) {
    addEventListener('keydown', (e) => {
      this.down.add(e.code);
      this.tapped.add(e.code); // remembered until the next frame reads it, so quick taps are never missed
      if (e.code === 'Tab') e.preventDefault();
    });
    addEventListener('keyup', (e) => this.down.delete(e.code));
    addEventListener('blur', () => this.down.clear());
    dom.addEventListener('pointerdown', (e) => {
      if (e.button === 0) this.dragging = true;
    });
    addEventListener('pointerup', () => (this.dragging = false));
    addEventListener('pointermove', (e) => {
      if (!this.dragging) return;
      this.yaw -= e.movementX * 0.004;
      this.pitch = Math.max(-1.2, Math.min(1.0, this.pitch - e.movementY * 0.004));
    });
  }

  /** Move one virtual hand (rig-local position) back onto the robot's hand after a pause. */
  snapHand(hand: 'left' | 'right', pos: THREE.Vector3) {
    this.state[hand].pos.copy(pos);
  }

  /** Put the virtual hands at given rig-local poses (desktop auto-aligns to the ghost hands). */
  placeHands(l: THREE.Vector3, lq: THREE.Quaternion, r: THREE.Vector3, rq: THREE.Quaternion) {
    this.state.left.pos.copy(l);
    this.baseQuat.left.copy(lq);
    this.state.right.pos.copy(r);
    this.baseQuat.right.copy(rq);
    this.basePos.left.copy(l);
    this.basePos.right.copy(r);
    this.tilt.left = this.tilt.right = 0;
    this.roll.left = this.roll.right = 0;
  }

  read(dt: number): InputState {
    const s = this.state;
    const k = (c: string) => (this.down.has(c) || this.tapped.has(c) ? 1 : 0);
    const shift = k('ShiftLeft') || k('ShiftRight');
    // V = bend fully forward (~46 degrees at the hips): the head moves forward and down
    this.leanAmt += ((k('KeyV') ? 0.8 : 0) - this.leanAmt) * Math.min(1, dt * 4);
    s.head.quat.setFromEuler(new THREE.Euler(this.pitch - this.leanAmt * 0.5, this.yaw, 0, 'YXZ'));
    s.head.pos.set(0, 0.88 + 0.72 * Math.cos(this.leanAmt), -0.72 * Math.sin(this.leanAmt));

    s.left.connected = s.right.connected = true;
    s.left.stickY = k('KeyS') - k('KeyW');
    s.left.stickX = k('KeyD') - k('KeyA');
    s.right.stickX = k('KeyE') - k('KeyQ');
    s.right.stickY = 0;
    s.right.primary = !!(k('Enter') || k('KeyF')); // A: start / shaft down
    s.right.secondary = !!k('KeyR'); // B: shaft up
    s.left.primary = !!k('Escape'); // X
    s.left.secondary = !!k('KeyC'); // Y
    // analog trigger: M/N = fully pressed, B/Z = half pressed (claw closes halfway)
    s.right.trigger = k('KeyM') ? 1 : k('KeyB') ? 0.5 : 0;
    s.left.trigger = k('KeyN') ? 1 : k('KeyZ') ? 0.5 : 0;

    const hand = shift ? s.left : s.right;
    const side = shift ? 'left' : 'right';
    const v = this.handSpeed * dt;
    hand.pos.x += (k('KeyL') - k('KeyJ')) * v;
    hand.pos.y += (k('KeyO') - k('KeyU')) * v;
    hand.pos.z += (k('KeyK') - k('KeyI')) * v;
    this.tilt[side] += (k('BracketRight') - k('BracketLeft')) * dt * 1.5;
    this.roll[side] += (k('Period') - k('Comma')) * dt * 1.5;
    for (const h of ['left', 'right'] as const) {
      // like a real wrist: as a hand moves toward the middle, its claw turns inward (up to 80 deg),
      // so the two claws can meet in front of the robot
      const inward = h === 'right' ? this.basePos[h].x - s[h].pos.x : s[h].pos.x - this.basePos[h].x;
      const yaw = Math.min(1, Math.max(0, inward / 0.2)) * (80 * Math.PI) / 180;
      s[h].quat
        .copy(_q2.setFromAxisAngle(_y, h === 'right' ? yaw : -yaw))
        .multiply(this.baseQuat[h])
        .multiply(_q.setFromAxisAngle(_x, this.tilt[h]))
        .multiply(_q.setFromAxisAngle(_z, this.roll[h])); // roll about the pointing axis (controller convention)
    }
    this.tapped.clear();
    return s;
  }
}
const _q = new THREE.Quaternion();
const _q2 = new THREE.Quaternion();
const _x = new THREE.Vector3(1, 0, 0);
const _y = new THREE.Vector3(0, 1, 0);
const _z = new THREE.Vector3(0, 0, 1);
