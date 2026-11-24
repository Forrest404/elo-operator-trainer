import * as THREE from 'three';
import type { InputState, HandInput } from './InputState';
import { newInput } from './InputState';

/**
 * Reads Quest Touch controllers (xr-standard gamepad mapping) into InputState.
 * Poses are in the XR rig's local space: the grips and the camera are children of `rig`.
 *   buttons: 0 trigger, 1 squeeze, 3 stick press, 4 A/X, 5 B/Y;  axes: 2/3 thumbstick
 */
export class XRInput {
  readonly state: InputState = newInput();
  readonly grips: Record<'left' | 'right', THREE.Group> = {} as any;
  readonly rays: Record<'left' | 'right', THREE.Group> = {} as any;
  private gamepads: Record<'left' | 'right', Gamepad | null> = { left: null, right: null };

  constructor(renderer: THREE.WebGLRenderer, rig: THREE.Group, private camera: THREE.Camera) {
    for (let i = 0; i < 2; i++) {
      const grip = renderer.xr.getControllerGrip(i);
      const ray = renderer.xr.getController(i);
      rig.add(grip, ray);
      const onConnect = (e: any) => {
        const hand = e.data?.handedness as 'left' | 'right';
        if (hand !== 'left' && hand !== 'right') return;
        this.grips[hand] = grip;
        this.rays[hand] = ray;
        this.gamepads[hand] = e.data.gamepad ?? null;
        grip.userData.hand = hand;
      };
      grip.addEventListener('connected', onConnect);
      grip.addEventListener('disconnected', () => {
        const hand = grip.userData.hand as 'left' | 'right' | undefined;
        if (hand) {
          this.gamepads[hand] = null;
          this.state[hand].connected = false;
        }
      });
    }
  }

  /** Short vibration on one controller (if the hardware supports it). */
  pulse(hand: 'left' | 'right', strength = 0.6, ms = 120) {
    const act = (this.gamepads[hand] as any)?.hapticActuators?.[0];
    act?.pulse?.(strength, ms);
  }

  read(): InputState {
    const s = this.state;
    s.head.pos.copy(this.camera.position);
    s.head.quat.copy(this.camera.quaternion);
    for (const hand of ['left', 'right'] as const) {
      const h: HandInput = s[hand];
      const grip = this.grips[hand];
      const gp = this.gamepads[hand];
      h.connected = !!grip && !!gp;
      if (!grip || !gp) continue;
      h.pos.copy(grip.position);
      h.quat.copy(grip.quaternion);
      const b = gp.buttons;
      h.trigger = b[0]?.value ?? 0;
      h.squeeze = b[1]?.value ?? 0;
      h.primary = !!b[4]?.pressed;
      h.secondary = !!b[5]?.pressed;
      h.stickX = gp.axes[2] ?? 0;
      h.stickY = gp.axes[3] ?? 0;
    }
    return s;
  }
}
