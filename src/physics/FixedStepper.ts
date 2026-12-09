/**
 * Fixed-timestep driver. `substep(dt)` is called 0..maxSubsteps times per frame, so the physics
 * runs at exactly `hz` whatever the display refresh is (72, 90 or 120 Hz on Quest). Returns how
 * far the frame is between the last two physics states, 0..1.
 */
export class FixedStepper {
  private acc = 0;
  readonly dt: number;
  constructor(hz: number, private maxSubsteps: number) {
    this.dt = 1 / hz;
  }
  advance(frameDt: number, substep: (dt: number) => void) {
    this.acc += Math.min(frameDt, 0.1);
    let n = 0;
    while (this.acc >= this.dt && n < this.maxSubsteps) {
      substep(this.dt);
      this.acc -= this.dt;
      n++;
    }
    if (n === this.maxSubsteps) this.acc = Math.min(this.acc, this.dt);
    return this.acc / this.dt;
  }
}
