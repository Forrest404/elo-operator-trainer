import RAPIER from '@dimforge/rapier3d-compat';
import { PHYSICS } from '../config';

export { RAPIER };

/** Collision layers (Rapier interaction groups: 16-bit membership << 16 | 16-bit filter). */
export const GROUP = {
  WORLD: 0x0001,
  PROPS: 0x0002,
  ROBOT: 0x0004,
};
export const groups = (member: number, filter: number) => ((member & 0xffff) << 16) | (filter & 0xffff);
export const WORLD_GROUPS = groups(GROUP.WORLD, GROUP.WORLD | GROUP.PROPS | GROUP.ROBOT);
export const PROP_GROUPS = groups(GROUP.PROPS, GROUP.WORLD | GROUP.PROPS | GROUP.ROBOT);
/** Robot parts never collide with each other (like the real robot's self-collision is handled by joint limits). */
export const ROBOT_GROUPS = groups(GROUP.ROBOT, GROUP.WORLD | GROUP.PROPS);

let initPromise: Promise<void> | null = null;
export function initRapier() {
  initPromise ??= RAPIER.init();
  return initPromise;
}

export function createWorld() {
  const world = new RAPIER.World({ x: 0, y: PHYSICS.gravity, z: 0 });
  world.timestep = 1 / PHYSICS.hz;
  world.integrationParameters.numSolverIterations = PHYSICS.solverIterations;
  world.integrationParameters.numInternalPgsIterations = PHYSICS.internalPgsIterations;
  return world;
}

/**
 * Fixed-timestep driver. `substep(dt)` is called 0..maxSubsteps times per frame so physics
 * runs at exactly PHYSICS.hz regardless of the display refresh (72/90/120 Hz on Quest).
 * Returns the interpolation factor between the last two physics states.
 */
export class FixedStepper {
  private acc = 0;
  readonly dt: number;
  constructor(hz = PHYSICS.hz, private maxSubsteps = PHYSICS.maxSubsteps) {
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
