export type Engine = 'mac' | 'mujoco';

/**
 * Where the physics runs on this visit. It is MuJoCo either way:
 * - a page served by `npm run quest` leaves it to the computer that served it;
 * - otherwise it runs in the page, on a computer and in a headset alike.
 */
export function pickEngine(o: { mac: boolean }): Engine {
  return o.mac ? 'mac' : 'mujoco';
}
