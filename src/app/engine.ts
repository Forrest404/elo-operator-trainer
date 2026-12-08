export type Engine = 'mac' | 'mujoco' | 'rapier';

/**
 * Which physics engine this visit uses.
 * - a page served by `npm run quest` always uses MuJoCo on the computer that served it;
 * - otherwise MuJoCo runs in the page, on a computer and in a headset alike (doors and drawers open,
 *   the arms always follow the controllers);
 * - `?physics=rapier` in the link picks the lighter engine instead, for a device too slow for MuJoCo.
 */
export function pickEngine(o: { mac: boolean; query: string | null }): Engine {
  if (o.mac) return 'mac';
  return o.query === 'rapier' ? 'rapier' : 'mujoco';
}
