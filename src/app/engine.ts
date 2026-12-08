export type Engine = 'mac' | 'mujoco' | 'rapier';

/**
 * Which physics engine this visit uses.
 * - a page served by `npm run mac` always uses the Mac's MuJoCo;
 * - `?physics=mujoco` or `?physics=rapier` in the link picks one;
 * - otherwise a computer runs MuJoCo in the page (doors and drawers open), and a Quest runs Rapier,
 *   because the headset's processor would have to do the physics itself.
 */
export function pickEngine(o: { mac: boolean; query: string | null; quest: boolean }): Engine {
  if (o.mac) return 'mac';
  if (o.query === 'mujoco' || o.query === 'rapier') return o.query;
  return o.quest ? 'rapier' : 'mujoco';
}
