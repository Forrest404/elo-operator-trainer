import { describe, it, expect } from 'vitest';
import { pickEngine } from '../src/app/engine';

describe('which physics engine a visitor gets', () => {
  const base = { mac: false, query: null as string | null };
  it('everyone gets MuJoCo unless the link says otherwise, so the doors and drawers open', () => {
    expect(pickEngine(base)).toBe('mujoco');
  });
  it('the link can ask for the lighter engine', () => {
    expect(pickEngine({ ...base, query: 'rapier' })).toBe('rapier');
    expect(pickEngine({ ...base, query: 'mujoco' })).toBe('mujoco');
  });
  it('an unknown engine name in the link is ignored', () => {
    expect(pickEngine({ ...base, query: 'havok' })).toBe('mujoco');
  });
  it('a page served by "npm run quest" always uses the computer that served it', () => {
    expect(pickEngine({ ...base, mac: true, query: 'rapier' })).toBe('mac');
  });
});
