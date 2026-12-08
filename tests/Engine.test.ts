import { describe, it, expect } from 'vitest';
import { pickEngine } from '../src/app/engine';

describe('which physics engine a visitor gets', () => {
  const base = { mac: false, query: null as string | null, quest: false };
  it('a computer gets MuJoCo, so the doors and drawers open', () => {
    expect(pickEngine(base)).toBe('mujoco');
  });
  it('a Quest gets the lighter engine: its processor has to run the physics itself', () => {
    expect(pickEngine({ ...base, quest: true })).toBe('rapier');
  });
  it('the link can ask for either engine, on any device', () => {
    expect(pickEngine({ ...base, query: 'rapier' })).toBe('rapier');
    expect(pickEngine({ ...base, quest: true, query: 'mujoco' })).toBe('mujoco');
  });
  it('an unknown engine name in the link is ignored', () => {
    expect(pickEngine({ ...base, query: 'havok' })).toBe('mujoco');
  });
  it('a page served by "npm run mac" always uses the Mac', () => {
    expect(pickEngine({ ...base, mac: true, query: 'rapier' })).toBe('mac');
  });
});
