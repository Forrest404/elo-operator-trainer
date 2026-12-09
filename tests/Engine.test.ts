import { describe, it, expect } from 'vitest';
import { pickEngine } from '../src/app/engine';

describe('where the physics runs for a visitor', () => {
  it('in the page itself, unless the page says otherwise', () => {
    expect(pickEngine({ mac: false })).toBe('mujoco');
  });
  it('a page served by "npm run quest" always uses the computer that served it', () => {
    expect(pickEngine({ mac: true })).toBe('mac');
  });
});
