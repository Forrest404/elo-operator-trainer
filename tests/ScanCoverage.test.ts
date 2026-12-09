import { describe, it, expect } from 'vitest';
import { cameraDirection, Ring, hint, pickWidest, COMPLETE } from '../src/roomscan/coverage';

describe('which way the back camera points', () => {
  it('flat on a table, screen up: straight down', () => {
    expect(cameraDirection(0, 0, 0).pitch).toBeCloseTo(-90);
  });
  it('upright in front of you (portrait): level, facing the way the phone faces', () => {
    const d = cameraDirection(0, 90, 0);
    expect(d.pitch).toBeCloseTo(0);
    expect(d.heading).toBeCloseTo(0);
  });
  it('sideways (landscape) and tilted down 30 degrees, turned 90 degrees: heading follows alpha', () => {
    // landscape: gamma -90 turns the phone on its side; beta tilts it
    const a = cameraDirection(0, 0, -90);
    expect(a.pitch).toBeCloseTo(0, 0);
    const b = cameraDirection(90, 0, -90);
    expect(b.pitch).toBeCloseTo(0, 0);
    // turning the phone (alpha) by 90 moves the heading by 90
    expect(Math.abs((((b.heading - a.heading + 540) % 360) - 180))).toBeCloseTo(90, 0);
  });
});

describe('the coverage ring', () => {
  it('fills the sectors round each photo, level and floor apart', () => {
    const r = new Ring();
    expect(r.filled('level')).toBe(0);
    r.mark(0, 0);
    expect(r.filled('level')).toBeCloseTo(3 / 24);
    expect(r.filled('floor')).toBe(0);
    r.mark(0, -45);
    expect(r.filled('floor')).toBeCloseTo(3 / 24);
    r.mark(10, 80); // pointing at the ceiling: counts for neither band
    expect(r.filled('level')).toBeCloseTo(3 / 24);
    for (let h = 0; h < 360; h += 15) r.mark(h, 5);
    expect(r.filled('level')).toBe(1);
  });
  it('finds the middle of the biggest part not filmed yet', () => {
    const r = new Ring();
    for (let h = 0; h <= 180; h += 15) r.mark(h, 0);
    const mid = r.emptiest('level')!;
    expect(mid).toBeGreaterThan(240);
    expect(mid).toBeLessThan(300);
  });
});

describe('the hint', () => {
  const full = () => {
    const r = new Ring();
    for (let h = 0; h < 360; h += 15) {
      r.mark(h, 0);
      r.mark(h, -45);
    }
    return r;
  };
  it('says what to do next, most important first', () => {
    const r = new Ring();
    for (let h = 0; h < 360; h += 15) r.mark(h, 0);
    expect(hint({ ring: r, sensors: true, heading: 0, coverage: null })).toMatch(/floor/i);
    const half = new Ring();
    for (let h = 0; h <= 180; h += 15) {
      half.mark(h, 0);
      half.mark(h, -45);
    }
    // facing 0, the unfilmed side is round to the left / behind
    expect(hint({ ring: half, sensors: true, heading: 90, coverage: null })).toMatch(/turn (round|right|left)/i);
    expect(hint({ ring: full(), sensors: true, heading: 0, coverage: 0.5 })).toMatch(/orange/i);
    expect(hint({ ring: full(), sensors: true, heading: 0, coverage: COMPLETE + 0.01 })).toMatch(/finish/i);
    expect(hint({ ring: full(), sensors: true, heading: 0, coverage: null })).toMatch(/map/i);
  });
  it('without motion sensors it asks for a slow turn and leans on the map', () => {
    expect(hint({ ring: new Ring(), sensors: false, heading: null, coverage: null })).toMatch(/all the way round/i);
    expect(hint({ ring: new Ring(), sensors: false, heading: null, coverage: 0.4 })).toMatch(/orange/i);
  });
});

describe('picking the widest back camera', () => {
  const cam = (deviceId: string, label: string) => ({ deviceId, label });
  it('takes the one named ultra wide (iPhone)', async () => {
    const got = await pickWidest([cam('a', 'Front Camera'), cam('b', 'Back Camera'), cam('c', 'Back Ultra Wide Camera'), cam('d', 'Back Dual Wide Camera')], async () => null);
    expect(got).toEqual({ deviceId: 'c', label: 'Back Ultra Wide Camera', zoom: undefined });
  });
  it('otherwise the back camera that zooms out furthest, at that zoom (Android)', async () => {
    const zooms: Record<string, { min: number; max: number }> = { b0: { min: 1, max: 8 }, b2: { min: 0.6, max: 10 } };
    const got = await pickWidest([cam('f', 'camera2 1, facing front'), cam('b0', 'camera2 0, facing back'), cam('b2', 'camera2 2, facing back')], async (id) => (zooms[id] ? { zoom: zooms[id] } : null));
    expect(got).toEqual({ deviceId: 'b2', label: 'camera2 2, facing back', zoom: 0.6 });
  });
  it('a camera that zooms out below 1 is used zoomed out even when it is the only one', async () => {
    const got = await pickWidest([cam('b0', 'Back Triple Camera')], async () => ({ zoom: { min: 0.5, max: 15 } }));
    expect(got?.zoom).toBe(0.5);
  });
  it('gives up (and the page uses the default back camera) when it cannot tell', async () => {
    expect(await pickWidest([cam('x', ''), cam('y', '')], async () => null)).toBeNull();
    expect(await pickWidest([cam('b', 'Back Camera')], async () => null)).toBeNull();
    expect(await pickWidest([cam('b', 'Back Camera'), cam('c', 'Back Camera 2')], async () => { throw new Error('busy'); })).toBeNull();
  });
});
