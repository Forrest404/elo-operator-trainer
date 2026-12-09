import { describe, it, expect } from 'vitest';
import { wrapLog } from '../src/ui/wrapLog';

/** a stand-in for measuring text on the canvas: every character is one unit wide */
const fits = (width: number) => (s: string) => s.length <= width;

describe('the messages on the drill board', () => {
  it('a message too long for one line is wrapped at spaces, not cut off', () => {
    const msg = "Can't drive that way: an arm is touching something. Lift it or back up";
    const lines = wrapLog([msg], fits(34), 3);
    expect(lines.map((l) => l.text).join(' ')).toBe(msg);
    for (const l of lines) expect(l.text.length).toBeLessThanOrEqual(34);
  });

  it('shows the newest messages whole, in order, in at most the lines there are', () => {
    const lines = wrapLog(['Go! Clear the trash, then the dishes.', 'Collision at 0.41 m/s', 'Mug broke (1.9 m/s impact)'], fits(34), 3);
    expect(lines.map((l) => l.text)).toEqual(['Collision at 0.41 m/s', 'Mug broke (1.9 m/s impact)']);
  });

  it('marks the lines of the newest message, so the board can light them up', () => {
    const lines = wrapLog(['Collision at 0.41 m/s', "Can't drive that way: an arm is touching something. Lift it or back up"], fits(34), 3);
    expect(lines.map((l) => l.newest)).toEqual([true, true, true]);
    const two = wrapLog(['Collision at 0.41 m/s', 'Mug broke'], fits(34), 3);
    expect(two.map((l) => l.newest)).toEqual([false, true]);
  });

  it('a newest message longer than all the lines keeps its start', () => {
    const lines = wrapLog(['a b c d e f g h'], fits(3), 2);
    expect(lines.map((l) => l.text)).toEqual(['a b', 'c d']);
  });

  it('a single word wider than a line still shows', () => {
    expect(wrapLog(['Supercalifragilistic'], fits(5), 3).map((l) => l.text)).toEqual(['Supercalifragilistic']);
  });

  it('no messages, no lines', () => {
    expect(wrapLog([], fits(10), 3)).toEqual([]);
  });
});
