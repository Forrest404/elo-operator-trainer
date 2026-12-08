import { describe, it, expect } from 'vitest';
import { freshHost } from '../server/freshHost';

/** The Mac reloads the kitchen when its file changes, so a rebuilt kitchen never meets an old world. */
describe('the Mac keeps its world in step with the kitchen file', () => {
  const setup = () => {
    let stamp = 'a';
    let built = 0;
    const disposed: number[] = [];
    const source = freshHost(
      async () => {
        const id = ++built;
        return { id, dispose: () => void disposed.push(id) };
      },
      () => stamp,
      () => {},
    );
    return { source, disposed, set: (s: string) => (stamp = s), built: () => built };
  };

  it('builds once and reuses the world while the file is unchanged', async () => {
    const { source, built } = setup();
    const a = await source();
    const b = await source();
    expect(a).toBe(b);
    expect(built()).toBe(1);
  });

  it('rebuilds when the file changes, and frees the old world', async () => {
    const { source, set, disposed } = setup();
    const a = await source();
    set('b');
    const b = await source();
    expect(b.id).toBe(a.id + 1);
    expect(disposed).toEqual([a.id]);
  });

  it('keeps the old world if the new file cannot be loaded (half written), and tries again next time', async () => {
    let stamp = 'a';
    let fail = false;
    let n = 0;
    const source = freshHost(
      async () => {
        if (fail) throw new Error('half written');
        return { id: ++n, dispose() {} };
      },
      () => stamp,
      () => {},
    );
    const a = await source();
    stamp = 'b';
    fail = true;
    expect(await source()).toBe(a);
    fail = false;
    expect((await source()).id).toBe(a.id + 1);
  });
});
