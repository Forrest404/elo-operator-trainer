/** Something that holds native memory and must be freed when replaced (the MuJoCo world). */
interface Disposable {
  dispose(): void;
}

/**
 * Keeps one world in step with the files it was built from. Each call returns the current world,
 * rebuilding it first if `stamp()` has changed since it was built (the kitchen was rebuilt in
 * Blender while the server kept running). A headset that loads the new kitchen must never be
 * driven by a world built from the old one: its things are matched to the Mac's by position in a list.
 *
 * If the new files can't be loaded (still being written), the old world stays and the next call tries again.
 */
export function freshHost<T extends Disposable>(build: () => Promise<T>, stamp: () => string, log: (s: string) => void) {
  let host: T | null = null;
  let built = '';
  return async (): Promise<T> => {
    const now = stamp();
    if (host && now === built) return host;
    try {
      const next = await build();
      if (host) {
        host.dispose();
        log('the kitchen file changed: reloaded it');
      }
      host = next;
      built = now;
    } catch (e) {
      if (!host) throw e;
      log(`could not load the changed kitchen (${(e as Error).message}): keeping the old one for now`);
    }
    return host;
  };
}
