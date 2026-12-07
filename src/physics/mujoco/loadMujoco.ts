import loadModule from '@mujoco/mujoco';
import wasmUrl from '@mujoco/mujoco/mujoco.wasm?url';

/** The loaded MuJoCo WebAssembly module (one per page / test run). */
export type Mujoco = Awaited<ReturnType<typeof loadModule>>;

let modulePromise: Promise<Mujoco> | null = null;

/**
 * Load MuJoCo once. In the browser the .wasm is served (and offline-cached) as a hashed build
 * asset; under Node (tests) the package finds it next to its own JS.
 */
export function loadMujoco(): Promise<Mujoco> {
  const inBrowser = typeof window !== 'undefined';
  modulePromise ??= loadModule(inBrowser ? { locateFile: () => wasmUrl } : undefined) as Promise<Mujoco>;
  return modulePromise;
}
