import { readFileSync } from 'node:fs';
import type * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';

// Node has no image decoding; textures are irrelevant for physics, so stub them out.
(globalThis as any).createImageBitmap ??= async () => ({ width: 1, height: 1, close() {} });
(globalThis as any).self ??= globalThis;

/** Load a .glb file from disk (physics side only: no textures). */
export async function loadGlbFile(path: string): Promise<THREE.Group> {
  const buf = readFileSync(path);
  const ab = buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength) as ArrayBuffer;
  const gltf = await new Promise<any>((res, rej) => new GLTFLoader().parse(ab, '', res, rej));
  return gltf.scene;
}
