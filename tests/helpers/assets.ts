import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';

// Node has no image decoding; textures are irrelevant for physics, so stub them out.
(globalThis as any).createImageBitmap ??= async () => ({ width: 1, height: 1, close() {} });
(globalThis as any).self ??= globalThis;

export async function loadGlb(name: string): Promise<THREE.Group> {
  const buf = readFileSync(resolve(__dirname, '../../public/assets', name));
  const ab = buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength);
  const loader = new GLTFLoader();
  const gltf = await new Promise<any>((res, rej) => loader.parse(ab, '', res, rej));
  return gltf.scene;
}
