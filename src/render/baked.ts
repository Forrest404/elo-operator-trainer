import * as THREE from 'three';
import { HDRLoader } from 'three/examples/jsm/loaders/HDRLoader.js';

/**
 * Lighting baked in Blender (blender/bake_kitchen.py) for the fixed kitchen.
 *
 * Every fixed mesh (and every door and drawer, baked shut) has a second UV set and extras.lightmap =
 * the index of its atlas; the glb's scene extras list the atlases with their brightness scale.
 * Baked surfaces get all of their diffuse light from the lightmap: the live lights and the
 * environment's diffuse part are switched off in their shader, so nothing is lit twice. They keep the
 * environment's reflections. Things that move (robot, items) are lit by the 360 degree image of the
 * baked kitchen plus one shadow-casting light, whose shadows are laid over the baked floor and
 * worktops by transparent shadow-only copies.
 */
export interface Baked {
  /** the lit kitchen as an environment map (PMREM), for reflections and for lighting things that move */
  env: THREE.Texture;
  meshes: number;
}

interface AtlasInfo {
  file: string;
  scale: number;
}

const chunk = THREE.ShaderChunk;
/** lights_fragment_begin without the direct lights (point, spot, sun, directional, rect area) and the ambient/hemisphere/probe light */
const LIGHTS_BEGIN_BAKED = (() => {
  const src = chunk.lights_fragment_begin;
  const a = src.indexOf('#if ( NUM_POINT_LIGHTS > 0 ) && defined( RE_Direct )');
  const b = src.indexOf('#if defined( RE_IndirectSpecular )');
  if (a < 0 || b < 0) throw new Error('three.js lighting shader changed: update src/render/baked.ts');
  return `${src.slice(0, a)}
#if defined( RE_IndirectDiffuse )
	vec3 iblIrradiance = vec3( 0.0 );
	vec3 irradiance = vec3( 0.0 );
#endif
${src.slice(b)}`;
})();
/** lights_fragment_maps without the environment's diffuse light */
const LIGHTS_MAPS_BAKED = (() => {
  const line = 'iblIrradiance += getIBLIrradiance( geometryNormal );';
  if (!chunk.lights_fragment_maps.includes(line)) throw new Error('three.js lighting shader changed: update src/render/baked.ts');
  return chunk.lights_fragment_maps.replace(line, '');
})();

function bakedMaterial(src: THREE.Material, lightMap: THREE.Texture, intensity: number) {
  const m = src.clone() as THREE.MeshStandardMaterial;
  m.lightMap = lightMap;
  m.lightMapIntensity = intensity;
  m.userData.baked = true;
  m.onBeforeCompile = (shader) => {
    shader.fragmentShader = shader.fragmentShader
      .replace('#include <lights_fragment_begin>', LIGHTS_BEGIN_BAKED)
      .replace('#include <lights_fragment_maps>', LIGHTS_MAPS_BAKED);
  };
  m.customProgramCacheKey = () => 'baked';
  return m;
}

const atlasOf = (o: THREE.Object3D | null): number | undefined => {
  for (; o; o = o.parent) if (typeof o.userData?.lightmap === 'number') return o.userData.lightmap;
  return undefined;
};

/** Shadows of moving things on these baked surfaces are drawn by shadow-only copies. */
const SHADOW_CATCHERS = /^(Floor|Island_Top|Table_Top|Back_Top|Left_Top)/;

/**
 * Give the baked kitchen its lightmaps (call before merging it), and load the lit environment.
 * Returns null if the glb has no baked lighting.
 */
export async function applyBakedLighting(kitchen: THREE.Object3D, renderer: THREE.WebGLRenderer, dir: string): Promise<Baked | null> {
  const list = kitchen.userData?.lightmaps;
  if (typeof list !== 'string') return null;
  const atlases = JSON.parse(list) as AtlasInfo[];
  const loader = new THREE.TextureLoader();
  const [maps, hdr] = await Promise.all([
    Promise.all(
      atlases.map(async (a) => {
        const t = await loader.loadAsync(`${dir}/${a.file}`);
        t.flipY = false; // glTF UV convention
        t.colorSpace = THREE.SRGBColorSpace;
        t.channel = 1;
        t.anisotropy = 4;
        return t;
      }),
    ),
    new HDRLoader().loadAsync(`${dir}/env.hdr`),
  ]);
  hdr.mapping = THREE.EquirectangularReflectionMapping;
  const pmrem = new THREE.PMREMGenerator(renderer);
  const env = pmrem.fromEquirectangular(hdr).texture;
  hdr.dispose();
  pmrem.dispose();

  const cache = new Map<string, THREE.Material>();
  const catchers: THREE.Mesh[] = [];
  let meshes = 0;
  kitchen.traverse((o) => {
    const mesh = o as THREE.Mesh;
    if (!mesh.isMesh || Array.isArray(mesh.material)) return;
    const i = atlasOf(mesh);
    if (i === undefined || !maps[i] || !mesh.geometry.attributes.uv1) return;
    const key = `${mesh.material.uuid}|${i}`;
    let m = cache.get(key);
    if (!m) cache.set(key, (m = bakedMaterial(mesh.material, maps[i], atlases[i].scale * Math.PI)));
    mesh.material = m;
    // its shadows are in the bake; only the robot and loose items cast live ones
    mesh.receiveShadow = false;
    mesh.castShadow = false;
    meshes++;
    if (SHADOW_CATCHERS.test(mesh.name) || SHADOW_CATCHERS.test(mesh.parent?.name ?? '')) catchers.push(mesh);
  });
  const shadowMat = new THREE.ShadowMaterial({ opacity: 0.32, polygonOffset: true, polygonOffsetFactor: -1, polygonOffsetUnits: -1 });
  for (const c of catchers) {
    const s = new THREE.Mesh(c.geometry, shadowMat);
    s.name = `SHADOW_${c.name}`;
    s.receiveShadow = true;
    s.castShadow = false;
    s.renderOrder = 1;
    c.add(s);
  }
  return { env, meshes };
}
