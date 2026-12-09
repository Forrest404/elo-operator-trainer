import * as THREE from 'three';
import type { ViewPart } from '../physics/parts';

/**
 * Things put away behind shut cupboard doors are not drawn (nor do they cast shadows): nobody can
 * see them, and the Quest has a draw-call budget. A part "covers" the space behind its front,
 * as deep as a cupboard, over its own width and height. An item is hidden while it is in the space
 * of at least one part and every part whose space it is in is shut. Glass doors cover nothing
 * (glass shelves on a door, as in the fridge, don't make it a glass door). Nor does an item cast a
 * live shadow while it is in a cupboard, open or shut: the shelves take only baked light.
 */
const DEPTH = 0.7; // m behind a door: deeper than any cupboard
const MARGIN = 0.02; // m round the door, so an item behind the seam of a pair is covered by both
const SHUT = 0.02; // rad or m

interface Cover {
  view: ViewPart;
  /** world -> the part's closed frame, in which its front faces +Z */
  toLocal: THREE.Matrix4;
  box: THREE.Box3;
}
interface Hideable {
  object: THREE.Object3D;
  kind: string;
}

export function stowedItems(views: ViewPart[], props: Hideable[]) {
  const covers: Cover[] = [];
  for (const view of views) {
    const glassBox = new THREE.Box3();
    const root = view.object;
    root.updateWorldMatrix(true, true);
    const toLocal = new THREE.Matrix4().compose(view.def.pos, view.def.quat, new THREE.Vector3(1, 1, 1)).invert();
    const rootInv = root.matrixWorld.clone().invert();
    const box = new THREE.Box3();
    const m = new THREE.Matrix4();
    root.traverse((o) => {
      const mesh = o as THREE.Mesh;
      if (!mesh.isMesh || o.name.startsWith('COL_')) return;
      mesh.geometry.computeBoundingBox();
      const b = mesh.geometry.boundingBox!.clone().applyMatrix4(m.multiplyMatrices(rootInv, mesh.matrixWorld));
      box.union(b);
      if ([mesh.material].flat().some((mat) => (mat as THREE.Material).transparent)) glassBox.union(b);
    });
    if (box.isEmpty()) continue;
    const size = box.getSize(new THREE.Vector3());
    const glass = glassBox.getSize(new THREE.Vector3());
    if (glass.x > 0.8 * size.x && glass.y > 0.8 * size.y) continue; // a glass front
    box.min.x -= MARGIN;
    box.min.y -= MARGIN;
    box.max.x += MARGIN;
    box.max.y += MARGIN;
    box.min.z -= DEPTH;
    covers.push({ view, toLocal, box });
  }
  const p = new THREE.Vector3();
  const within = (c: Cover, world: THREE.Vector3) => c.box.containsPoint(p.copy(world).applyMatrix4(c.toLocal));
  // candidates per item, from where it starts: an item carried to another cupboard just stays drawn
  const items = props
    .filter((it) => it.kind !== 'furniture')
    .map((it) => {
      const at = it.object.getWorldPosition(new THREE.Vector3());
      return { it, covers: covers.filter((c) => within(c, at)), wasInside: undefined as boolean | undefined };
    })
    .filter((x) => x.covers.length > 0);
  const at = new THREE.Vector3();
  return {
    /** how many items start shut away */
    count: items.length,
    /** call once a frame, after the props and parts are posed */
    update() {
      for (const item of items) {
        const { it, covers } = item;
        it.object.updateWorldMatrix(true, false);
        at.setFromMatrixPosition(it.object.matrixWorld);
        let inside = false;
        let shut = true;
        for (const c of covers) {
          if (!within(c, at)) continue;
          inside = true;
          if (c.view.q > SHUT) shut = false;
        }
        it.object.visible = !(inside && shut);
        if (inside !== item.wasInside) {
          item.wasInside = inside;
          // (a mesh whose shadow a shadow-only copy casts stays off: see shadowProxy)
          it.object.traverse((m) => ((m as THREE.Mesh).isMesh ? (m.castShadow = !inside && !m.userData.shadowFromProxy) : 0));
        }
      }
    },
  };
}
