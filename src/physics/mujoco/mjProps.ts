import * as THREE from 'three';
import type { Prop } from '../ColliderLoader';
import type { SceneMeta } from '../sceneMeta';
import { propBodyName } from './buildWorldXml';
import type { MjWorld } from './MjWorld';

/**
 * Props backed by MuJoCo bodies. Like loadPhysicsFromScene: moves each prop's visual under
 * `propRoot` (world transform kept) so the physics pose can drive it, and hides helper nodes.
 */
export function mjProps(w: MjWorld, meta: SceneMeta, scene: THREE.Object3D, propRoot: THREE.Object3D): Prop[] {
  const m = w.model;
  const props = meta.props.map((p, i) => {
    const body = w.freeBody(propBodyName(i));
    const geoms: number[] = [];
    for (let g = 0; g < m.ngeom; g++) if (m.geom_bodyid[g] === body.body) geoms.push(g);
    p.root.traverse((c) => {
      if (c.name.startsWith('COL_')) c.visible = false;
    });
    propRoot.attach(p.root);
    return {
      name: p.name,
      label: p.label,
      kind: p.kind,
      object: p.root,
      body,
      colliders: [],
      geoms,
      mass: p.mass,
      start: { pos: p.pos.clone(), quat: p.quat.clone() },
      prev: { pos: p.pos.clone(), quat: p.quat.clone() },
      prevVel: new THREE.Vector3(),
      broken: false,
    } satisfies Prop;
  });
  scene.traverse((o) => {
    if (o.name.startsWith('COL_') || o.name.startsWith('ZONE_') || o.name.startsWith('SPAWN_')) o.visible = false;
  });
  return props;
}
