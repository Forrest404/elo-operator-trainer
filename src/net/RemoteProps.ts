import * as THREE from 'three';
import type { Prop, PropBody } from '../physics/ColliderLoader';
import type { SceneMeta } from '../physics/sceneMeta';

/** A prop whose body lives on the Mac: this holds the latest pose the Mac sent. */
export class RemoteBody implements PropBody {
  readonly p = new THREE.Vector3();
  readonly q = new THREE.Quaternion();
  readonly v = new THREE.Vector3();
  constructor(private kg: number) {}
  translation() {
    return this.p;
  }
  rotation() {
    return this.q;
  }
  linvel() {
    return this.v;
  }
  angvel() {
    return { x: 0, y: 0, z: 0 };
  }
  mass() {
    return this.kg;
  }
  setTranslation(p: { x: number; y: number; z: number }) {
    this.p.set(p.x, p.y, p.z);
  }
  setRotation(q: { x: number; y: number; z: number; w: number }) {
    this.q.set(q.x, q.y, q.z, q.w);
  }
  setLinvel(v: { x: number; y: number; z: number }) {
    this.v.set(v.x, v.y, v.z);
  }
  setAngvel() {}
}

/** Same job as mjProps / loadPhysicsFromScene, without any physics on this device. */
export function remoteProps(meta: SceneMeta, scene: THREE.Object3D, propRoot: THREE.Object3D): Prop[] {
  const props = meta.props.map((d) => {
    propRoot.attach(d.root);
    const body = new RemoteBody(d.mass);
    body.setTranslation(d.pos);
    body.setRotation(d.quat);
    return {
      name: d.name,
      label: d.label,
      kind: d.kind,
      object: d.root,
      body,
      colliders: [],
      mass: d.mass,
      start: { pos: d.pos.clone(), quat: d.quat.clone() },
      prev: { pos: d.pos.clone(), quat: d.quat.clone() },
      prevVel: new THREE.Vector3(),
      broken: false,
    } satisfies Prop;
  });
  scene.traverse((o) => {
    if (o.name.startsWith('COL_') || o.name.startsWith('ZONE_') || o.name.startsWith('SPAWN_')) o.visible = false;
  });
  return props;
}
