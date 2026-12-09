import * as THREE from 'three';
import { ELO, SIDES, originOf, type Side, type ShapeDesc } from './elo/model';
import type { Robot } from './Robot';

/**
 * What the CAD leaves out at each wrist: the small USB camera that sits in the grey mount on the
 * claw, and its cable, which runs up the outside of the arm into the shoulder.
 *
 * The mount is the same in both last-arm-link frames (measured from robot.glb): a box open towards
 * the fingers whose back wall faces F, with an 11 x 6 mm hole for the plug at 104.6 mm along V and
 * its inner surface 3.8 mm behind the outer one. The camera looks out of the open side, along -F.
 */
const MM = 0.001;
const X = new THREE.Vector3(1, 0, 0);
/** out of the mount's back wall, away from the fingers */
const F = new THREE.Vector3(0, 0.94, -0.34).normalize();
/** up the back wall */
const V = new THREE.Vector3().crossVectors(F, X).normalize();
/** the plug hole's centre, on the inside of the back wall (mm along V, F) */
const HOLE_V = 104.6;
const WALL_IN = -3.8;

const CABLE_RADIUS = 0.0022;
/** how far the cable's centre sits outside an arm link's collision capsule */
const CABLE_GAP = 0.006;
const SAMPLES = 110;
const SIDES_OF_TUBE = 7;

/** A point in a last-arm-link frame from mount coordinates (mm): across, up the back wall, out of it. */
const onMount = (x: number, v: number, f: number) =>
  new THREE.Vector3().addScaledVector(X, x * MM).addScaledVector(V, v * MM).addScaledVector(F, f * MM);

function makeCamera(): THREE.Group {
  const m = {
    board: new THREE.MeshStandardMaterial({ color: 0x14382a, roughness: 0.55 }),
    black: new THREE.MeshStandardMaterial({ color: 0x0e0e0f, roughness: 0.6 }),
    plug: new THREE.MeshStandardMaterial({ color: 0x121213, roughness: 0.45 }),
    metal: new THREE.MeshStandardMaterial({ color: 0xb4b8bd, roughness: 0.3, metalness: 0.9 }),
    barrel: new THREE.MeshStandardMaterial({ color: 0x151517, roughness: 0.35, metalness: 0.3 }),
    glass: new THREE.MeshPhysicalMaterial({ color: 0x070a12, roughness: 0.04, metalness: 0.1, clearcoat: 1, clearcoatRoughness: 0.02 }),
  };
  // its own axes: x across, y up the back wall (V), z out of the back wall (F); origin on the
  // inside of the back wall at the plug hole. Sizes in mm.
  const g = new THREE.Group();
  const box = (w: number, h: number, d: number, z: number, mat: THREE.Material) => {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(w * MM, h * MM, d * MM), mat);
    mesh.position.z = z * MM;
    g.add(mesh);
  };
  const disc = (r: number, d: number, z: number, mat: THREE.Material) => {
    const mesh = new THREE.Mesh(new THREE.CylinderGeometry(r * MM, r * MM, d * MM, 28).rotateX(Math.PI / 2), mat);
    mesh.position.z = z * MM;
    g.add(mesh);
  };
  box(36, 34, 1.6, -3.8, m.board); // the camera board, against the back wall's standoffs
  box(8.5, 3.6, 3, -1.5, m.metal); // its USB socket, behind the board
  box(10, 5, 16, 8, m.plug); // the plug, through the hole and out of the back
  box(15, 15, 6, -7.6, m.black); // lens holder
  disc(7, 7, -14.1, m.barrel); // the lens barrel
  disc(5.2, 0.8, -17.9, m.black); // its front ring
  disc(4.4, 0.6, -18.1, m.glass); // the lens
  g.matrix.makeBasis(X, V, F).setPosition(onMount(0, HOLE_V, WALL_IN));
  g.matrixAutoUpdate = false;
  g.traverse((o) => {
    o.castShadow = true;
    o.receiveShadow = true;
  });
  return g;
}

interface Anchor {
  node: THREE.Object3D;
  /** in the node's frame */
  at: THREE.Vector3;
}

function capsuleOf(linkName: string) {
  const shape = ELO.links.find((l) => l.name === linkName)?.shapes.find((s) => s.type === 'capsule' || s.type === 'cylinder');
  if (!shape) throw new Error(`no capsule or cylinder for ${linkName} in description.json`);
  return shape as Extract<ShapeDesc, { type: 'capsule' | 'cylinder' }>;
}

/** Where one arm's cable is clipped, shoulder first, each on the link it moves with. */
function anchorsOf(robot: Robot, s: Side): Anchor[] {
  const out = s === 'R' ? 1 : -1; // the outer side of this arm, along X
  const nodeOf = (link: string) => {
    const j = ELO.joints.find((jj) => jj.child === link);
    const node = j && robot.j[`JNT_${j.name}`];
    if (!node) throw new Error(`robot.glb has no joint node for ${link}`);
    return node;
  };
  // a point given in the robot's frame at the zero pose, on a link
  const onLink = (link: string, p: THREE.Vector3): Anchor => ({ node: nodeOf(link), at: p.sub(new THREE.Vector3(...originOf(link))) });
  // beside a capsule on the arm's outer side, `along` = 0 at its lower end and 1 at its upper end
  const beside = (short: string, along: number): Anchor => {
    const c = capsuleOf(`${s}_${short}`);
    const [lo, hi] = c.from[1] < c.to[1] ? [c.from, c.to] : [c.to, c.from];
    return onLink(`${s}_${short}`, new THREE.Vector3(lo[0] + out * (c.radius + CABLE_GAP), THREE.MathUtils.lerp(lo[1], hi[1], along), lo[2]));
  };
  // into the shoulder: just inside the outer end of its cylinder, near the axis so it barely moves
  const sh = capsuleOf(`${s}_link1`);
  const end = Math.abs(sh.from[0]) > Math.abs(sh.to[0]) ? sh.from : sh.to;
  const wrist = nodeOf(`${s}_link7`);
  const onWrist = (p: THREE.Vector3): Anchor => ({ node: wrist, at: p });
  return [
    onLink(`${s}_link1`, new THREE.Vector3(end[0] - out * 0.008, end[1] - 0.006, end[2])),
    beside('link2', 0.8),
    beside('link2', 0.15),
    beside('link3', 0.5),
    beside('link4', 0.8),
    beside('link4', 0.1),
    beside('link5', 0.5),
    beside('link6', 0.5),
    // round the outside of the wrist to the back of the camera mount, ending in the plug
    onWrist(new THREE.Vector3(out * 0.056, -0.01, -0.03)),
    onWrist(onMount(out * 40, 80, 30)),
    onWrist(onMount(out * 14, 98, 27)),
    onWrist(onMount(0, HOLE_V, 20)),
    onWrist(onMount(0, HOLE_V, WALL_IN + 16)),
  ];
}

/** A round tube along points that change every frame, written into the same buffers each time. */
class Cable {
  readonly mesh: THREE.Mesh;
  private readonly pos: THREE.BufferAttribute;
  private readonly nrm: THREE.BufferAttribute;
  private readonly pts = Array.from({ length: SAMPLES }, () => new THREE.Vector3());
  private readonly curve = new THREE.CatmullRomCurve3([], false, 'centripetal');
  private readonly n = new THREE.Vector3(0, 0, 1);

  constructor(material: THREE.Material) {
    const ring = SIDES_OF_TUBE + 1;
    const g = new THREE.BufferGeometry();
    this.pos = new THREE.BufferAttribute(new Float32Array(SAMPLES * ring * 3), 3).setUsage(THREE.DynamicDrawUsage);
    this.nrm = new THREE.BufferAttribute(new Float32Array(SAMPLES * ring * 3), 3).setUsage(THREE.DynamicDrawUsage);
    g.setAttribute('position', this.pos);
    g.setAttribute('normal', this.nrm);
    const index: number[] = [];
    for (let i = 0; i < SAMPLES - 1; i++) {
      for (let k = 0; k < SIDES_OF_TUBE; k++) {
        const a = i * ring + k, b = a + ring;
        index.push(a, b, a + 1, b, b + 1, a + 1);
      }
    }
    g.setIndex(index);
    this.mesh = new THREE.Mesh(g, material);
    this.mesh.frustumCulled = false; // it moves with the arm; its bounds are not worth keeping up to date
    this.mesh.castShadow = true;
    this.mesh.receiveShadow = true;
  }

  set(points: THREE.Vector3[]) {
    this.curve.points = points;
    for (let i = 0; i < SAMPLES; i++) this.curve.getPoint(i / (SAMPLES - 1), this.pts[i]);
    const ring = SIDES_OF_TUBE + 1;
    const t = _t, b = _b, d = _d, n = this.n;
    for (let i = 0; i < SAMPLES; i++) {
      t.subVectors(this.pts[Math.min(i + 1, SAMPLES - 1)], this.pts[Math.max(i - 1, 0)]).normalize();
      // carry the ring's orientation along the cable so it does not twist
      n.addScaledVector(t, -n.dot(t));
      if (n.lengthSq() < 1e-8) n.set(1, 0, 0).addScaledVector(t, -t.x); // started along the cable: any other way will do
      n.normalize();
      b.crossVectors(t, n);
      for (let k = 0; k < ring; k++) {
        const a = (k / SIDES_OF_TUBE) * Math.PI * 2;
        d.copy(n).multiplyScalar(Math.cos(a)).addScaledVector(b, Math.sin(a));
        const at = i * ring + k;
        this.nrm.setXYZ(at, d.x, d.y, d.z);
        this.pos.setXYZ(at, this.pts[i].x + d.x * CABLE_RADIUS, this.pts[i].y + d.y * CABLE_RADIUS, this.pts[i].z + d.z * CABLE_RADIUS);
      }
    }
    this.pos.needsUpdate = true;
    this.nrm.needsUpdate = true;
  }
}
const _t = new THREE.Vector3();
const _b = new THREE.Vector3();
const _d = new THREE.Vector3();
const _m = new THREE.Matrix4();

/** Adds both wrist cameras and their cables to the robot. Call update() after each robot.applyPose(). */
export function addWristGear(robot: Robot) {
  const cableMat = new THREE.MeshStandardMaterial({ color: 0x161617, roughness: 0.55 });
  const arms = SIDES.map((s) => {
    robot.j[`JNT_${s}_j7`].add(makeCamera());
    const cable = new Cable(cableMat);
    robot.root.add(cable.mesh);
    const anchors = anchorsOf(robot, s);
    return { cable, anchors, points: anchors.map(() => new THREE.Vector3()) };
  });
  return {
    update() {
      robot.root.updateWorldMatrix(true, true);
      const toRoot = _m.copy(robot.root.matrixWorld).invert();
      for (const arm of arms) {
        arm.anchors.forEach((a, i) => arm.points[i].copy(a.at).applyMatrix4(a.node.matrixWorld).applyMatrix4(toRoot));
        arm.cable.set(arm.points);
      }
    },
  };
}
