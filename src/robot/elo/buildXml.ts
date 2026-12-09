import * as THREE from 'three';
import { BASE, MUJOCO } from '../../config';
import { FENCE_BIT, type RobotXml } from '../../physics/mujoco/buildWorldXml';
import { attrs, quat as mjQuat, vec } from '../../physics/mujoco/mjcf';
import { ELO, BASE_LINK, ROOT_JOINT, WHEELS, bodyName, childrenOf, jointOf, link, originOf, partOf, type ShapeDesc, type V3 } from './model';

/** What a joint's motor and gears add at the joint: the rotor's inertia seen through the gears, and gear friction. */
export interface JointDrive {
  armature?: number;
  damping?: number;
  frictionloss?: number;
}

export interface EloXmlOptions {
  /** where the centre of the base starts on the floor, and which way the robot faces (rad about up) */
  pos?: { x: number; z: number };
  yaw?: number;
  drive?: Record<string, JointDrive>;
  /** <actuator> and <tendon> contents (see motors.ts) */
  actuators?: string;
  tendons?: string;
}

/**
 * The wheels touch only the ground. A wheel is modelled as a ball of the wheel's radius, which
 * reaches 40 mm beyond the real wheel's outer face (and beyond the base shell), so against
 * anything but the floor it is the shell that counts. The ground's shapes carry this bit.
 */
export const WHEEL_CONTACT_BIT = 2;

const isWheel = (linkName: string) => (WHEELS as readonly string[]).includes(linkName);

/** Geoms are named by the part of the robot they belong to, so contacts can be read back by name. */
export function geomName(linkName: string, i: number) {
  if (isWheel(linkName)) return `rw_${linkName}`;
  const part = partOf(linkName);
  return part === 'L' || part === 'R' ? `rg_${linkName}_${i}` : `rg_${part}_${linkName}_${i}`;
}
export const hullName = (linkName: string, i: number) => `robot_hull_${linkName}_${i}`;

const sub = (a: V3, b: V3): V3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];

/** An inertia [xx, yy, zz, xy, xz, yz] given in the robot's axes, in the axes of a frame turned by q. */
function turnedInertia(I: number[], q: THREE.Quaternion): number[] {
  const [xx, yy, zz, xy, xz, yz] = I;
  const R = new THREE.Matrix3().setFromMatrix4(new THREE.Matrix4().makeRotationFromQuaternion(q));
  const M = new THREE.Matrix3().set(xx, xy, xz, xy, yy, yz, xz, yz, zz);
  // R' M R
  const e = R.clone().transpose().multiply(M).multiply(R).elements; // column-major
  return [e[0], e[4], e[8], e[3], e[6], e[7]];
}

function geomXml(linkName: string, s: ShapeDesc, i: number, local: (p: V3) => V3, assets: string[]) {
  const H = MUJOCO.hard;
  const P = MUJOCO.pad;
  const common = {
    name: geomName(linkName, i),
    group: 2,
    condim: 3,
    friction: vec(0.6, H.torsion, H.roll),
    solref: vec(...H.solref),
    solimp: vec(...H.solimp),
    // the base also meets the scanned room's invisible fence; the arms reach over it
    contype: partOf(linkName) === 'base' ? 1 | FENCE_BIT : undefined,
  };
  switch (s.type) {
    case 'box': {
      // a fingertip: rubber, a little softer and grippier than the rest, and its friction wins
      const pad = s.pad ? { friction: vec(P.friction, P.torsion, P.roll), condim: 6, solref: vec(...P.solref), solimp: vec(...P.solimp), priority: 1 } : {};
      const q = s.axes
        ? mjQuat(new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().makeBasis(new THREE.Vector3(...s.axes[0]), new THREE.Vector3(...s.axes[1]), new THREE.Vector3(...s.axes[2]))))
        : undefined;
      return `<geom ${attrs({ ...common, ...pad, type: 'box', size: vec(...s.half), pos: vec(...local(s.pos)), quat: q })}/>`;
    }
    case 'capsule':
    case 'cylinder':
      return `<geom ${attrs({ ...common, type: s.type, size: s.radius, fromto: vec(...local(s.from), ...local(s.to)) })}/>`;
    case 'sphere':
      // a wheel: its grip is the wheel's own (rubber rollers), whatever the floor is made of
      return `<geom ${attrs({
        ...common, type: 'sphere', size: s.radius, pos: vec(...local(s.pos)),
        friction: vec(BASE.wheelMu, 0, 0), priority: 1, contype: WHEEL_CONTACT_BIT, conaffinity: 0,
      })}/>`;
    case 'hull': {
      const name = hullName(linkName, i);
      assets.push(`<mesh ${attrs({ name, vertex: s.points.map((p) => vec(...local(p))).join(' ') })}/>`);
      return `<geom ${attrs({ ...common, type: 'mesh', mesh: name })}/>`;
    }
  }
}

function bodyXml(linkName: string, o: EloXmlOptions, assets: string[]): string {
  const l = link(linkName);
  const j = jointOf(linkName);
  const origin = originOf(linkName);
  let placing: string;
  let jointXml: string;
  let inertia = l.inertia;
  // a wheel's frame is turned so that its x axis is the axle: its motor, rotor inertia and gear
  // friction then act on one of the ball joint's own three directions
  const turn = j?.type === 'ball' ? new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(1, 0, 0), new THREE.Vector3(...j.axis).normalize()) : null;
  const back = turn?.clone().invert();
  /** a point given in the robot frame, in this link's own frame */
  const local = (p: V3): V3 => {
    const d = sub(p, origin);
    return back ? (new THREE.Vector3(...d).applyQuaternion(back).toArray() as V3) : d;
  };
  if (!j) {
    const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), o.yaw ?? 0);
    placing = attrs({ name: bodyName(linkName), pos: vec(o.pos?.x ?? 0, 0, o.pos?.z ?? 0), quat: mjQuat(q) });
    jointXml = `<freejoint name="${ROOT_JOINT}"/>`;
  } else {
    const d = o.drive?.[j.name] ?? {};
    if (turn) {
      // A wheel is a ball in the physics, and its turning across the axle stands for the rollers.
      // It is given the wheel's inertia about its axle all three ways: a ball that is lopsided
      // wobbles when it turns two ways at once, which a wheel on rollers does not.
      const aboutAxle = turnedInertia(l.inertia, turn)[0];
      inertia = [aboutAxle, aboutAxle, aboutAxle, 0, 0, 0];
    }
    placing = attrs({ name: bodyName(linkName), pos: vec(...sub(origin, originOf(j.parent))), quat: turn ? mjQuat(turn) : undefined });
    jointXml = `<joint ${attrs({
      name: j.name,
      type: j.type,
      axis: j.type === 'ball' ? undefined : vec(...j.axis),
      range: j.range ? vec(...j.range) : undefined,
      armature: d.armature,
      damping: d.damping,
      frictionloss: d.frictionloss,
    })}/>`;
  }
  const inertial = `<inertial ${attrs({ pos: vec(...local(l.com)), mass: l.mass, fullinertia: vec(...inertia) })}/>`;
  if (turn && l.shapes.some((s) => s.type !== 'sphere')) throw new Error(`${linkName}: a wheel's shape must be a ball`);
  const geoms = l.shapes.map((s, i) => geomXml(linkName, s, i, local, assets));
  const children = childrenOf(linkName).map((c) => bodyXml(c, o, assets));
  return `<body ${placing}>\n${[jointXml, inertial, ...geoms, ...children].join('\n')}\n</body>`;
}

/**
 * The robot for MuJoCo, generated from the CAD description: one body per link with its real
 * weight and inertia, joints on the CAD axes with the limits worked out from the CAD, the fitted
 * collision shapes, and the ties between joints that move together (the two lift stages; each
 * finger and its pad to the gripper motor through the cam).
 */
export function buildEloXml(o: EloXmlOptions = {}): RobotXml {
  const assets: string[] = [];
  const worldbody = bodyXml(BASE_LINK, o, assets);
  // a joint that follows another: joint = poly(driver). MuJoCo takes exactly five coefficients.
  const equality = ELO.couplings
    .map((c) => `<joint ${attrs({ joint1: c.joint, joint2: c.driver, polycoef: vec(...c.poly, ...new Array(5 - c.poly.length).fill(0)), solref: vec(...MUJOCO.hard.solref) })}/>`)
    .join('\n');
  const contact = ELO.no_contact.map(([a, b]) => `<exclude ${attrs({ body1: bodyName(a), body2: bodyName(b) })}/>`).join('\n');
  return { worldbody, actuators: o.actuators ?? '', contact, assets: assets.join('\n'), equality, tendons: o.tendons };
}
