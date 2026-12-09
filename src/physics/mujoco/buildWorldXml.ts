import { MUJOCO, PHYSICS } from '../../config';
import * as THREE from 'three';
import type { SceneMeta, ShapeDef } from '../sceneMeta';
import { attrs, escapeName, quat, shapeGeomAttrs, v3, vec } from './mjcf';

/** Parts of the model contributed by the robot (see buildRobotXml). */
export interface RobotXml {
  worldbody: string;
  actuators: string;
  contact: string;
  sensors?: string;
  /** <asset> contents (e.g. convex meshes) */
  assets?: string;
  /** <equality> contents: joints that move together */
  equality?: string;
  /** <tendon> contents */
  tendons?: string;
}

/** The contact bit of things only the ground touches: the robot's wheels (see robot/elo/buildXml.ts). */
const GROUND_BIT = 2;
/** The contact bit of the robot's base: the only thing a fence (ShapeDef.fence) stops. */
export const FENCE_BIT = 4;
const UP = new THREE.Vector3(0, 1, 0);
/** A level box whose top is the floor: what the robot's wheels roll on. */
function isGround(s: ShapeDef) {
  return s.kind === 'box' && Math.abs(s.pos.y + s.hy) < 0.02 && UP.clone().applyQuaternion(s.quat).y > 0.999;
}

/** Names the world builder gives things, so the runtime can find them again. */
export const propBodyName = (i: number) => `prop${i}`;
export const partBodyName = (i: number) => `part${i}`;
export const partJointName = (i: number) => `part${i}_j`;
export const staticGeomName = (i: number, name: string) => `w${i}_${escapeName(name)}`;

/**
 * The whole MuJoCo model: kitchen (static shapes), every prop as a free body with its real mass,
 * and optionally the robot. Y is up (gravity along -Y), matching three.js and the Blender export.
 */
export function buildWorldXml(meta: SceneMeta, robot?: RobotXml) {
  const H = MUJOCO.hard;
  const P = MUJOCO.prop;
  const statics = meta.statics
    .map((s, i) =>
      `<geom ${attrs({
        name: staticGeomName(i, s.name),
        ...shapeGeomAttrs(s),
        friction: vec(s.friction, H.torsion, H.roll),
        condim: 3,
        solref: vec(...H.solref),
        solimp: vec(...H.solimp),
        group: 1,
        contype: s.fence ? 0 : undefined,
        conaffinity: s.fence ? FENCE_BIT : isGround(s) ? 1 | GROUND_BIT : undefined,
      })}/>`,
    )
    .join('\n    ');

  const props = meta.props
    .map((p, i) => {
      const total = p.shapes.reduce((a, s) => a + s.volume, 0) || 1;
      const round = p.shapes.length === 1 && p.shapes[0].kind === 'ball';
      const geoms = p.shapes
        .map((s, k) =>
          `<geom ${attrs({
            name: `${propBodyName(i)}_${k}`,
            ...shapeGeomAttrs(s),
            mass: (p.mass * s.volume) / total,
            friction: vec(p.friction, P.torsion, P.roll),
            // twisting friction for everything (so a held item doesn't spin in the claw), rolling for balls
            condim: round ? 6 : 4,
            solref: vec(...P.solref),
            solimp: vec(...P.solimp),
            margin: P.margin,
            gap: P.margin,
          })}/>`,
        )
        .join('\n      ');
      // things put away in cupboards start asleep: they cost nothing until something touches them
      return `<body ${attrs({ name: propBodyName(i), pos: v3(p.pos), quat: quat(p.quat), sleep: p.kind === 'item' ? 'init' : undefined })}>
      <freejoint/>
      ${geoms}
    </body>`;
    })
    .join('\n    ');

  // doors and drawers: one body each on a hinge/slide fixed to the world, closed at q = 0
  const parts = meta.parts
    .map((p, i) => {
      const total = p.shapes.reduce((a, s) => a + s.volume, 0) || 1;
      const geoms = p.shapes
        .map((s, k) =>
          `<geom ${attrs({
            name: `${partBodyName(i)}_${k}`,
            ...shapeGeomAttrs(s),
            mass: (p.mass * s.volume) / total,
            friction: vec(s.friction, H.torsion, H.roll),
            condim: 3,
            solref: vec(...H.solref),
            solimp: vec(...H.solimp),
            group: 2,
          })}/>`,
        )
        .join('\n      ');
      return `<body ${attrs({ name: partBodyName(i), pos: v3(p.pos), quat: quat(p.quat) })}>
      <joint ${attrs({
        name: partJointName(i),
        type: p.joint,
        axis: v3(p.axis),
        range: vec(p.range[0], p.range[1]),
        damping: p.damping,
        frictionloss: p.frictionloss,
        armature: MUJOCO.part.armature,
        solreflimit: vec(...MUJOCO.part.solreflimit),
      })}/>
      ${geoms}
    </body>`;
    })
    .join('\n    ');

  return `<mujoco model="elo-kitchen">
  <compiler angle="radian" autolimits="true"/>
  <option ${attrs({
    timestep: 1 / MUJOCO.hz,
    gravity: vec(0, PHYSICS.gravity, 0),
    cone: 'elliptic',
    impratio: MUJOCO.impratio,
    noslip_iterations: MUJOCO.noslipIterations,
    integrator: 'implicitfast',
    sleep_tolerance: MUJOCO.sleepTolerance,
  })}>
    <flag sleep="enable"/>
  </option>
  <size memory="64M"/>
  ${robot?.assets ? `<asset>\n    ${robot.assets}\n  </asset>` : ''}
  <worldbody>
    ${statics}
    ${props}
    ${parts}
    ${robot?.worldbody ?? ''}
  </worldbody>
  ${robot?.tendons ? `<tendon>\n${robot.tendons}\n  </tendon>` : ''}
  ${robot?.equality ? `<equality>\n${robot.equality}\n  </equality>` : ''}
  ${robot?.actuators ? `<actuator>\n${robot.actuators}\n  </actuator>` : ''}
  ${robot?.contact ? `<contact>\n${robot.contact}\n  </contact>` : ''}
  ${robot?.sensors ? `<sensor>\n${robot.sensors}\n  </sensor>` : ''}
</mujoco>`;
}
