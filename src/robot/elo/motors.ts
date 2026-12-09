import { MUJOCO, SERVO } from '../../config';
import { attrs, vec } from '../../physics/mujoco/mjcf';
import type { MjWorld } from '../../physics/mujoco/MjWorld';
import type { EloXmlOptions, JointDrive } from './buildXml';
import { ELO, WHEELS, childrenOf, joint, link, type LinkDesc, type MotorDesc, type V3 } from './model';

/**
 * The robot's motors for MuJoCo, each built from its datasheet (robot/motors.json, copied into the
 * description) on MuJoCo's DC-motor model: a winding with a resistance and a speed constant behind
 * the supply voltage, so the torque it can give depends on how fast it is turning.
 *
 *  - Arm, hip, neck and gripper joints are position servos: told where to be (and how fast it
 *    should be moving there), each pushes like a spring and damper up to its peak torque.
 *  - The three wheels are speed servos, each turning its wheel about the axle only.
 *  - The lift is one screw column pushing both stages.
 *
 * Every joint also carries its motor's rotor inertia (through the gears) and gear friction, which
 * is what makes a geared servo stiff and hard to turn by hand.
 */

/** Joints with a position servo, and the three wheel joints. */
export const WHEEL_JOINTS: string[] = [...WHEELS];
export const SERVO_JOINTS: string[] = ELO.joints.filter((j) => j.motor && !WHEEL_JOINTS.includes(j.name)).map((j) => j.name);
export const LIFT_JOINTS = ['lift_a', 'lift_b'];
export const LIFT_TENDON = 'lift';
export const LIFT_ACTUATOR = 'm_lift';
export const actuatorName = (jointName: string) => `m_${jointName}`;

export function motorOf(jointName: string): MotorDesc {
  const key = joint(jointName).motor;
  const m = key ? ELO.motors[key] : undefined;
  if (!m) throw new Error(`joint "${jointName}" has no motor`);
  return m;
}

const GRIP_JOINTS = Object.values(ELO.arms).map((a) => a.grip);

/**
 * The most torque a joint's motor is allowed to give (N·m): its peak, except the gripper's, which
 * is held to a share of it (see SERVO.gripTorqueShare).
 */
export function peakTorque(jointName: string): number {
  const m = motorOf(jointName);
  return GRIP_JOINTS.includes(jointName) ? m.stall * SERVO.gripTorqueShare : m.stall;
}

const sub = (a: V3, b: V3): V3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const cross = (a: V3, b: V3): V3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

/** A link and everything that hangs from it. */
function below(linkName: string): LinkDesc[] {
  return [link(linkName), ...childrenOf(linkName).flatMap(below)];
}

/**
 * What a joint's motor has to turn, in the CAD pose: the inertia of everything below the joint
 * about its axis (kg·m²), or for a sliding joint the mass it carries (kg). The motor's own rotor
 * is not counted.
 */
export function loadInertia(jointName: string): number {
  const j = joint(jointName);
  const links = below(j.child);
  if (j.type === 'slide') return links.reduce((s, l) => s + l.mass, 0);
  const a = j.axis;
  let total = 0;
  for (const l of links) {
    const [xx, yy, zz, xy, xz, yz] = l.inertia;
    const about = a[0] * a[0] * xx + a[1] * a[1] * yy + a[2] * a[2] * zz + 2 * (a[0] * a[1] * xy + a[0] * a[2] * xz + a[1] * a[2] * yz);
    const arm = cross(sub(l.com, j.pos), a);
    total += about + l.mass * (arm[0] * arm[0] + arm[1] * arm[1] + arm[2] * arm[2]);
  }
  return total;
}

/** The torque a motor's line starts from at standstill: its stall torque, or for a current-driven motor a multiple of its peak. */
const lineTorque = (m: MotorDesc) => (m.drive === 'voltage' ? m.stall : m.stall * SERVO.currentHeadroom);

/**
 * A position servo's spring (N·m/rad) and damper (N·m·s/rad): full torque at SERVO.fullTorqueError,
 * damped for the load it carries in the CAD pose.
 */
export function servoGains(jointName: string): { kp: number; kd: number } {
  const m = motorOf(jointName);
  let kp = m.stall / SERVO.fullTorqueError;
  if (m.drive === 'current') kp = Math.min(kp, SERVO.maxStiffness);
  const kd = 2 * SERVO.damping * Math.sqrt(kp * (m.armature + loadInertia(jointName)));
  return { kp, kd };
}

/** A wheel's speed servo (N·m per rad/s of speed error): full torque at SERVO.wheelSlip of its top speed. */
const wheelGain = (m: MotorDesc) => m.stall / (SERVO.wheelSlip * m.no_load);

/**
 * The share of its speed error a servo's damper takes off in one simulation step. MuJoCo applies a
 * servo's damping one step late, so this has to stay under 1 or the joint shakes; the rotor
 * inertia is what keeps it there.
 */
export function damperPerStep(jointName: string, dt: number): number {
  const m = motorOf(jointName);
  const kd = joint(jointName).type === 'ball' ? wheelGain(m) : servoGains(jointName).kd;
  return (kd * dt) / (m.armature + loadInertia(jointName));
}

/** What a joint's motor and gears add at the joint. */
export function driveOf(jointName: string): JointDrive {
  const j = joint(jointName);
  if (j.motor) {
    const m = motorOf(jointName);
    return { armature: m.armature, frictionloss: m.friction };
  }
  // the two stages share the column's screw
  if (LIFT_JOINTS.includes(jointName)) return { armature: ELO.lift.armature / LIFT_JOINTS.length, frictionloss: ELO.lift.friction / LIFT_JOINTS.length };
  return { armature: SERVO.followerArmature };
}

const n = (v: number) => +v.toPrecision(6);

/** The motor on one joint, as a MuJoCo actuator. */
export function motorXml(jointName: string): string {
  const j = joint(jointName);
  const m = motorOf(jointName);
  const common = {
    name: actuatorName(jointName),
    // volts, torque at standstill on that voltage, speed with nothing to turn
    nominal: vec(m.volts, n(lineTorque(m)), m.no_load),
    // never more than the peak torque, either way
    saturation: vec(n(peakTorque(jointName)), 0, 0),
  };
  if (j.type === 'ball') {
    // a wheel: told a speed, turning about the axle and nothing else. The wheel's frame is turned
    // so that its x axis is the axle (buildXml), and "jointinparent" keeps the motor on that axis
    // of the frame the wheel is mounted in, however the ball has rolled.
    const kd = wheelGain(m);
    return `<dcmotor ${attrs({ ...common, jointinparent: jointName, gear: vec(1, 0, 0), input: 'vel', controller: vec(0, 0, n(kd), 0, 0, m.volts) })}/>`;
  }
  const { kp, kd } = servoGains(jointName);
  return `<dcmotor ${attrs({ ...common, joint: jointName, input: 'pos vel', controller: vec(n(kp), 0, n(kd), 0, 0, m.volts) })}/>`;
}

const liftStiffness = ELO.lift.force / SERVO.liftFullForceError;

/**
 * How far the lift's set-point may be ahead of the column while driving it: just far enough that
 * its spring gives the rated force and the column's own friction, which is what holds the push to
 * what the column can lift. And how far the column can be forced away from a set-point that is
 * standing still before the screw gives: it holds more than it can lift.
 */
export const LIFT_LEAD = {
  drive: (ELO.lift.force + ELO.lift.friction) / liftStiffness,
  hold: (SERVO.liftHold * ELO.lift.force) / liftStiffness,
};

/** The lifting column: one screw that pushes both stages, and holds where it is. */
function liftXml() {
  const L = ELO.lift;
  const tendon = `<fixed name="${LIFT_TENDON}">${LIFT_JOINTS.map((name) => `<joint joint="${name}" coef="1"/>`).join('')}</fixed>`;
  // what the column moves, measured along its whole extension: the stages rise together, so each
  // stage's own share counts a quarter, and what stands on the top stage counts in full
  const [a, b] = LIFT_JOINTS;
  const onTop = loadInertia(b);
  const firstStage = loadInertia(a) - onTop;
  const moved = (L.armature + firstStage) / 4 + onTop;
  const kp = liftStiffness;
  const kv = 2 * SERVO.damping * Math.sqrt(kp * moved);
  // Driving, the push is held to the rated force by how far the set-point is allowed ahead
  // (LIFT_LEAD.drive). The limit here is what the screw holds standing still.
  const hold = SERVO.liftHold * L.force;
  const actuator = `<position ${attrs({ name: LIFT_ACTUATOR, tendon: LIFT_TENDON, kp: n(kp), kv: n(kv), forcerange: vec(-hold, hold) })}/>`;
  return { tendon, actuator };
}

/** Everything buildEloXml needs to give the robot its motors, for a simulation stepping every `dt` seconds. */
export function eloDrive(dt = 1 / MUJOCO.hz): Pick<EloXmlOptions, 'drive' | 'actuators' | 'tendons'> {
  const shaky = [...SERVO_JOINTS, ...WHEEL_JOINTS].filter((name) => damperPerStep(name, dt) >= 1);
  if (shaky.length) {
    throw new Error(
      `the servos on ${shaky.join(', ')} would shake at ${Math.round(1 / dt)} steps a second: their damping is too strong for the rotor inertia in robot/motors.json at that step`,
    );
  }
  const lift = liftXml();
  return {
    drive: Object.fromEntries(ELO.joints.map((j) => [j.name, driveOf(j.name)])),
    actuators: [...SERVO_JOINTS, ...WHEEL_JOINTS].map(motorXml).concat(lift.actuator).join('\n'),
    tendons: lift.tendon,
  };
}

/**
 * Where a joint's motor sits in a compiled model: its number (for reading its force) and its first
 * input. A position servo has two inputs: where to be at `adr`, how fast to be moving at `adr + 1`.
 * A wheel has one: its speed.
 */
export function motorSlots(w: MjWorld, jointName: string): { id: number; adr: number } {
  const id = w.actuatorId(actuatorName(jointName));
  return { id, adr: w.model.actuator_ctrladr[id] };
}
