/**
 * Every tunable number for the ELO robot sim lives here.
 * Units: metres, kilograms, seconds, radians, newtons.
 * Geometry (joint positions, link lengths) is read from robot.glb at load time;
 * the defaults below match blender/build_robot.py and are used by tests.
 */
const D = Math.PI / 180;

export const ROBOT = {
  /** Link lengths (also measured from the model at runtime). */
  upperArm: 0.26,
  forearm: 0.23,
  /** Shoulder (abduction joint) position in the hip/torso frame, right arm. */
  shoulderInTorso: { x: 0.272, y: 0.235, z: 0 },

  shaft: { min: 0, max: 0.3, rest: 0.12, speed: 0.12 },
  hip: { min: 0, max: 40 * D, speed: 50 * D },
  /** Neck pan and head tilt limits. The first-person view stops at these, like the real head. */
  head: { panMin: -90 * D, panMax: 90 * D, tiltMin: -40 * D, tiltMax: 35 * D, speed: 360 * D },

  /** Arm joint limits (right arm; left arm is mirrored). */
  arm: {
    pitch: { min: -60 * D, max: 180 * D },
    abd: { min: -20 * D, max: 100 * D },
    elbow: { min: 0, max: 135 * D },
    roll: { min: -170 * D, max: 170 * D },
    wristPitch: { min: -95 * D, max: 95 * D },
    wristYaw: { min: -60 * D, max: 60 * D },
    /** Joint speed limit (rad/s) applied to every arm joint, like real servos. */
    speed: 240 * D,
  },
  /** Arm pose the operator aligns their hands to before starting. */
  /** Right-arm convention (the left arm is mirrored). roll = -90 deg: jaws close side to side,
   *  like a hand holding a controller, with the wrist camera on the outer side. */
  restArm: { pitch: 0.12, abd: 0.06, elbow: 1.5, roll: -Math.PI / 2, wristPitch: 0, wristYaw: 0 },

  gripper: {
    /** Each jaw travels this far from closed (total opening = 2x). */
    travel: 0.045,
    maxForce: 30,
    openForce: 15,
    fingerMass: 0.06,
    padFriction: 1.0,
  },

  base: {
    mass: 38,
    radius: 0.278,
    height: 0.17,
    maxSpeed: 0.7,
    maxAccel: 1.2,
    maxTurnRate: 75 * D,
    maxTurnAccel: 200 * D,
    stickDeadzone: 0.15,
  },
};

export const PHYSICS = {
  hz: 120,
  maxSubsteps: 3,
  gravity: -9.81,
  solverIterations: 8,
  /** A dish breaks if it hits something faster than this (m/s). ~0.5 m drop. */
  dishBreakSpeed: 3.2,
  /** Robot hitting furniture faster than this counts as a collision penalty. */
  bumpSpeed: 0.35,
};

export const OPERATOR = {
  /** How close (m) each controller must be to its ghost hand before A starts the sim. */
  alignTolerance: 0.1,
  /** Operator's eye height above their hips (typical adult), the pivot for measuring their lean. */
  hipToEye: 0.72,
  /** Lean smaller than this (rad, ~3 deg) is treated as normal head sway. */
  leanDeadzone: 0.05,
  /** Chase camera offset behind/above the robot (carriage frame). */
  chaseOffset: { x: 0.25, y: 0.6, z: 1.15 },
};

export const TASK = {
  dropPenalty: 5,
  breakPenalty: 10,
  bumpPenalty: 2,
  /** Items must be (nearly) at rest inside a zone to count. */
  restSpeed: 0.15,
};
