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

  // Every joint behaves like a motor: top speed + acceleration (smooth start/stop, never snaps).
  shaft: { min: 0, max: 0.3, rest: 0.12, speed: 0.08, accel: 0.25 },
  hip: { min: 0, max: 40 * D, speed: 30 * D, accel: 90 * D },
  /** Neck pan and head tilt limits. The first-person view stops at these, like the real head. */
  head: { panMin: -90 * D, panMax: 90 * D, tiltMin: -40 * D, tiltMax: 35 * D, speed: 180 * D, accel: 720 * D },

  /** Arm joint limits (right arm; left arm is mirrored). */
  arm: {
    pitch: { min: -60 * D, max: 180 * D },
    /** Shoulder out/in. Inward (negative) far enough for the hands to meet in front of the chest. */
    abd: { min: -90 * D, max: 120 * D },
    elbow: { min: 0, max: 135 * D },
    roll: { min: -170 * D, max: 170 * D },
    wristPitch: { min: -85 * D, max: 85 * D },
    wristYaw: { min: -90 * D, max: 90 * D },
    /** Servo-like motor limits (rad/s, rad/s^2): shoulder joints, elbow, and the three wrist joints. */
    motor: {
      shoulder: { vmax: 75 * D, amax: 300 * D },
      elbow: { vmax: 90 * D, amax: 360 * D },
      wrist: { vmax: 120 * D, amax: 480 * D },
    },
  },
  /** Arm pose the operator aligns their hands to before starting. */
  /** Right-arm convention (the left arm is mirrored). roll = -90 deg: jaws close side to side,
   *  like a hand holding a controller, with the wrist camera on the outer side. */
  restArm: { pitch: 0.35, abd: 0.06, elbow: 1.5, roll: -Math.PI / 2, wristPitch: 0, wristYaw: 0 },

  gripper: {
    /** Each jaw travels this far from closed (total opening = 2x). */
    travel: 0.045,
    /** Fully closed jaw position (jaw pads touching). */
    closed: -0.012,
    /** Max squeeze force (N). */
    maxForce: 30,
    /**
     * Position-controlled servo: the trigger sets how closed the claw is (0 = open, 0.5 = halfway,
     * 1 = closed). Squeezing an object past contact pushes with stiffness x overshoot, capped at maxForce,
     * so a light press barely holds and a full press grips firmly (~30 N on a can or glass).
     */
    stiffness: 1000,
    damping: 20,
    /** Jaw motor speed (m/s per jaw) and acceleration: full close takes ~0.6 s, like a real servo gripper. */
    speed: 0.09,
    accel: 0.6,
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
  /** Inner solver iterations: stiffens joints and friction so a gripped object doesn't creep out. */
  internalPgsIterations: 4,
  /** A dish breaks if it hits something faster than this (m/s). ~0.5 m drop. */
  dishBreakSpeed: 3.2,
  /** Robot hitting furniture faster than this counts as a collision penalty. */
  bumpSpeed: 0.35,
};

/**
 * "Put it back": if an arm is stuck on something, or the operator's hand gets too far from it,
 * the arm stops and waits. It never races to catch up. It resumes when the operator puts their
 * hand back on the robot's hand.
 */
export const CLUTCH = {
  /** Pause when the arm is blocked and the hand target is this far (m) from the robot's hand. */
  blockedDist: 0.1,
  /** ...for at least this long (s), so brushing a surface for a moment doesn't pause it. */
  stuckTime: 0.3,
  /** Pause whenever the hand target is this far (m) from the robot's hand. */
  maxDist: 0.5,
  /** Resume when the hand is back within this distance (m) and angle (rad) of the robot's hand. */
  resumeDist: 0.06,
  resumeAngle: 35 * D,
};

/** Cartesian hand servoing: how the robot's hand follows the operator's hand. */
export const CART = {
  /** Max hand speed (m/s) along a straight line toward the operator's hand. */
  speed: 0.6,
  /** Max hand turning rate (rad/s). */
  turnRate: 3.0,
  /** The command point never runs more than this (m) ahead of the real hand. */
  maxLead: 0.06,
  /** ...and no more than this (m) while sliding along something. */
  slideLead: 0.02,
};

export const OPERATOR = {
  /** How close (m) each controller must be to its ghost hand before A starts the sim... */
  alignTolerance: 0.08,
  /** ...and how closely (rad) its X/Y/Z axes must line up with the robot hand's axes. */
  alignAngle: (25 * Math.PI) / 180,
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
