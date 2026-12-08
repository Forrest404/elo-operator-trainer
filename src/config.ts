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
      shoulder: { vmax: 150 * D, amax: 1200 * D },
      elbow: { vmax: 180 * D, amax: 1440 * D },
      wrist: { vmax: 240 * D, amax: 1920 * D },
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
 * MuJoCo (robotics-grade engine) settings. Contacts are "soft": `solref` = [time constant (s),
 * damping ratio] sets how stiff a contact is, `solimp` how hard it pushes back as it deepens.
 * Friction is [sliding, twisting, rolling]; `condim` 3 = sliding only, 4 = + twisting, 6 = + rolling.
 */
export const MUJOCO = {
  /** physics rate (Hz). 500 Hz = 2 ms steps: stiff enough for crisp grasps. */
  hz: 500,
  /** most steps per rendered frame before we let the sim slow down instead of spiralling */
  maxSubsteps: 12,
  /** extra friction-only passes after each step: stops held items creeping out of the claw */
  noslipIterations: 3,
  /** friction vs. normal-force weighting; >1 makes friction stiffer (recommended for grasping) */
  impratio: 10,
  /** hard surfaces (worktops, cabinets, walls, floor) */
  hard: { solref: [0.004, 1], solimp: [0.95, 0.99, 0.001], torsion: 0.005, roll: 0.0001 },
  /** loose items */
  prop: { solref: [0.004, 1], solimp: [0.95, 0.99, 0.001], torsion: 0.005, roll: 0.0002, margin: 0.001 },
  /** bodies moving slower than this (m/s or rad/s) for a while fall asleep: no cost until touched */
  sleepTolerance: 1e-3,
  /** doors and drawers: a little rotor-like inertia keeps light parts stable; soft-ish end stops (no clang-bounce) */
  part: { armature: 0.01, solreflimit: [0.01, 1] },
  /** rubber claw pads: a little softer and grippier (dry rubber on metal/ceramic ~0.8); their friction wins over the item's */
  pad: { friction: 0.8, solref: [0.006, 1], solimp: [0.9, 0.97, 0.002], torsion: 0.02, roll: 0.001 },
};

/**
 * The robot as a physical machine (MuJoCo). PLACEHOLDER values sized from typical servos and the
 * model's proportions -- replace with the real robot's specs when available.
 *  - kp: servo stiffness (N·m/rad or N/m), force: motor torque/force limit (N·m or N),
 *  - armature: reflected rotor inertia of the gearbox (kg·m² or kg),
 *  - damping: viscous gear drag, frictionloss: gearbox static friction (N·m or N).
 */
export const ROBOT_DYNAMICS = {
  masses: {
    baseShell: 30, baseColumn: 3, wheel: 1, mast: 3, torso: 6, torsoCore: 2, head: 1.5,
    shoulderDisc: 0.8, upperArm: 1.4, forearm: 1.0, wristLink: 0.15, palm: 0.5,
  },
  motors: {
    shaft: { kp: 30000, force: 400, armature: 2, damping: 60, frictionloss: 20 },
    hip: { kp: 900, force: 150, armature: 0.5, damping: 6, frictionloss: 2 },
    head: { kp: 40, force: 6, armature: 0.01, damping: 0.3, frictionloss: 0.05 },
    shoulder: { kp: 700, force: 35, armature: 0.08, damping: 1.2, frictionloss: 0.4 },
    elbow: { kp: 450, force: 20, armature: 0.05, damping: 0.8, frictionloss: 0.25 },
    wrist: { kp: 90, force: 6, armature: 0.01, damping: 0.15, frictionloss: 0.05 },
    /** jaw stiffness and squeeze force come from ROBOT.gripper (stiffness, maxForce) */
    jaw: { armature: 0.05, damping: 2, frictionloss: 0.5 },
  },
  /**
   * How far a servo's set-point may run ahead of where the joint really is (rad, or m for the
   * shaft). A motor pressed against something stalls at full torque instead of winding up, so
   * freeing it never makes the arm jump.
   */
  lead: { arm: 0.06, hip: 0.04, shaft: 0.01, head: 0.1 },
  /**
   * ...and while that part is pressing on something: contact detection, like robots that work
   * around people. The motor keeps a gentle touch (~kp x this) instead of shoving with full torque,
   * so the robot never tips itself over leaning into a cabinet or crushes what its hand rests on.
   */
  touchLead: { arm: 0.015, hip: 0.006 },
  /** rubber wheel grip on the floor (traction limit = mu x load on the wheels) */
  wheelMu: 0.8,
  /** base velocity loop: how quickly the wheel motors correct speed errors (s) */
  driveTau: 0.08,
  /** most push the four wheel motors together can give (N) and most turning torque (N·m) */
  driveForce: 120,
  driveTorque: 35,
};

/**
 * "Put it back" (off by default): if an arm is stuck on something, or the operator's hand gets too
 * far from it, the arm stops and waits, and resumes when the operator puts their hand back on the
 * robot's hand. With it off, an arm always follows its controller: stopped by something it keeps a
 * gentle touch, and it comes back to the hand at CART.speed as soon as it is free.
 */
export const CLUTCH = {
  /** false: the arms always follow the controllers. true: they pause as described above.
   *  MuJoCo only. The lighter engine (Rapier, only used with ?physics=rapier in the link) always
   *  pauses: without the pause its arm stutters against obstacles. */
  enabled: false,
  /** Pause when the arm is blocked and the hand target is this far (m) from the robot's hand. */
  blockedDist: 0.1,
  /** ...for at least this long (s), so brushing a surface for a moment doesn't pause it. */
  stuckTime: 0.6,
  /** Pause whenever the hand target is this far (m) from the robot's hand. */
  maxDist: 0.5,
  /** Resume when the hand is back within this distance (m) and angle (rad) of the robot's hand. */
  resumeDist: 0.06,
  resumeAngle: 35 * D,
};

/** Cartesian hand servoing: how the robot's hand follows the operator's hand. */
export const CART = {
  /** Max hand speed (m/s) along a straight line toward the operator's hand. */
  speed: 1.2,
  /** Max hand turning rate (rad/s). */
  turnRate: 6.0,
  /** The command point never runs more than this (m) ahead of the real hand. */
  maxLead: 0.1,
  /** ...and no more than this (m) while sliding along something. */
  slideLead: 0.02,
  /**
   * A hand straight in front of the shoulder (m from the shoulder's forward axis). The shoulder's
   * out/in joint turns at full speed when the hand is further from the axis than the second number,
   * and all but holds still when it is closer than the first.
   */
  axisZone: [0.03, 0.1],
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
  /** Keyboard play: the key-driven hand never gets further than this (m) from the robot's hand. */
  desktopLeash: 0.08,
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

/**
 * Trigger motor (optional): a small motor on the controller's trigger that pushes back harder while
 * the claw squeezes something. It is the spring-back motor of the quest-haptics project, driven
 * through that project's control program (`python3 spring.py`) on this computer. Only used when this
 * computer runs the physics (`npm run quest`, `npm run headset`). The trainer changes the motor's
 * maximum torque, between freeVolts and maxVolts, keeps its spring at the stiffness and damping below,
 * and (autoStart) starts a stopped spring again while the claw is empty. Stop on the control
 * program's own page always works.
 */
export const HAPTICS = {
  /** false: never look for the motor */
  enabled: true,
  /** which claw the motor follows: 'L' or 'R' */
  side: 'R' as 'L' | 'R',
  /** where the control program listens */
  url: 'http://127.0.0.1:8740',
  /** maximum torque (motor volts) while the claw holds nothing, so the trigger resists from the start
   *  of the pull. 0 = the motor does not push until the claw touches something.
   *  (Measured on the 2804 motor: below about 1 V its spring cannot pull the shaft back to its rest
   *  position past the motor's notches.) */
  freeVolts: 2.5,
  /** maximum torque (motor volts) at the hardest squeeze. 6 is the most the motor's firmware allows (it eases long pushes to 4 V). */
  maxVolts: 6.0,
  /** how far (m) a jaw must be held back from where the trigger wants it before the claw counts as
   *  holding something. A jaw moving freely pushes as if held back 0.7 mm, so less than this would
   *  make an empty claw read as a light grip. */
  touch: 0.0015,
  /** shape of the rise from first touch (squeeze 0) to a full press (squeeze 1): torque follows
   *  squeeze to this power. 1 = a straight line. Below 1 the torque comes in sooner: at 0.5 a tenth
   *  of the way into the squeeze already gives about 1 V, the least this motor can be felt at, and
   *  the rest of the press takes it on up to maxVolts. */
  curve: 0.5,
  /** easing time (s) of the squeeze: the torque starts and stops changing gently instead of in jumps */
  smoothing: 0.06,
  /** how often the control program is told the new torque (ms) */
  sendEveryMs: 10,
  /** a change smaller than this (volts) is not worth sending */
  step: 0.01,
  /** how long to wait before looking for the control program again when it is not running (ms) */
  retryMs: 2000,
  /** the spring the motor is kept at: stiffness (volts per radian) and damping (volts per rad/s).
   *  Measured with a hand on the shaft: at stiffness 20 with damping 0.03 it rings around its centre
   *  at 3 V until the board cuts it off. Firm and well damped does not. */
  stiffness: 60,
  damping: 0.2,
  /** true: a stopped spring (never started, or cut off by one of the board's own checks) is started
   *  again once the claw is empty, with the torque at freeVolts. false: only its own page starts it. */
  autoStart: true,
};
