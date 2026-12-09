/**
 * Every tunable number for the ELO robot sim lives here.
 * Units: metres, kilograms, seconds, radians, newtons.
 * The robot itself (its links, joints, weights and motors) is not here: it is generated from the
 * CAD into src/robot/elo/description.json, with the motors' figures in robot/motors.json.
 */
const D = Math.PI / 180;

export const PHYSICS = {
  gravity: -9.81,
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
 * How the robot's servos are set up. The motors themselves (torque, speed, rotor inertia, gear
 * friction) come from robot/motors.json; these are the controller settings, which are not in the
 * CAD or the datasheets, so they are assumptions.
 */
export const SERVO = {
  /** a servo pushes with its full torque when it is this far (rad) from where it was told to be */
  fullTorqueError: 2 * D,
  /** the stiffest spring (N·m/rad) the controller of a current-driven motor (hip, shoulder) accepts: its manual's limit */
  maxStiffness: 500,
  /** damping of each servo with the load it carries in the CAD pose: 1 settles without overshoot */
  damping: 1,
  /**
   * A current-driven motor keeps its peak torque until the supply voltage runs out, then falls to
   * nothing at its top speed. With 4 it holds its peak up to three quarters of top speed.
   */
  currentHeadroom: 4,
  /**
   * The gripper's servo is held to this share of its peak torque. A gripper sits squeezing for
   * minutes at a time, and this servo at full torque overheats and cuts out, so it is normally
   * run with a torque limit. Half gives 35 to 50 N at the pads over most of the opening.
   */
  gripTorqueShare: 0.5,
  /** the fastest a joint's set-point is moved, as a share of its motor's no-load speed: about what the motor still reaches while carrying its rated load */
  speedShare: 0.66,
  /** a wheel motor pushes with its full torque when the wheel is this fraction of its top speed off the speed asked for */
  wheelSlip: 0.1,
  /** a wheel is never asked for the last few percent of what its motor can reach, so one that falls behind can catch up and the base does not veer */
  wheelMargin: 0.03,
  /** standing still, a wheel turned off the angle it stopped at is told to turn back at this many rad/s per rad */
  wheelHold: 20,
  /** the lift pushes with its full force when it is this far (m) from where it was told to be */
  liftFullForceError: 0.004,
  /**
   * Standing still, the column's screw holds this many times what it can lift before it gives
   * (a screw like this does not turn backwards under load). Not on the datasheet: an estimate.
   */
  liftHold: 2,
  /** rotor inertia (kg·m²) given to the gripper's rods and pads, which only follow the cam: keeps the tiny parts steady */
  followerArmature: 2e-5,
  /** the gripper's set-point gets up to its speed in this long (s) */
  gripRamp: 0.05,
};

/**
 * The base: how its motion is eased in and out, and how the sticks are read. How fast it can go
 * comes from the wheel motors (TOP in src/robot/elo/kiwi.ts).
 */
export const BASE = {
  /**
   * The base counts as blocked while it is asked to move, is against something, and is going at
   * less than this share of the speed asked for (its speed taken over `blockedOver` seconds: wheels
   * that spin against a wall make it shudder).
   */
  blockedShare: 0.4,
  blockedOver: 0.1,
  /** how quickly it picks up and loses speed (m/s²) and turning speed (rad/s²): a jerk would spin the wheels or rock the robot */
  accel: 1.2,
  turnAccel: 200 * D,
  /** stick movement smaller than this is ignored */
  stickDeadzone: 0.15,
  /** rubber wheel grip on the floor (the most the wheels can push = this x the load on them) */
  wheelMu: 0.8,
};

/**
 * The lift, hip and neck: how their set-points are moved. How far they go and how fast their
 * motors are comes from the CAD and the datasheets; these are the controller's settings.
 */
export const BODY = {
  /** the lifting column: how far out it stands at the start (m), and how quickly it gets up to its speed (m/s²) */
  lift: { rest: 0.25, accel: 0.1 },
  /**
   * The hip: the furthest forward the operator's lean takes it (rad; the joint itself folds much
   * further), and how fast it is moved (rad/s, rad/s²). The motor could whip the torso over ten
   * times faster; nobody would set it up that way.
   */
  lean: { max: 40 * D, speed: 30 * D, accel: 90 * D },
  /** the neck's two joints (rad/s, rad/s²); the pan servo itself tops out a little under this */
  head: { speed: 180 * D, accel: 720 * D },
  /**
   * How far a set-point may run ahead of where its joint really is (rad). A motor pressed against
   * something stalls instead of winding up, so freeing it never makes the robot jump. (The lift's
   * follows from its rated force.)
   */
  lead: { lean: 0.04, head: 0.1 },
  /** ...and for the hip while the torso or head is resting on something: a light touch instead of a shove */
  touchLead: { lean: 0.006 },
};

/** How the arms are steered: where they rest, and how the joint angles for a wrist pose are found. */
export const ARM = {
  /**
   * The right wrist at rest, in the robot's frame with the lift down (m): to the right of the
   * centre line, above the floor, and (negative) ahead of the base's centre. The left is its mirror image.
   */
  rest: [0.2, 0.67, -0.38],
  /** right-arm joint angles (rad) near that pose, to start the search from: shoulder forward, elbow bent */
  restNear: [-0.25, 0.05, 0, 1.4, 0, 0.08, 0],
  /** how strongly the spare motion (the elbow swinging round) is pulled back towards the rest posture (1/s) */
  spare: 2,
  /** one radian of the wrist being turned wrong counts like this many metres of it being in the wrong place */
  turnWeight: 0.2,
  /** the most of the way to a far target taken in one step of the search: metres and radians */
  bite: { pos: 0.05, turn: 0.3 },
  /**
   * Near a pose where the arm loses a direction (stretched out straight) the search is damped, so
   * it slows instead of thrashing: no damping to speak of normally, rising to the second number.
   */
  damping: [1e-4, 0.03],
  nearSingular: 0.03,
  /**
   * Everywhere, the search is damped more the further the wrist still is from where it is wanted
   * (per metre of that distance; next to nothing once it is close). With this an arm stretched out
   * towards a hand it cannot reach comes to rest pointing at it; with none its elbow flips through
   * straight and back on every step. It has to be at least the arm's own figure for how fast reach
   * is lost as the elbow bends (0.13 m per rad squared).
   */
  farDamping: 0.15,
  /**
   * How far a joint's set-point may run ahead of where the joint really is (rad). A motor pressed
   * against something stalls at full torque instead of winding up, so freeing it never makes the arm jump.
   */
  lead: 0.06,
  /** ...and while that arm is touching something: it keeps a light touch instead of shoving with all it has */
  touchLead: 0.015,
  /**
   * A part that has touched something counts as touching for this long afterwards (s). A hand
   * resting lightly on a table makes and breaks contact many times a second; without this the
   * light touch above would switch on and off with it.
   */
  touchHold: 0.15,
  /**
   * When a hand counts as following the operator's: it is within `there` of it (m; a radian turned
   * wrong counts as turnWeight metres), or over the last `awayTime` (s) it has come closer to where
   * the operator's hand is now at `coming` (m/s) or more. Otherwise it is out of reach or held back
   * by something, and is marked.
   */
  there: 0.03,
  coming: 0.05,
  awayTime: 0.25,
};

/**
 * "Put it back" (off by default): if an arm is stuck on something, or the operator's hand gets too
 * far from it, the arm stops and waits, and resumes when the operator puts their hand back on the
 * robot's hand. With it off, an arm always follows its controller: stopped by something it keeps a
 * gentle touch, and it comes back to the hand at CART.speed as soon as it is free.
 */
export const CLUTCH = {
  /** false: the arms always follow the controllers. true: they pause as described above. */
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
