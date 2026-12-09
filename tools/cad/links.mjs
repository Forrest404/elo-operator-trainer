// How the CAD assembly maps onto the simulated robot: which parts move together as one link, and
// which CAD joint connects each link to its parent. Part paths are the CAD's occurrence names
// joined by '+'; a link owns every part under the paths it lists, unless another link lists a
// longer path. The grouping follows the CAD's own rigid groups and fixed joints.

/** The three wheel assemblies, named by where the generator finds them. */
export const WHEELS = ['wheel_front', 'wheel_right', 'wheel_left'];
export const WHEEL_PARTS = [1, 2, 3].map((n) => `base_v3_assembly:1+Rough Wheel assembly:${n}`);
export const WHEEL_JOINTS = { in: 'base_v3_assembly', names: ['Revolute 21', 'Revolute 22', 'Revolute 23'], motor: 'SM8512BL' };
export const ROLLERS = ['Big Wheel', 'Small Wheel'];

// "*" stands for the rest of a component's name in the CAD (see fullName in lib/assign.mjs)
const ARMS = {
  L: {
    side: 'left',
    links: ['Link1_left:1', 'Link2_left:1', 'link 3:1', 'link 4_3250:2', 'L5_3250:2', 'link6_3250:2', 'link 7_gripper:2'],
    gripper: 'PincOpen*:1',
  },
  R: {
    side: 'right',
    links: ['Link1_right:1', 'Link2_right:1', 'link 3:2', 'link 4_3250:1', 'L5_3250:1', 'link6_3250:1', 'link 7_gripper:1'],
    gripper: 'PincOpen*:2',
  },
};
export const SIDES = Object.keys(ARMS);

/** The motor at each arm joint, shoulder to wrist (it sits in the link before the joint). */
export const ARM_MOTORS = ['GIM8108-8', 'SM-105BL', 'SM8512BL', 'SM-105BL', 'STS3250', 'STS3250', 'STS3250'];

/**
 * The gripper (Pollen PincOpen), in its own part frame: fingers point along +X, the jaws open
 * along Y and every pivot turns about Z. "u" is the jaw on the +Y side, "l" the other.
 */
export const GRIPPER = {
  in: 'PincOpen*',
  motor: 'STS3215',
  // the sub-assembly whose placement is the frame the pivots are drawn in
  frame: 'STS32155 <1>:1',
  cam: {
    // with the two pins that join the drive rods to it
    parts: ['Cam:1', 'STS32155 <1>:1+drive_palonier:1', 'STS32155 <1>:1+passive_palonier:1', 'M2 binding screw - 10mm:3', 'M2 binding screw - 10mm:4'],
    pivot: 'autorig_cam_to_motor_frame',
    horn: 'STS32155 <1>:1+drive_palonier:1',
  },
  // how far short of the linkage's dead centre the motor stops when opening, and how far the
  // quartic that stands in for the linkage may stray from it (radians of finger angle)
  openMarginDeg: 12,
  fitTolerance: 0.025,
  // the bodies that make a fingertip (its screws are left out when measuring the gripping face)
  tipParts: ['Tip_Support', 'Distal_Shell', 'Removable_Tip'],
  // Each jaw's pins go with the part they are fastened in, so they move with it: the rod has the
  // pin its fingertip turns on and the pin joining its drive rod; the fingertip has the pin at the
  // far end of the outer rod. The pins the rods turn on in the frame stay with the frame.
  // Each finger is a parallelogram: the outer rod turns about its own pin in the frame (outerPivot),
  // joined to the fingertip at its far end (outerPadPivot), so it is a part of its own.
  jaws: {
    u: {
      rod: ['Internal_Rod:1', 'Driving_Rod:1', 'M2 binding screw - 20mm:3', 'M2 binding screw - 10mm:1'],
      pad: ['Distal_Rod:1', 'Tip <2>:1', 'STD00333_plast_tcb_torx_2.5x8:14', 'STD00333_plast_tcb_torx_2.5x8:16', 'M2 binding screw - 16mm:1'],
      outer: ['External_Rod:2'],
      tip: 'Tip <2>:1',
      rodPivot: 'autorig_upper_internal_to_frame',
      padPivot: 'autorig_upper_internal_to_distal',
      outerPivot: 'autorig_upper_external_to_frame',
      outerPadPivot: 'autorig_upper_external_to_distal',
      drivePin: 'autorig_upper_drive_to_internal',
      camPin: 'autorig_upper_drive_to_cam',
    },
    l: {
      rod: ['Internal_Rod:2', 'Driving_Rod:2', 'M2 binding screw - 20mm:6', 'M2 binding screw - 10mm:2'],
      pad: ['Distal_Rod:2', 'Tip <1>:1', 'STD00333_plast_tcb_torx_2.5x8:7', 'STD00333_plast_tcb_torx_2.5x8:8', 'M2 binding screw - 16mm:2'],
      outer: ['External_Rod:1'],
      tip: 'Tip <1>:1',
      rodPivot: 'autorig_lower_internal_to_frame',
      padPivot: 'autorig_lower_internal_to_distal',
      outerPivot: 'autorig_lower_external_to_frame',
      outerPadPivot: 'autorig_lower_external_to_distal',
      drivePin: 'autorig_lower_drive_to_internal',
      camPin: 'autorig_lower_drive_to_cam',
    },
  },
};

function armLinks(S) {
  const a = ARMS[S];
  const out = a.links.map((part, i) => ({
    name: `${S}_link${i + 1}`,
    parent: i === 0 ? 'torso' : `${S}_link${i}`,
    parts: i === 6 ? [part, a.gripper] : [part],
  }));
  const g = a.gripper;
  out.push({ name: `${S}_cam`, parent: `${S}_link7`, parts: GRIPPER.cam.parts.map((p) => `${g}+${p}`) });
  for (const [k, jaw] of Object.entries(GRIPPER.jaws)) {
    out.push({ name: `${S}_rod_${k}`, parent: `${S}_link7`, parts: jaw.rod.map((p) => `${g}+${p}`) });
    out.push({ name: `${S}_pad_${k}`, parent: `${S}_rod_${k}`, parts: jaw.pad.map((p) => `${g}+${p}`) });
    out.push({ name: `${S}_outer_${k}`, parent: `${S}_link7`, parts: jaw.outer.map((p) => `${g}+${p}`) });
  }
  return out;
}

function armJoints(S) {
  const a = ARMS[S];
  const out = ARM_MOTORS.map((motor, i) => ({
    name: `${S}_j${i + 1}`,
    cad: `${a.side}_joint_${i + 1}`,
    type: 'hinge',
    parent: i === 0 ? 'torso' : `${S}_link${i}`,
    child: `${S}_link${i + 1}`,
    motor,
  }));
  return out;
}

/** Parents before children. */
export const LINKS = [
  { name: 'base', parent: null, parts: ['base_v3_assembly:1', 'DR1:1+lift_stage_0:1'] },
  ...WHEELS.map((name) => ({ name, parent: 'base', parts: [] })), // parts filled in by position
  { name: 'lift1', parent: 'base', parts: ['DR1:1+lift_stage_1:1'] },
  // the top stage carries the fixed half of the hip: its mount, the motor, the bearing and caps
  { name: 'lift2', parent: 'lift1', parts: ['DR1:1+lift_stage_2:1', 'hip_motor_assembly:1'] },
  {
    name: 'torso',
    parent: 'lift2',
    parts: [
      // the half of the hip that turns
      'hip_motor_assembly:1+bearing_inner_motor_mount:1',
      'hip_motor_assembly:1+torso_joiner:1',
      'hip_motor_assembly:1+hip_motor_actor_cap_rounded_limits:1',
      'torso_assembly:1',
      'Torso v5.3.1 with logo:1',
      'Link 0:1',
      'Link 0:2',
      'Mono_Enclosed_Speaker_4R_5W_No_Cable:1',
      'ReSpeakerLite_v1.1_with_XIAO_ESP32S3:2',
      // the fixed half of the neck
      'simplified_neck_assembly:1+ST3215:1',
      'simplified_neck_assembly:1+2dof_neck_base:1',
      'simplified_neck_assembly:1+3215_clamp:1',
      'simplified_neck_assembly:1+Bearing 6804-2RS (20x32x7):1',
    ],
  },
  // pans: the neck, the head shell and the frame that holds the tilt motor
  { name: 'neck', parent: 'torso', parts: ['simplified_neck_assembly:1', 'assembly:1'] },
  // tilts: the face plate with the stereo camera
  { name: 'head', parent: 'neck', parts: ['assembly:1+front_face:1', 'assembly:1+stsereo_camera_mount:1', 'assembly:1+modded_camera:1'] },
  ...SIDES.flatMap(armLinks),
];

/** CAD joints by name; `in` is the component that owns a joint when it is not the top assembly. */
export const JOINTS = [
  { name: 'lift_a', cad: 'Slider 3', in: 'DR1', type: 'slide', parent: 'base', child: 'lift1', motor: null },
  { name: 'lift_b', cad: 'Slider 4', in: 'DR1', type: 'slide', parent: 'lift1', child: 'lift2', motor: null },
  { name: 'hip', cad: 'hip_joint', type: 'hinge', parent: 'lift2', child: 'torso', motor: 'DM-J8009P-2EC' },
  { name: 'pan', cad: 'neck_joint_1', type: 'hinge', parent: 'torso', child: 'neck', motor: 'STS3215' },
  { name: 'tilt', cad: 'neck_joint_2', in: 'assembly', type: 'hinge', parent: 'neck', child: 'head', motor: 'STS3032' },
  ...SIDES.flatMap(armJoints),
];

/** Where the camera the operator looks through sits. */
export const EYE = { link: 'head', part: 'assembly:1+modded_camera:1' };

export const gripperOf = (S) => ARMS[S].gripper;

// ---------------------------------------------------------------- collision shapes
// What each link is for the physics: a few simple solids fitted round the named parts (every
// part of the link when none are named; a name matches any part whose path contains it). In the
// CAD pose every link's sides lie along the robot's own axes, so boxes, cylinders and capsules
// are fitted along those. The head (inside its shell) and the gripper's cam have none.
const armShapes = (S) => ({
  [`${S}_link1`]: [{ type: 'cylinder', axis: 'x' }],
  [`${S}_link2`]: [{ type: 'capsule', axis: 'y' }],
  [`${S}_link3`]: [{ type: 'capsule', axis: 'y' }],
  [`${S}_link4`]: [{ type: 'capsule', axis: 'y' }],
  [`${S}_link5`]: [{ type: 'capsule', axis: 'y' }],
  [`${S}_link6`]: [{ type: 'capsule', axis: 'y' }],
  [`${S}_link7`]: [
    { type: 'box', parts: ['+Bottom_Plate', '+Top_Plate', 'link 7_gripper', '+STS32155 <1>:1+WJ'] },
    { type: 'box', parts: ['Pincopen camera mount'] },
  ],
  [`${S}_cam`]: [],
  // the finger's two bars lie at a slant: a box along each, so that it does not reach in between the fingertips
  [`${S}_rod_u`]: [{ type: 'box', parts: ['Internal_Rod'], turn: 'z' }],
  [`${S}_rod_l`]: [{ type: 'box', parts: ['Internal_Rod'], turn: 'z' }],
  [`${S}_outer_u`]: [{ type: 'box', parts: ['External_Rod'], turn: 'z' }],
  [`${S}_outer_l`]: [{ type: 'box', parts: ['External_Rod'], turn: 'z' }],
  // the fingertips are added by the generator from the gripper's own measurements
  [`${S}_pad_u`]: [],
  [`${S}_pad_l`]: [],
});
export const SHAPES = {
  base: [
    { type: 'cylinder', axis: 'y', parts: ['base_v3_assembly:1+base_v3:1'] },
    { type: 'box', parts: ['lift_stage_0:1+JS36DR-4478:1'] },
  ],
  // each wheel is a ball of the wheel's radius (added by the generator)
  wheel_front: [],
  wheel_right: [],
  wheel_left: [],
  lift1: [{ type: 'box' }],
  lift2: [{ type: 'box', parts: ['DR1:1+lift_stage_2:1'] }, { type: 'box', parts: ['hip_motor_assembly:1'] }],
  torso: [
    { type: 'hull', points: 48, parts: ['Torso v5.3.1 with logo:1', 'Link 0:'] },
    { type: 'box', parts: ['+torso_joiner:1', '+hip_motor_actor_cap_rounded_limits:1'] },
  ],
  neck: [
    { type: 'hull', points: 40, parts: ['assembly:1+V6.4.2_1_piece:1'] },
    { type: 'capsule', axis: 'y', parts: ['simplified_neck_assembly:1'] },
  ],
  head: [],
  ...armShapes('L'),
  ...armShapes('R'),
};

// Links that are not joined to each other but whose shapes overlap by construction, so contact
// between them is switched off: the lift's nested tubes; the upper arm beside the shoulder mount
// (it cannot swing in past it); the parts of one gripper, except the two fingertips.
export const NO_CONTACT = [
  ['base', 'lift2'],
  ...SIDES.flatMap((S) => [
    ['torso', `${S}_link2`],
    [`${S}_link7`, `${S}_pad_u`],
    [`${S}_link7`, `${S}_pad_l`],
    [`${S}_rod_u`, `${S}_rod_l`],
    [`${S}_rod_u`, `${S}_pad_l`],
    [`${S}_rod_l`, `${S}_pad_u`],
    // a finger's outer rod lies beside its inner rod and is pinned to its fingertip
    ...['u', 'l'].flatMap((k) => {
      const o = k === 'u' ? 'l' : 'u';
      return [`${S}_rod_${k}`, `${S}_pad_${k}`, `${S}_rod_${o}`, `${S}_pad_${o}`, `${S}_outer_${o}`].map((n) => [`${S}_outer_${k}`, n]);
    }).filter(([a, b]) => !(a === `${S}_outer_l` && b === `${S}_outer_u`)),
  ]),
];
