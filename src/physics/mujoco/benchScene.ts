/**
 * TEMPORARY (Phase 0 go/no-go): a stand-in robot with the real robot's joint count, motors and
 * contact shapes, used to benchmark MuJoCo on the Quest before the real robot model exists.
 */
export function standInRobot() {
  // base (free) on 4 wheel spheres, shaft slide, hip, head pan/tilt, 2 arms x (6 hinges + 2 slide jaws)
  const arm = (s: string, x: number) => `
        <body name="sh_${s}" pos="${x} 0.35 0"><joint name="pitch_${s}" axis="1 0 0" range="-1 3"/><joint name="abd_${s}" axis="0 0 1" range="-1.5 2"/>
          <geom type="capsule" fromto="0 0 0 0 -0.26 0" size="0.05" mass="1.2"/>
          <body name="el_${s}" pos="0 -0.26 0"><joint name="elbow_${s}" axis="1 0 0" range="0 2.4"/>
            <geom type="capsule" fromto="0 0 0 0 -0.23 0" size="0.045" mass="0.9"/>
            <body name="wr_${s}" pos="0 -0.23 0"><joint name="roll_${s}" axis="0 1 0" range="-3 3"/><inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
              <body name="wp_${s}"><joint name="wp_${s}" axis="1 0 0" range="-1.5 1.5"/><inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
                <body name="wy_${s}"><joint name="wy_${s}" axis="0 0 1" range="-1.5 1.5"/>
                  <geom type="box" size="0.029 0.032 0.028" pos="0 -0.06 0" mass="0.4"/>
                  <body name="fa_${s}" pos="0 -0.1 0.03"><joint name="fa_${s}" type="slide" axis="0 0 1" range="-0.012 0.045"/><geom type="box" size="0.021 0.046 0.012" pos="0 -0.046 0" mass="0.05" friction="1 0.02 0.001" condim="4"/></body>
                  <body name="fb_${s}" pos="0 -0.1 -0.03"><joint name="fb_${s}" type="slide" axis="0 0 -1" range="-0.012 0.045"/><geom type="box" size="0.021 0.046 0.012" pos="0 -0.046 0" mass="0.05" friction="1 0.02 0.001" condim="4"/></body>
                </body></body></body></body></body>`;
  const worldbody = `
    <body name="base" pos="-0.6 0 1.0"><freejoint/>
      <geom type="cylinder" size="0.278 0.075" pos="0 0.095 0" quat="0.7071 -0.7071 0 0" mass="20" friction="0.05"/>
      ${[0, 1, 2, 3].map((i) => `<geom type="sphere" size="0.045" pos="${0.18 * Math.cos(i * 1.57 + 0.78)} 0.045 ${0.18 * Math.sin(i * 1.57 + 0.78)}" mass="1" friction="0.8"/>`).join('')}
      <body name="shaft" pos="0 0.6 0"><joint name="shaft" type="slide" axis="0 1 0" range="0 0.3"/>
        <geom type="box" size="0.028 0.265 0.028" pos="0 -0.115 0" mass="3"/>
        <body name="hip" pos="0 0.2 0"><joint name="hip" axis="1 0 0" range="0 0.7"/>
          <geom type="box" size="0.16 0.12 0.1" pos="0 0.2 0" mass="5"/>
          <body name="head" pos="0 0.5 0"><joint name="pan" axis="0 1 0"/><joint name="tilt" axis="1 0 0"/><geom type="sphere" size="0.09" mass="1.5"/></body>
          ${arm('L', -0.2)}${arm('R', 0.2)}
        </body></body></body>`;
  const joints = ['shaft', 'hip', 'pan', 'tilt', ...['L', 'R'].flatMap((s) => ['pitch', 'abd', 'elbow', 'roll', 'wp', 'wy', 'fa', 'fb'].map((j) => `${j}_${s}`))];
  const actuators = joints.map((j) => `    <position name="m_${j}" joint="${j}" kp="400" kv="20" forcerange="-60 60"/>`).join('\n');
  return { worldbody, actuators, contact: '', joints };
}
