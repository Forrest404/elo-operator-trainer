# ELO Operator Trainer: design

**Intent.** A concept demo for the founder that shows what a VR operator-training simulator for the ELO robot
could look like, and why it's useful: training is safe, repeatable and measurable, with no real robot at risk.

**Decisions (with the requester).** Meta Quest, WebXR web app (Three.js + Rapier). Kitchen setting with a
sandbox plus one scored cleanup drill. Realistic generic kitchen at true scale, built in Blender. Robot
modelled from two reference videos of the real ELO. Real rigid-body physics.

**Approaches considered.** WebXR + Three.js (chosen: link-to-launch, fast iteration, testable on a Mac);
Unity + Meta XR SDK (better visuals, but a heavy install and in-headset-only testing); Godot (less mature
Quest tooling).

**Non-goals.** Matching the real robot's kinematics exactly; connecting to its software; multiplayer.
**Anti-goals.** Motion sickness, jittery physics, tunnelling, arms flipping, frame drops on Quest.

**Calls made by the builder (review these).**
- Joint limits, speeds, link lengths and grip force are estimates from the videos (`src/config.ts`).
- The base is treated as mecanum/holonomic, so the left stick can also strafe.
- **A** only starts the drill on the alignment screen. While running it lowers the shaft, as specified.
- **Y** toggles a chase camera (an otherwise unused button).
- Items that fall to the floor count as lost (+5 s): the real robot can't reach the floor.
- Grade thresholds and penalties (break +10 s, bump +2 s) are placeholders for the team to tune.
