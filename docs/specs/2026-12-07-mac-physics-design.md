# ELO trainer: physics runs on the Mac, Quest shows it

## Context
You want real-time MuJoCo physics for the ELO trainer, computed by your computer and used from the headset. The Unreal route (URLab) can't run on the M4 Pro Mac: it supports Windows/Linux only, has no VR yet, and Quest Link is Windows-only. You chose **Mac only, no Unreal**: the Mac simulates, the Quest sends hand/head/stick input and draws the result. The Quest still renders the graphics, so visuals stay as they are.

## Approaches
1. **Node on the Mac runs the existing simulation (chosen, my call).** `MjRobot`, `MjWorld`, `buildWorldXml` and `MjImpacts` already run under Node (the tests do it). One codebase. Uses MuJoCo's WebAssembly build, single-threaded.
2. Native MuJoCo in Python: faster, but the robot controller and arm solver would be rewritten and kept in step by hand. Fallback if 1 is too slow.
3. A hidden Mac browser tab as the simulator: browsers throttle background tabs. Rejected.

## Goals / non-goals
- Goal: `npm run mac`, open one address on the Quest, drive the robot with all physics on the Mac.
- Keep the standalone mode (hosted/offline app, Rapier default) working unchanged.
- Not in scope: Unreal, better graphics, rendering on the Mac, internet play, more than one operator.

## Steps

**0. Save current work.** Branch `mac-physics`; commit the uncommitted MuJoCo and usability changes as they are (no Claude attribution). No push or deploy.

**1. Speed check (go/no-go).** Time `mj_step` for the full kitchen + robot in Node, using `tests/helpers/assets.ts` to load the GLBs. Need about 1 ms or less per 2 ms step. If it misses, stop and tell you before switching to approach 2.

**2. Protocol** (`src/net/protocol.ts`)
- Quest → Mac, each frame: arm targets, head pan/tilt, lean, grips, drive command, reset.
- Mac → Quest, ~90–120 Hz: joint state, jaw openings, wheel spin, base pose/velocity, prop poses/velocities/broken, blocked/engaged/reached flags, arm-touching flag.
- Events: dish broke, bump, arm paused/resumed.
- A reset counter so snapshots from before a reset are ignored.

**3. Mac simulator** (`server/SimHost.ts`, `server/main.ts`)
- Builds the world exactly as the MuJoCo branch of `src/main.ts` does today.
- Fixed 500 Hz loop using `FixedStepper`; logs real-time factor and step cost.
- Serves the page and a WebSocket from one Vite server (HTTPS for Wi-Fi, plain localhost for USB).
- No input for 200 ms, or disconnect: robot holds still. One operator at a time.

**4. Quest side** (`src/net/RemoteRobot.ts`, `RemoteProps.ts`)
- `RemoteRobot extends Robot`: reads `targets`/`grip` to send, applies received state to the rig, smooths between snapshots.
- Remote props expose the same `translation/rotation/linvel` methods, so `CleanupTask` and the HUD are unchanged.
- `src/main.ts`: add this as a third engine, selected automatically by `npm run mac` (nothing to type in the headset). Skip loading physics on the Quest in this mode.
- Calibration, alignment, camera and scoring stay on the Quest, so head movement has no network delay.
- Show "connecting / lost connection to Mac" on the menu panel.

**5. Connection.** Wi-Fi (`https://<mac-ip>:5173`) and USB (`adb reverse`, then `http://localhost:5174`). USB is the fallback if Wi-Fi blocks it or feels laggy. README gets both.

## Verification
- `npm run typecheck`, `npm test` (existing 81 stay green).
- New tests: protocol round-trip, and a scripted client that drives, grips and resets against `SimHost`.
- Desktop browser against the Mac simulator: drive, pick up an item, break a dish, reset, disconnect; measure round-trip time and real-time factor.
- You on the Quest: arm delay and grasp feel over Wi-Fi, then USB. I can't check this part.
