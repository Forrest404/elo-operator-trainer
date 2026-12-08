# Developing the ELO Operator Trainer

How to use the trainer is in the [README](../README.md). This page is for changing it.

## Commands

| Command | What it does |
|---|---|
| `npm run dev:local` | The trainer at `http://localhost:5174`, for this computer only |
| `npm run dev` | The same at `https://<this-computer>:5173`, reachable from a headset on the same Wi-Fi |
| `npm run quest` | Physics on this computer, picture on the headset (Wi-Fi, port 5173). `npm run mac` is the same |
| `npm run quest:usb` | The same over a USB cable (port 5174). `npm run mac:usb` is the same |
| `npm run headset` | `quest:usb`, plus it links a plugged-in Quest through `adb` and opens the page in its browser (`scripts/headset.mjs`) |
| `node scripts/smoke.mjs` | Starts each of the above in turn and checks it answers |
| `npm test` | All tests |
| `npm run typecheck` | Type check |
| `npm run build` | Production build in `dist/` |

Without a headset, `npm run dev` installs Meta's WebXR emulator (IWER) so **Enter VR** can be tested.
On the built site, add `?emulate` to the link for the same.

## The public site

https://elo-kitchen-trainer.vercel.app is the built `dist/` folder on Vercel. To update it: `npm run build`,
copy `dist/` into `.deploy/elo-kitchen-trainer/` (keep its `.vercel` folder), and run
`npx vercel@latest deploy --prod` there. The site keeps an offline copy in each visitor's browser, so a
returning visitor gets the new version after closing every tab of the site.

The commands run the same on macOS and Windows: `.github/workflows/test.yml` runs the tests, the build and
`scripts/smoke.mjs` on both for every push. The Blender scripts have only been run on a Mac.

## Physics on this computer

`npm run quest` runs MuJoCo at 500 Hz in the same process that serves the page; the headset sends your hands,
head and sticks and draws the result. The terminal reports the simulation speed (1.00x is real time).
If the kitchen is rebuilt while this runs, the computer reloads it the next time a headset connects.
One headset drives at a time.

## What's physically simulated (Rapier, 120 Hz)

- Real masses, friction and restitution for every prop (e.g. mug 0.30 kg, plate 0.45 kg, empty can 15 g).
- Grippers are motor‑driven jaws with a force limit. Objects are held **only by friction**, with no snapping:
  a full can held at 20 N stays put, and at 1.5 N it slips out (covered by a test).
- The base is a 38 kg dynamic body with acceleration limits. It's stopped by counters and can push chairs.
- Continuous collision detection, so thrown trash can't pass through the bin wall.
- Dishes break on impacts above 3.2 m/s (about a 50 cm drop). Bumping furniture is logged.
- Limits: everything is rigid. Liquids, cloth and squishy items (banana peel, paper) are rigid
  objects with realistic weight and friction.

## Project layout

- `blender/build_robot.py`, `blender/build_kitchen.py`: reproducible Blender scripts that model the robot
  (from the reference videos) and the kitchen, then export `public/assets/*.glb`. Re-run with
  `/Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup --python blender/build_robot.py`.
- The `.blend` files are not in git: the build scripts write them, and Blender stores this computer's full
  folder path inside every `.blend` it saves.
- The kitchen takes three steps (the downloads are CC0 scans from Poly Haven, kept out of git):
  1. `SSL_CERT_FILE=/etc/ssl/cert.pem python3 blender/fetch_assets.py` downloads the textures, models
     and sky (about 200 MB, once).
  2. `Blender -b --factory-startup --python blender/build_kitchen.py` builds the room, the cabinets with
     their doors and drawers, the contents and the colliders, and exports an unlit `kitchen.glb`.
     Then `Blender -b blender/kitchen.blend --python blender/check_overlaps.py` must print `OVERLAPS 0`:
     it lists faces of two objects that lie in the same plane, which shimmer in the headset.
  3. `Blender -b blender/kitchen.blend --python blender/bake_kitchen.py` bakes the lighting with Cycles
     (`--quick` for a fast low-quality check), writes `public/assets/lightmaps/` and re-exports
     `kitchen.glb`. It also renders `blender/renders/ref_*.png`: open the app with `?view=spawn`
     (or `corner`, `sink`) to see the browser from the same camera.
- Doors and drawers open in MuJoCo, which is what a computer gets by default (and `npm run mac`). A Quest opening
  the page gets Rapier, where they stay shut, because the headset would have to run the physics itself.
  `?physics=mujoco` or `?physics=rapier` in the link picks one on any device.
- `src/config.ts`: every tunable number (joint limits, speeds, grip force, penalties).
  Replace the estimates with the real robot's specs here.
- `src/robot/`: analytic arm IK and the robot's physical body.
- `src/physics/`: Rapier and MuJoCo worlds, collider loading from Blender metadata, impact detection.
- `server/`, `src/net/`: physics on the Mac, and the headset's link to it.
- `src/app/`: control mapping, app states, operator↔robot calibration.
- `src/task/CleanupTask.ts`: the scored drill.
- `tests/`: `npm test` covers IK, controls and app flow, calibration, scoring, and physics on the real
  assets (settling, throwing into the bin, tunnelling, breakage, friction grip, driving into a wall).

## Quest performance notes

- The static kitchen is merged into one mesh per material, and each robot part per material:
  roughly 700 draw calls became about 170 per frame, shadow pass included.
- On Quest: 1024 px shadow map, no extra point lights, a 90 Hz target refresh rate (72 Hz fallback),
  fixed foveation, and a comfort vignette while driving.
