# ELO Operator Trainer: Quest VR concept demo

A WebXR training simulator for the ELO robot. The operator wears a Meta Quest and drives a
physically simulated ELO around a realistic kitchen: they throw trash in the bin and put the dishes in the sink.
It opens from a link in the Quest browser, so there's nothing to install.

## Run it on a Meta Quest

1. On the Mac (same Wi‑Fi as the headset):
   ```bash
   npm install
   ```
   ```bash
   npm run dev
   ```
2. In the Quest browser, open `https://<this-mac's-LAN-IP>:5173`. Accept the certificate warning
   (it's a local self‑signed certificate), then tap **Enter VR**.
3. For a hosted version, run `npm run build` and upload `dist/` to any HTTPS static host. The page opens on a
   Start button: in a headset it goes into VR, anywhere else it starts the drill on the keyboard.
   The public copy is at https://elo-kitchen-trainer.vercel.app (to update it: copy `dist/` into
   `.deploy/elo-kitchen-trainer/` and run `npx vercel@latest deploy --prod` there).

## Physics on the Mac

The Mac runs MuJoCo at 500 Hz; the headset sends your hands, head and sticks and draws the result.

- **Wi‑Fi:** `npm run mac`, then open `https://<this-mac's-LAN-IP>:5173` in the Quest browser.
- **USB** (if Wi‑Fi is blocked or laggy; needs developer mode and `adb`): `npm run mac:usb`, then
  `adb reverse tcp:5174 tcp:5174`, then open `http://localhost:5174` in the Quest browser.

The menu shows the round-trip time. The terminal reports the simulation speed (1.00x is real time).
If the kitchen is rebuilt while this runs, the Mac reloads it the next time a headset connects. If the
menu says the Mac has a different kitchen loaded, restart `npm run mac` and reload the page.
One headset drives at a time. This mode needs the Mac; the hosted/offline app still runs on its own.

## Controls (Quest Touch controllers)

| Input | What it does |
|---|---|
| Point + trigger on **Start** (or press **A**) | Go to hand alignment |
| Hold the controllers in the glowing hands, press **A** | Start the drill (calibrates your arms to the robot's) |
| **X** | Stop and return to the menu |
| **Left thumbstick** | Drive forward/back/left/right (mecanum base) |
| **Right thumbstick** (left/right) | Turn |
| Move your hands | Robot arms follow 1:1 (IK: shoulder 2‑DOF, elbow, 3‑axis wrist) |
| **Triggers** | Close that claw as far as you pull: half pull = half closed. Squeezing an object harder = more grip force (up to 30 N) |
| **B / A** (while running) | Shaft up / down |
| Turn / tilt your head | Robot head pans / tilts |
| Lean forward | Robot hip leans forward |
| **Y** | Toggle first‑person / chase camera |

Desktop testing: the same build runs in a laptop browser with keyboard controls (listed on screen).
Without a headset, Meta's WebXR emulator (IWER) is installed automatically so **Enter VR** can be tested.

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
