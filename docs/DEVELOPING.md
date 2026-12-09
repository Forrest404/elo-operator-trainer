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
| `npm test` | All tests (the network test runs last, on its own: it checks real time, and the heavy robot tests beside it slow it down on small machines) |
| `npm run typecheck` | Type check |
| `npm run build` | Production build in `dist/` |
| `npm run robot:describe` | Rebuilds the robot's description from the CAD read-out (see "The robot" below) |
| `npm run robot:visual` | Picks out the CAD surfaces that can be seen, for the drawn robot |

`bench.html` (next to the trainer's page, on any of the addresses above) steps the whole kitchen with the
robot at work and reports how long a physics step takes on the device that opened it.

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

## What's physically simulated (MuJoCo, 500 Hz)

- Real masses, friction and restitution for every prop (e.g. mug 0.30 kg, plate 0.45 kg, empty can 15 g).
- The robot is the one in the CAD: every link with its weight and balance, every joint on its real axis
  with its real range, about 28 kg in all (see "The robot" below).
- Every joint is driven by a model of its own motor: torque that falls as speed rises, a top speed,
  the rotor's inertia through the gears, gear friction. A motor pressed against something stalls.
- The base drives on its three omni wheels. Grip is ordinary friction under the load on each wheel,
  so wheels slip or stall on their own. It tops out near 0.46 m/s ahead and 92 degrees a second.
- The claws are the real two-finger linkage on one servo, held to half its torque. Objects are held
  **only by friction**, with no snapping (covered by tests).
- Thrown trash can't pass through the bin wall.
- Dishes break on impacts above 3.2 m/s (about a 50 cm drop). Bumping furniture is logged.
- Limits: everything is rigid. Liquids, cloth and squishy items (banana peel, paper) are rigid
  objects with realistic weight and friction. Gear backlash and motor heating are not modelled.

## The robot

The simulated robot is generated from the robot's CAD and its motors' datasheets. Nothing about it is
typed in by hand except the files marked "you can edit".

1. `tools/cad/extract_robot.py` reads the assembly out of Fusion 360 into plain files. It only reads:
   it never edits, activates or saves the document. Its output has the CAD's full detail, so it is kept
   in a folder outside this repository (`~/Documents/elo-cad-extract`, or wherever `ELO_CAD_DIR` points).
2. `npm run robot:describe` turns that into `src/robot/elo/description.json`: links, joints, weights,
   centres of mass, inertias, collision shapes, the claw's linkage. You can edit what it starts from:
   - `robot/materials.json`: what parts are made of (PLA shells, aluminium arms, steel fasteners);
   - `robot/motors.json`: each motor's figures from its maker, with the link each came from;
   - `robot/limits.json`: how far each joint turns;
   - `tools/cad/links.mjs`: which CAD parts move together, and the collision shape fitted to each.
3. `Blender -b --factory-startup --python tools/cad/limits.py -- <folder of the CAD read-out>` works out
   how far each joint turns before parts run into each other, and writes `robot/limits.json`.
4. `npm run robot:visual`, then `Blender -b --factory-startup --python-exit-code 1 --python blender/build_robot_cad.py`,
   make the drawn robot, `public/assets/robot.glb`: the CAD surfaces that can be seen from outside,
   simplified to 144 000 triangles, one mesh per link.

The headset checks that the computer simulates the robot it draws, and says so if not. The computer
uses only messages from a page that draws its robot, and only if every number in them is a number.

## Project layout

- `blender/build_kitchen.py`: a reproducible Blender script that models the kitchen and exports
  `public/assets/kitchen.glb`. (The robot's model is made from the CAD: see "The robot" above.)
  Blender here means `/Applications/Blender.app/Contents/MacOS/Blender`.
- The `.blend` files are not in git: the build scripts write them, and Blender stores this computer's full
  folder path inside every `.blend` it saves.
- The kitchen takes three steps (the downloads are CC0 scans from Poly Haven, kept out of git):
  1. `SSL_CERT_FILE=/etc/ssl/cert.pem python3 blender/fetch_assets.py` downloads the textures, models
     and sky (about 200 MB, once).
  2. `Blender -b --factory-startup --python blender/build_kitchen.py` builds the room, the cabinets with
     their doors and drawers, the contents and the colliders, and exports an unlit `kitchen.glb`.
     What each loose thing, door and drawer weighs, its friction, and how the claw grips it come from
     `kitchen/objects.json` (you can edit it). The sizes are set for this robot: every handle and every
     loose object is where the claw reaches it, and `tests/KitchenFit.test.ts` checks that against the
     arm's measured reach (`src/robot/elo/reach.ts`) after each build.
     Then `Blender -b blender/kitchen.blend --python blender/check_overlaps.py` must print `OVERLAPS 0`:
     it lists faces of two objects that lie in the same plane, which shimmer in the headset.
  3. `Blender -b blender/kitchen.blend --python blender/bake_kitchen.py` bakes the lighting with Cycles
     (`--quick` for a fast low-quality check), writes `public/assets/lightmaps/` and re-exports
     `kitchen.glb`. It also renders `blender/renders/ref_*.png`: open the app with `?view=spawn`
     (or `corner`, `sink`) to see the browser from the same camera. At full quality it takes about
     40 minutes on a Mac: each atlas is baked by a Blender of its own, in tiles, because the GPU ran
     out of memory otherwise. Leave the GPU to it (no tests or browsers meanwhile). An atlas that
     fails three times stops the bake before it writes anything.
- The physics is MuJoCo everywhere: on the computer that serves the page (`npm run quest`), or in the
  page itself on a computer or a headset.
- `src/config.ts`: every tunable number that is not the robot itself (how the servos are set up, how
  the arms follow the hands, penalties). Controller settings that are not in the CAD or on a datasheet
  are assumptions, and say so.
- `src/robot/elo/`: the robot from its description: the MuJoCo model, the motors, the arm solver
  (seven joints), the three-wheel base, the lift, hip and neck, the claw.
- `src/robot/Robot.ts`, `MjRobot.ts`: the robot as the trainer draws and steers it, and its physics.
- `src/physics/`: the MuJoCo world built from the kitchen's Blender metadata, impact detection.
- `server/`, `src/net/`: physics on the Mac, and the headset's link to it.
- `src/app/`: control mapping, app states, operator↔robot calibration.
- `src/task/CleanupTask.ts`: the scored drill.
- `tests/`: `npm test` covers the robot's description against the CAD's figures, each motor against its
  datasheet, the arm solver, controls and app flow, calibration, scoring, and physics on the real
  assets (settling, throwing into the bin, tunnelling, breakage, friction grip, driving into a wall).
  Two tests drive the simulated robot through the same inputs a person has (`tests/helpers/operator.ts`):
  it opens and shuts every door and drawer (`RobotOpensKitchen`), and it clears the drill, carrying
  each piece of trash and each dish to the bin, the sink or the rack (`RobotClearsDrill`). They take
  a minute or two each; `ONLY=<name>` runs one door or object, and `REPORT=<file>` and
  `TRACE=<file>` write what happened.

## Quest performance notes

- The static kitchen is merged into one mesh per material, and the robot is one mesh per link. The
  claws' small parts and the wheels cast no shadow (each part that casts is drawn twice). A loose item
  of several meshes casts its live shadow through one shadow-only copy of its shape (the wine bottles:
  1 extra draw call, not 12). Measured in the browser at the start position, shadow pass included:
  about 220 draw calls from the robot's view and 250 from behind it. The scene is about 330k
  triangles (the kitchen 52k as drawn, loose items 129k, the robot 145k).
- The physics must take under 4 ms of each frame on the device that runs it: open `bench.html` there.
- On Quest: 1024 px shadow map, no extra point lights, a 90 Hz target refresh rate (72 Hz fallback),
  fixed foveation, and a comfort vignette while driving.
