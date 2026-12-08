# Photoreal, interactive kitchen (replaces kitchen.glb)

## Context
You want the trainer's kitchen to look as real as possible and behave like a real kitchen: cupboards and drawers that open, with mugs, bowls and plates inside. You keep a similar modern-apartment style. The Quest draws the kitchen live, so the realism comes from lighting computed once in Blender (Cycles) and saved into textures ("baked"), plus real scanned CC0 textures and models from Poly Haven. The layout stays where it is (counters, island, table, bin, sink, dish rack, robot start, drill zones), so the drill, scoring and physics tests still hold.

## Decisions
- **Lighting:** baked lightmaps on all fixed surfaces; reflections and lighting for moving things come from a 360° image of the finished kitchen rendered in Blender.
- **Style:** modern apartment as now (pale cabinets, oak, stone worktops, white tiles, daylight from the window), with real materials.
- **Moving parts physics: MuJoCo only (my call).** That covers the Mac mode and `?physics=mujoco`. In the standalone Rapier mode the doors stay shut as fixed parts. Two engines for articulated parts would double the work, and the Mac mode is where this is heading.
- Items inside cupboards are kind `item`: they're for realism and practice, not counted in the drill score. The drill's 5 trash + 4 dishes stay as they are.

## Steps (new branch `kitchen-v2` from `mac-physics`, after committing the Mac mode)

**1. Assets.** Add `blender/fetch_assets.py`, which downloads a fixed list from the Poly Haven API into `blender/assets/polyhaven/` (gitignored, CC0). It fetches about 10 texture sets at 2K (oak/laminate floor, oak veneer, marble worktop, plaster wall, subway tile, brushed steel, painted cabinet, fabric), one daylight HDRI for the window view, and models (potted plants, wooden bowls, cutting board, fruit, dining chair, tea set, ceiling lamp, wine bottles). Expect about **150–250 MB** downloaded and 60 GB free on disk. Mugs, plates, glasses, cans, cartons and similar simple shapes are modelled at real dimensions with these textures.

**2. Interactive kitchen in Blender** (`blender/build_kitchen.py`, `common.py`)
- Base cabinets become real boxes with shelves inside, not solid blocks. Their colliders are side panels, shelves and backs.
- Hinged doors: all base and wall cabinets, the fridge door, and the oven door (drops down). Sliding parts: the top drawer of each base unit and the freezer drawer.
- Each moving part is an object with extras `joint: hinge|slide`, pivot/axis, range, damping, and a soft magnetic catch near closed. Its colliders are `COL_*` children, including the handle bar so the claw can grip it.
- Contents (about 40 items, real masses): plates stacked, bowls, mugs and glasses in the wall cabinets; pans and a pot in the base cabinets; cutlery tray and tea towels in drawers; milk, juice, eggs and jars in the fridge; and extra decor on the counters.

**3. Physics** (`src/physics/sceneMeta.ts`, `mujoco/buildWorldXml.ts`, new `mujoco/mjParts.ts`, `ColliderLoader.ts`)
- `readSceneMeta` adds an `articulated` list.
- MuJoCo: each part becomes a world-attached body with a hinge or slide joint, limits, damping, and the catch as a spring that only acts near closed.
- Rapier: parts become fixed colliders in the closed position.
- Mac mode: the snapshot gains a `parts` array of joint positions (`protocol.ts`, `SimHost`, `RemoteSim`), and the headset poses the door nodes from it.

**4. Photoreal look**
- Blender: unique second UV for all fixed meshes, packed into a few atlases. Cycles bakes diffuse light (direct + bounced) into 2–4 lightmaps at 2048 px. Moving parts: fronts baked closed, insides baked part-open; cupboards baked with the doors left out; loose items left out of the bake.
- Blender: render a 360° image from the middle of the room for reflections and object lighting.
- Export: PBR materials (base colour, roughness, normal) at 1K–2K. Lightmaps are linked by extras and the second UV is exported.
- three.js (`src/main.ts`, `src/render/merge.ts`): keep `uv1` when merging, assign lightmaps, use the 360° image as the environment, and turn the live lights down to one shadow light for the robot and items. That avoids lighting things twice.
- Quest budget: at most 250 draw calls, 500k triangles and 40 MB for `kitchen.glb`. Report the actual numbers.

**5. Tests and checks**
- New MuJoCo tests:
  - A door left alone stays shut.
  - A push at the handle opens it past 60°, and it stops at its limit.
  - A drawer slides out to its stop.
  - Items on shelves stay put for 5 s.
  - The robot's claw grips a drawer handle and pulls it open. If the arm's "stuck" pause gets in the way, I'll report it.
- The existing 91 tests stay green, including the drill zones, plus a Mac-mode round trip for `parts`.
- The Mac simulator must still run in real time; report the share of one core used.
- Visual: Cycles reference renders, then desktop-browser screenshots of the same views. You see both side by side.
- On the Quest (you): frame rate and how it looks. I can't check that part.

## Not in scope
Breakable glass beyond the existing dish breakage, running water, appliances that switch on, and openable doors in Rapier mode.
