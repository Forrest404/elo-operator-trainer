# Fit the kitchen to the robot, and give everything a real weight

## Context
The kitchen was laid out before the robot was rebuilt from its CAD. The real robot is smaller and weaker than the old guess, so parts of the kitchen no longer suit it: some shelves are out of reach, some objects are wider than the claw, two aisles are too narrow, and the oven door swings below where the claw can go. Several objects are fixed in place with no weight at all, and the weights that exist are scattered through the build script.

You chose: keep it a normal home kitchen with the current layout, and fix only what the robot cannot use. Done means the simulated robot itself, in automated tests, clears the whole drill (5 trash, 4 dishes) and opens and closes every door and drawer.

## What the robot can do (measured with the arm's own solver, `src/robot/elo/reach.ts`)

| | Figure |
|---|---|
| Claw opening | 79 mm at most |
| Grip | 35–50 N at the pads; about 0.8 kg carried steadily, 2.5 kg briefly |
| Lowest the claw works | 0.35 m upright, 0.25 m leaning: nothing on the floor can be picked up |
| Claw pointing forward works between | 0.50 and 1.80 m (0.45 to 1.70 m leaning) |
| Claw pointing down works between | 0.35 and 1.40 m (0.25 to 1.25 m leaning) |
| Reach past the front of the base | 0.43 m upright, 0.55 m leaning (claw forward); 0.21 / 0.34 m (claw down) |
| Base | 0.55 m wide, 0.15 m tall; needs 0.58 m to turn with arms in, 1.2 m with arms out |

The first plan had wider figures, estimated before the solver was run. The rules and the changes below use the measured ones.

## Rules the kitchen will follow
Each rule becomes a test that reads the built kitchen, so a later change that breaks one fails.

1. **Grip width.** Every drill object has a place to grip no wider than 66 mm (the soda can, which must stay its real size) and can be gripped where it rests.
2. **Height.** Every handle is between 0.55 and 1.70 m. Every loose object rests between 0.40 and 1.65 m (floor furniture and the basket apart).
3. **Depth.** Every drill object starts within the claw's reach of an edge the robot can stand at, worked out from the solver for the way that object is gripped, with 5 cm to spare: about 0.50 m for one gripped from the side, 0.28 m for one gripped from above.
4. **Pull.** Every door and drawer opens with a steady pull of 25 N or less at its handle, about half of what the claw holds on a bar.
5. **Room.** Every route the robot needs is at least 0.80 m wide, with 1.2 m clear to turn in near the sink, bin, fridge, oven and table.
6. **Weight.** Every object the robot can touch has a real weight, from one table.

## Changes to the kitchen

| What | Today | After | Why |
|---|---|---|---|
| Toe kick (cabinets and island) | 0.10 m high | 0.17 m high, 0.17 m deep | The base slides 0.16 m under, so the claw reaches the back of the worktop and the sink |
| Door and drawer handles | Bar 30 mm off the front | 38 mm off the front | 14 mm of spare room behind the bar becomes 22 mm |
| Oven door | Drops down to 0.12 m | Hinged at the side, upright handle at 0.58 m | The claw cannot follow or lift a door that low. My call: see below |
| Freezer drawer handle | 0.42 m | Top of the drawer front, about 0.62 m | 0.42 m is at the edge of reach |
| Pots, pan, mixing bowls | On cupboard floors at 0.12 m | On a shelf at 0.42 m | Below reach today |
| Top shelf of wall cabinets | 1.80 m | 1.62 m (1.72 m, left empty, over the tall jars) | Out of reach at full lift |
| Island | 1.17 m from the back run | 0.10 m nearer the front wall: 1.27 m from the back run | The robot needs 1.2 m to turn with its arms out. A change to the layout I had said would stay: see below |
| Wall cabinet in the corner | Two doors, the first against the side wall | A fixed front over the corner (0.68 m), then one door | The robot cannot stand where it could reach a door in the corner; the base cabinets below already have a blind corner |
| Dining table and chairs | Chairs leave gaps of 0.31 and 0.34 m | Table 0.3 m nearer the front wall; chairs at its two ends and wall side; the island side left open | The robot can get to the table and past it |
| Mug | 82 mm wide | 66 mm | Wider than the claw today |
| Glass, apple, paper ball, banana peel | 74, 78, 70, 70 mm | 64, 66, 68, 60 mm | Rule 1 |
| Plate | Flat, 20 mm high, no way to get a finger under it | A 25 mm upright rim the claw pinches from above | Cannot be picked up off a table today |
| Takeaway box | 160 × 110 × 60 mm | 140 × 64 × 50 mm | No side fits the claw today |
| Drill objects | Some in the middle of the island | All within reach of an edge | Rule 3 |

Unchanged: worktops at 0.90 m, wall cabinets from 1.45 m, the room, the position of every cabinet, the sink, bin and fridge, and the drill itself.

## Weights
One file, `kitchen/objects.json`, holds each object's weight, surface friction and a note on where the figure comes from. The Blender script and the tests both read it.

| Object | Today | After |
|---|---|---|
| Paper ball | 10 g | 5 g (one crumpled A4 sheet) |
| Empty can, empty bottle, takeaway box, banana peel | 15, 30, 50, 30 g | 15, 25, 30, 60 g |
| Mug, glass, plate, bowl | 0.30, 0.25, 0.45, 0.35 kg | 0.33, 0.25, 0.55, 0.40 kg |
| Mixing bowl | 0.35 kg, cereal-bowl size | 0.9 kg, 24 cm |
| Jars | all 0.9 kg | by size: jam 0.55, yoghurt 0.5, pasta 1.1, rice 1.3 kg |
| Milk, juice, eggs, butter, pot, pan | 1.05, 1.05, 0.42, 0.25, 1.6, 1.1 kg | unchanged (already right) |
| Chair | 4.8 kg | 6 kg |
| Kettle, toaster, cutting board, fruit bowl, fruit, jug, cleaner, wine bottles, basket, small plant | fixed in place, no weight (the fruit cannot even be touched) | loose: 1.0, 1.6, 1.3, 0.9, 0.15 each, 0.8, 0.8, 1.25 each, 1.5, 2.5 kg |
| Oven door, freezer drawer, fridge door, drawers | 6.5, 2.6, 9, 2.6 kg | 9, 7, 12 (with the bottles in it), 3–4.5 kg by contents |

The large floor plant stays fixed. Unused bounce numbers are deleted: the physics setup has no per-object bounce.

## Steps
Work goes on a new local branch `robot-kitchen` off `kitchen-v2`, in its own folder. Each step is one commit with its tests passing.

1. **Write this design** to `docs/specs/2026-12-09-robot-fit-kitchen-design.md`.
2. **Measure the robot.** `src/robot/elo/reach.ts` runs the real arm solver (`src/robot/elo/kinematics.ts`) over lift and lean: how far the claw gets at each height, pointing forward and down. The rule tests call it directly, so the figures cannot go stale; `tests/EloReach.test.ts` pins them.
3. **Rule tests first.** `tests/KitchenFit.test.ts` reads `public/assets/kitchen.glb` through `readSceneMeta` (`src/physics/sceneMeta.ts`) and checks rules 1–6. It fails on today's kitchen; that is the list of what to fix.
4. **Weights table.** Add `kitchen/objects.json`; `blender/build_kitchen.py` takes every mass and friction from it (today about 20 separate numbers in `dyn(...)`, `part_root(...)` and `drawer(...)`).
5. **Rebuild the kitchen.** Apply the changes table in `blender/build_kitchen.py`: `KICK` heights, `pull_bar`, a side-hinged oven door, the freezer handle, shelf heights, the table and chairs, new `plate`, `mug`, `glass` and takeaway shapes, loose versions of the fixed objects with colliders. Then `check_overlaps.py` must print `OVERLAPS 0`.
6. **Tune the pulls.** Set each part's catch, damping and friction so rule 4 holds with the new weights (`tests/MjParts.test.ts` already pulls each kind of part with a set force).
7. **The robot opens everything.** Generalise the existing fridge test (`tests/MjParts.test.ts:174`, where the claw grips the handle and the robot backs away) into one routine, run on all 28 doors and drawers: open most of the way, then close until it catches.
8. **The robot clears the drill.** For each of the 9 drill objects: drive up, grip, carry, release over the bin, sink or rack; `CleanupTask` must then count 5 of 5 and 4 of 4.
9. **Weight checks.** A 20 N push slides the paper ball, the can and the mug but not a chair; the robot driving into a chair is slowed by it and a paper ball is not.
10. **Bake and look.** `blender/bake_kitchen.py` re-bakes the lighting; I compare screenshots from the robot's view and from behind in headless Chrome against today's, and check the hidden-items logic (`src/render/stowed.ts`) still works.
11. **Budgets and notes.** Size test (500k triangles, 40 MB), draw calls, `bench.html`; update the tests that pin old numbers (mug weight, zones, forces), `README.md`, `docs/DEVELOPING.md` and my notes.

## Calls I made that you may want to change
- **The island moved 0.10 m.** I had said its position would stay. At 1.17 m from the back run the robot could not turn with its arms out between them.
- **Oven door hinged at the side.** Side-opening ovens exist, and it keeps the layout. The alternative that keeps a drop-down door is moving the oven into a tall unit at chest height, which changes the layout.
- **Plates get an upright rim.** A flat dinner plate lying on a table cannot be picked up by this claw. The alternative is to leave plates out of the drill.
- **Things dropped on the floor stay lost**, as now. The real robot cannot reach the floor.
- **Stored items** (in cupboards and the fridge) are moved into reach and given real weights, but only the 9 drill objects are guaranteed grippable. You did not ask for taking out and putting away to be proven.
- **Chairs** get a real weight and a test, but no test of the robot moving one out of the way.

## Risks
- **Draw calls.** The view from behind is at 255 against a 250 guideline, and each newly loose object adds one or two. If it passes about 265, the least useful stay fixed, in this order: wine bottles, jug, toaster, basket.
- **Physics cost.** About 15 more loose bodies on 120. It is far inside the budget on the Mac; the headset itself is still unmeasured.
- **The robot-driven tests** may show a rule number is too tight (for example a door the claw can reach but not swing past the base). Then the kitchen changes again, not the test.
- **The lighting bake** is slow and has only been run on this Mac.

## Rules I am keeping
- Local commits as Forrest only. No push and no deploy until you ask.
- `.blend` files and anything else Blender writes are scanned for the home-folder name and never committed.
- The other local branch, `cad-robot`, is not pushed.

## Changed while building

- The corner wall cupboard has a fixed front where the robot cannot stand to reach a door, so the
  kitchen has 27 doors and drawers, not 28. Its plates and bowls moved to the cupboard's other half.
- The basket moved out of the fridge door's swing (it stood where the robot backs up to open it).
- The mug's handle is turned away from where the robot comes at it, and the takeaway box stands with
  its long side pointing away from the table's edge, so the claw closes across its 64 mm width.
- The checks on weight push a chair low (10 cm up), where the robot's base would meet it. Pushed at its
  middle, a chair tips rather than slides, as a real one does.
- Eight pins in each claw were drawn as part of the wrist and stayed in the air when the claw closed
  (the user spotted it while this was being built); each now moves with the part it is fastened in.

