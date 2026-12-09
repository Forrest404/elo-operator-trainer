# Room scan: a live view of what has been scanned

## Why

While someone films a room with the phone (`scan.html`), they see only the camera image and a photo count.
They find out whether the room came out whole about a minute after pressing Finish, on the laptop. The user
asked for a view that shows, while filming, what has been scanned and what still needs scanning, so a scan
is right the first time. They also asked for the phone to use its widest camera on its own.

## Goals

1. **Instant direction coverage on the phone.** A ring over the camera image shows which directions the
   phone has filmed, filling in with each photo kept. It reacts at once, from the phone's motion sensors.
2. **A map of the room so far, refreshed every ~15–30 s.** A top-down map built on the computer from the
   photos received so far: floor seen, things standing, walls, the gaps inside the room not seen yet, and
   where the phone has been. Shown small on the phone (tap to enlarge) and large on the laptop page.
3. **The widest back camera, picked automatically** (the ultra-wide lens where the phone has one).
4. **A one-line hint** on the phone saying what to do next ("tilt down to film the floor", "turn round:
   the far side isn't filmed yet", "the map shows a gap: walk over there").

## Non-goals

- A 3D view per camera frame, or anything drawn over the camera image in AR.
- A native app. It stays a web page that works on iPhone (Safari) and Android (Chrome).
- Tracking where the phone is from its sensors. Position comes only from the map, which lags.
- Changing the final room build. The map is a preview, and the final build still uses all the photos.

## Anti-goals (a failure even if it works)

- Filming or uploads get slower. The phone keeps its ~0.6 s photo rhythm, whatever the map is doing.
- The final room build waits on, or runs short of memory because of, the preview.
- The view tells someone the room is covered when it isn't. Gaps must be shown as gaps, not as blank.
- Finish gets blocked. The view advises; the user decides when they're done.

## Constraints (measured 2026-12-09 on this Mac, M4 Pro, 24 GB)

- MapAnything with the model already loaded: 16 photos take 7.5–8 s and 24 photos take 12.7 s. Graphics
  memory peaks around 8.8 GB. The final build of 48 photos takes about a minute.
- Only one model job runs at a time. A preview and the final build of the same scan never run together.
  While another room is being built, there is no map; the ring and hints still work.
- Loading the model takes about 50 s (most of it building the image encoder), longer than a whole walk.
  So it is loaded once, when `npm run room` starts, and kept (about 5 GB while the scanner runs).
- iPhone Safari asks permission for motion sensors, and only after a tap. The existing Start tap asks for
  it. Without the permission, there is no ring and the map is drawn fixed (north up).
- Browsers don't report a lens's field of view. The widest camera is found from its name or its zoom range.

## Approaches considered

1. **Phone: instant direction coverage plus a map every ~20 s, on the phone and the laptop.** Works
   on iPhone and Android; the map lags a little. **Picked by the user.**
2. A map preview on the laptop only. Simpler, but the person filming has to look away from the phone.
3. A truly live 3D view on the phone using WebXR with ARCore. Real time, but Android only: iPhone Safari
   has no WebXR, and on iPhone it would need a native app.

## Design

### The worker (computer)

- `roomscan/pipeline/worker.py` is started by the server when `npm run room` starts. It loads MapAnything
  once, says `{"ready": true}` on stdout, and then does what the server sends on stdin, one JSON line at a
  time, one job at a time:
  - `{"map": "<room folder>"}`: map that scan while it is filmed, until told otherwise; `{"map": null}`
    stops mapping.
  - `{"build": "<room folder>"}`: stop mapping, build the room with the loaded model, reply
    `{"built": "<room folder>", "ok": true|false}`.

  Because one process does both, a map and a build never hold the graphics memory together, and builds no
  longer load the model (about 45 s faster). A map can't be stopped once it runs, so a Finish during one
  waits for it (15–35 s). To make that rarer, the worker rests 8 s after each map, and 30 s after a map
  that says the room looks complete (Finish is likely next). The graphics cache is emptied before a build. A job's output goes to `preview.log` or `run.log` in the room
  folder; the worker's own to `worker.log`. It exits when its stdin closes.
- A map is made whenever at least 8 photos exist and 6 new ones have come in (`preview.map_once`); a map
  that fails is tried again only once 6 more have come. It uses
  up to 24 photos: the newest 4, and the rest spread over the directions filmed (12 sectors of 30°, floor
  shots in a group of their own, taken in turn), or spread over the walk when there are no headings. 24
  photos take about 14 s (26 s on a busy machine); with 16 the gaps came out too large to be useful.
- The map frame is the final build's: `level_room` (floor, up, scale), then `wall_direction`, so the walls
  run along the map's axes. It is not given the final build's quarter turn, so the laptop map and the
  built room may be turned 90° from each other.
- The map is a grid of 8 cm cells, from `columns` of the most confident 90% of points:
  - `.` floor seen
  - `#` something standing (top 0.05–1.3 m)
  - `W` wall or tall furniture (top > 1.3 m)
  - `?` gap: a part of the room not seen yet (below)
  - a space: outside the room
- **Gaps.** The map looks 1.2 m beyond what was seen and beyond every place the phone has been. From
  where the phone has been, flood out through every cell that is not a wall (walls grown by 2 cells, so
  the flood doesn't leak through holes in them). Unseen cells the flood reaches are gaps, if the patch
  is at least 3×3 cells somewhere and 12 cells in all. So an unfilmed corner is a gap, and so is the far
  half of a room the phone hasn't turned to, or the floor round a phone standing past what it filmed.
- **Closed or not.** The same flood with walls grown by 6 cells (which shuts doorways up to about 1 m)
  says whether the filmed walls close the room round the phone. In a closed room, gaps are only looked
  for inside it, not out through a doorway. A room that isn't closed shows at most 70% coverage, so it
  is never called complete; an open-plan space never is, and its user presses Finish when they judge.
- `preview.json`: `{version: 1, made, photosUsed, photosTotal, seconds, cell, x0, z0, nx, nz,
  rows: [string], cams: [[x, z, yawDeg]], coverage, closed, compassOffsetDeg | null}`. `coverage` = seen floor /
  (seen floor + gaps).
- **Heading to map.** With each photo, the phone sends its heading and pitch (headers `x-heading` and
  `x-pitch`). The heading is in the motion sensors' own frame, not true north: the map only needs the
  offset between the two, which is the mean of (heading − map yaw) over the photos used, worked out again
  from those within 30° of it. No headings: `compassOffsetDeg` is null.

### The server

- The newest scan still filming gets the maps. There are none while a room is built or waiting to be.
- On Finish, mapping that scan stops before its build is sent.
- `GET /api/session/<id>/preview` returns `{state, map}`, where `state` is one of `off`, `starting`,
  `loading` (the model is still loading), `waiting` (not enough photos yet), `working`, `paused` (another
  room is being built) or `failed`. Same access as the session status, so the phone gets it through the
  public link.
- Photo uploads accept the optional `x-heading` and `x-pitch` headers. They are saved in
  `images/headings.json` (heading taken mod 360; pitch outside ±90° is dropped; anything else is ignored).
- A worker that dies is started again. A build it was doing fails ("stopped"), and the next room is built.
  If it dies twice without ever getting ready, it is given up: maps say `failed` and rooms fail with "the
  3D model could not be loaded". A build running over 30 min is stopped by restarting the worker.

### The phone page

- **Widest camera.** After camera permission, list the video inputs facing back:
  1. If a label matches "ultra wide" (iPhone: "Back Ultra Wide Camera"), use it.
  2. Otherwise open each back camera in turn. Read `getCapabilities().zoom`. Pick the one with the lowest
     minimum zoom, and set its zoom to that minimum (Android phones often reach the ultra-wide lens
     through zoom 0.5–0.6).
  3. If neither works, use `facingMode: environment` as today.

  The chosen lens shows in small text ("Ultra wide lens"), so a person knows. Remember the choice for
  that phone (localStorage, by label).
- **Motion sensors.** Request permission on the Start tap (iOS). From `deviceorientation` (alpha, beta,
  gamma), turn the back camera's direction (−z) into the world: its heading (clockwise, in the sensors'
  own frame, which the map lines itself up with) and its pitch. This works however the phone is held.
- **The ring** sits bottom-left over the camera image, about 120 px. It has 24 sectors of 15°, in two
  bands:
  - outer band: level (camera within ±25° of horizontal)
  - inner band: floor (camera 25–70° down)

  A sector fills when a photo is kept while the camera points there. A marker shows where the phone
  points now. Without the motion permission there is no ring, and the hints go by the map alone.
- **The map** sits top-right, about 140 px. Tap it to enlarge it; tap again to shrink it. It is drawn
  heads-up when the compass offset is known, otherwise fixed. It shows:
  - floor light, standing things dark, walls darker
  - gaps in orange hatching
  - the camera path as dots
  - "you are here" as an arrow at the last known position, pointing the way the phone faces now

  It shows "map after N more photos" or "map coming…" before the first one arrives, then the coverage and
  its age ("62% · 12 s ago"). It polls
  `/preview` every 3 s.
- **The hint line**, by priority:
  1. the floor band is under half filled → tilt down for the floor
  2. the level band is under 80% filled → turn towards the empty part of the ring
  3. no map yet → keep going round
  4. the map coverage is under 75% → walk towards the orange gaps
  5. otherwise → "looks complete: press Finish"

  75%: a complete walk of the test kitchen comes out at about 80% (what is under furniture never shows).
- Finish is never blocked.

### The laptop page

While photos come in, the card shows the map large next to the photo count, with coverage as a percentage
and the hint for what's missing. The map is fixed (not heads-up), with the phone's last position and
heading.

## Testing

- pytest: the map of a made-up room with one area left out shows `?` cells there and coverage below 1. A
  complete room shows coverage near 1. The map frame matches the final build's frame on the same points.
  The compass offset comes back from synthetic headings.
- Server tests with a fake worker: it starts on the first photo; it is stopped before the build starts on
  Finish; it doesn't start while another room is building; `/preview` returns 204, then the map; the
  heading headers are saved, and junk values are ignored.
- Phone-page logic as unit tests, with sensors and `mediaDevices` stubbed: the camera choice (by label, by
  zoom, fallback), filling the ring from heading and pitch, the hint priorities.
- A headless full check with the fake camera. Fake orientation events are injected as the walk turns. The
  ring fills, the map appears on both pages within ~20 s, and Finish still builds the room.
- A real phone (iPhone or Android) is the user's test: lens choice, compass, and how the map reads while
  walking.

## Left to the builder

The exact look (colours from the existing pages: dark #1b1d21, orange #F0561C, green #43C463), the ring
and map sizes, the hint wording, and the polling details, within the numbers above.

## Measured (2026-12-09)

- Headless full check with the rendered kitchen walk and fake sensors: the first map appears on the phone
  and the laptop about 25 s after Start (the model was already loaded), then every ~25 s on a busy machine.
  The room builds in 52 s after Finish.
- **The ultra-wide lens builds better rooms.** The same kitchen walk rendered at 108° across instead of 69°:
  worktop tops at 0.86 m instead of 0.98 m (true 0.9), the scan's own scale right (no phone-height guess
  needed), 253 physics boxes instead of 911, straighter walls and less clutter.
- Two real scans of a small cluttered bedroom failed with "no floor found": the floor was hidden under a
  bed, bags and clothes, so no plane caught it. Up now comes from a filmed ceiling when there is one, and
  the floor is where the room's points start. A floor plane is passed over for that only when 12% or more
  of the scan lies well below it (a bed in a small room gives about 20%; reflections in a shiny floor and
  stray points 4–8%). The scan's own scale stands when the phone (1.15–1.5 m) or the ceiling (2.2–3.2 m)
  is at a believable height; only when both look wrong does the ceiling set it, so a high ceiling in an
  old flat leaves a right-sized room alone. Those scans still fail ("not enough free floor"): their 3D result is smeared, and the map would
  have shown it as mostly orange.
