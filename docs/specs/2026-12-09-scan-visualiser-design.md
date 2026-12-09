# Room scan: a live view of what has been scanned

## Why

While someone films a room with the phone (`scan.html`), they see only the camera image and a photo count.
They find out whether the room came out whole about a minute after pressing Finish, on the laptop. The user
asked for a view that shows, while filming, what has been scanned and what still needs scanning, so a scan
is right the first time. They also asked for the phone to use its widest camera on its own.

## Goals

1. **Instant direction coverage on the phone.** A ring over the camera image shows which directions the
   phone has filmed, filling in with each photo kept. It reacts at once, from the phone's motion sensors.
2. **A map of the room so far, refreshed every ~10–15 s.** A top-down map built on the computer from the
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
- iPhone Safari asks permission for motion sensors, and only after a tap. The existing Start tap asks for
  it. Without the permission, the ring is filled from photo count alone (see below) and the map is fixed.
- Browsers don't report a lens's field of view. The widest camera is found from its name or its zoom range.

## Approaches considered

1. **Phone: instant direction coverage plus a map every ~10–15 s, on the phone and the laptop.** Works
   on iPhone and Android; the map lags a little. **Picked by the user.**
2. A map preview on the laptop only. Simpler, but the person filming has to look away from the phone.
3. A truly live 3D view on the phone using WebXR with ARCore. Real time, but Android only: iPhone Safari
   has no WebXR, and on iPhone it would need a native app.

## Design

### The preview worker (computer)

- New `roomscan/pipeline/preview.py <room folder>`: loads MapAnything once and keeps it loaded. In a loop,
  whenever at least 8 photos exist and at least 6 new ones have come in since the last map, it builds
  a map. It uses at most 16 photos: the newest 4, plus the rest spread evenly over all the earlier
  ones (so the map covers the whole walk, and the latest area is always in it). It writes
  `preview.json` into the room folder (temp file, then rename). It stops when told to (a `stop` file
  or its stdin closing) and exits.
- The map frame is computed as the final build does it: `level_room`, then `wall_direction` so the walls
  run along the map's axes, then the same phone-height scale guess. It is the same frame the final build
  would use, so the map looks like the room that comes out.
- The map is a grid of 8 cm cells, from `columns` and `free_floor`:
  - `.` floor seen
  - `#` something standing (top 0.05–1.3 m)
  - `W` wall or tall furniture (top > 1.3 m)
  - `?` gap: inside the room's outline but not seen (the outline is `fill_holes` of seen floor plus
    standing things, grown by 2 cells; specks of fewer than 3 cells are not shown)
  - a space: outside the room
- `preview.json`: `{version: 1, made, photosUsed, photosTotal, cell, x0, z0, nx, nz, rows: [string],
  cams: [[x, z, yawDeg]], coverage, compassOffsetDeg | null}`. `coverage` = seen floor / (seen floor + gaps).
  `cams` holds the photos used, in order, so the last one is the latest known position.
- **Compass to map.** With each photo, the phone sends the compass heading and pitch it had (headers
  `x-heading` and `x-pitch`). The server saves them in `images/headings.json`. The worker finds the offset
  between compass and map: the median of (compass heading − map yaw) over the photos used. That lets the
  phone turn the map so the way it faces is up. If there are no headings, `compassOffsetDeg` is null.

### The server

- The preview worker starts on a session's first photo. There is one at a time. It doesn't start if a
  final build is running or queued. When the build queue empties and a scan is still uploading, it
  starts then.
- It is stopped on Finish (before the scan joins the build queue), when the session expires, and when the
  server stops. The final build may start only once the worker has exited, so the two never hold the
  graphics memory together.
- `GET /api/session/<id>/preview` returns `preview.json`, or 204 when there isn't one yet. It also says
  whether the map is paused because another room is being built. Same access as the session status
  (knowing the session id), so the phone gets it through the public link.
- Photo uploads accept the optional `x-heading` and `x-pitch` headers (numbers; anything else is ignored).
- The worker's output goes to `preview.log` in the room folder. If it crashes, the scan carries on without
  a map. The phone shows "map unavailable"; nothing else changes.

### The phone page

- **Widest camera.** After camera permission, list the video inputs facing back:
  1. If a label matches "ultra wide" (iPhone: "Back Ultra Wide Camera"), use it.
  2. Otherwise open each back camera in turn. Read `getCapabilities().zoom`. Pick the one with the lowest
     minimum zoom, and set its zoom to that minimum (Android phones often reach the ultra-wide lens
     through zoom 0.5–0.6).
  3. If neither works, use `facingMode: environment` as today.

  The chosen lens shows in small text ("Ultra wide lens"), so a person knows. Remember the choice for
  that phone (localStorage, by label).
- **Motion sensors.** Request permission on the Start tap (iOS). Use the compass heading
  (`webkitCompassHeading` on iOS, `deviceorientationabsolute` on Android) and the camera's pitch, both
  corrected for holding the phone sideways (`screen.orientation.angle`).
- **The ring** sits bottom-left over the camera image, about 120 px. It has 24 sectors of 15°, in two
  bands:
  - outer band: level (camera within ±25° of horizontal)
  - inner band: floor (camera 25–70° down)

  A sector fills when a photo is kept while the camera points there. A marker shows where the phone
  points now. Without the motion permission, the ring shows only the photo count, and the hint says
  "turn slowly all the way round".
- **The map** sits top-right, about 140 px. Tap it to enlarge it; tap again to shrink it. It is drawn
  heads-up when the compass offset is known, otherwise fixed. It shows:
  - floor light, standing things dark, walls darker
  - gaps in orange hatching
  - the camera path as dots
  - "you are here" as an arrow at the last known position, pointing the way the phone faces now

  It shows "map in Ns…" before the first one arrives, and its age ("12 s ago"). It polls
  `/preview` every 3 s.
- **The hint line**, by priority:
  1. the floor band is under half filled → tilt down for the floor
  2. the level band is under 80% filled → turn towards the empty part of the ring
  3. the map coverage is under 85% → walk towards the orange gaps
  4. otherwise → "looks complete: press Finish"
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
