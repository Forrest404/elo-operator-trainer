/**
 * The scan page's sense of what has been filmed: which way the camera points (from the motion
 * sensors), a ring of the directions filmed, the hint for what to do next, and the choice of the widest
 * back camera. Plain functions, so they are tested without a phone.
 */

/** map coverage from which the scan counts as complete (see roomscan/pipeline/preview.py) */
export const COMPLETE = 0.75;

const RAD = Math.PI / 180;

/**
 * Where the back camera points, from a deviceorientation event (degrees). Heading is clockwise from
 * the sensors' own "north" (any fixed direction does: the map lines itself up), pitch is up from level.
 * The back camera looks along the phone's -z: turned into the world by R = Rz(alpha) Rx(beta) Ry(gamma).
 */
export function cameraDirection(alpha: number, beta: number, gamma: number): { heading: number; pitch: number } {
  const [a, b, g] = [alpha * RAD, beta * RAD, gamma * RAD];
  const x = -Math.cos(a) * Math.sin(g) - Math.sin(a) * Math.sin(b) * Math.cos(g);
  const y = -Math.sin(a) * Math.sin(g) + Math.cos(a) * Math.sin(b) * Math.cos(g);
  const z = -Math.cos(b) * Math.cos(g);
  const heading = ((Math.atan2(x, y) / RAD) % 360 + 360) % 360;
  const pitch = Math.asin(Math.max(-1, Math.min(1, z))) / RAD;
  return { heading, pitch };
}

export type Band = 'level' | 'floor';
export const SECTORS = 24;

/** which way a pitch looks: level (within 25 degrees), down at the floor (25-70 down), or neither */
export function bandOf(pitch: number): Band | null {
  if (Math.abs(pitch) <= 25) return 'level';
  if (pitch < -25 && pitch >= -70) return 'floor';
  return null;
}

/** the directions filmed: 24 sectors of 15 degrees, level and floor */
export class Ring {
  readonly level = new Array<boolean>(SECTORS).fill(false);
  readonly floor = new Array<boolean>(SECTORS).fill(false);

  /** a photo taken this way: it covers its own sector and the one either side (a lens sees ~45 degrees or more) */
  mark(heading: number, pitch: number) {
    const band = bandOf(pitch);
    if (!band) return;
    const s = Math.floor((((heading % 360) + 360) % 360) / (360 / SECTORS));
    for (const d of [-1, 0, 1]) this[band][(s + d + SECTORS) % SECTORS] = true;
  }

  filled(band: Band) {
    return this[band].filter(Boolean).length / SECTORS;
  }

  /** the heading at the middle of the longest run not filmed yet (null when all is filmed) */
  emptiest(band: Band): number | null {
    const f = this[band];
    if (f.every(Boolean)) return null;
    if (!f.some(Boolean)) return 0;
    let best = -1;
    let bestLen = 0;
    for (let s = 0; s < SECTORS; s++) {
      if (f[s] || !f[(s - 1 + SECTORS) % SECTORS]) continue; // a run starts after a filmed sector
      let n = 0;
      while (n < SECTORS && !f[(s + n) % SECTORS]) n++;
      if (n > bestLen) [best, bestLen] = [s, n];
    }
    return ((best + bestLen / 2) * (360 / SECTORS)) % 360;
  }
}

/** what to do next, most important first */
export function hint(o: { ring: Ring; sensors: boolean; heading: number | null; coverage: number | null }): string {
  if (o.sensors) {
    if (o.ring.filled('floor') < 0.5) return 'Tilt the phone down to film the floor as well';
    if (o.ring.filled('level') < 0.8) {
      const to = o.ring.emptiest('level');
      if (to !== null && o.heading !== null) {
        const d = ((to - o.heading + 540) % 360) - 180;
        return Math.abs(d) > 135 ? 'Turn round: the other side is not filmed yet' : d > 0 ? 'Turn right: that side is not filmed yet' : 'Turn left: that side is not filmed yet';
      }
      return 'Turn to film the grey part of the ring';
    }
  } else if (o.coverage === null) return 'Turn slowly all the way round, then walk round the edges of the room';
  if (o.coverage === null) return 'Keep going: the map of the room comes in a few seconds';
  if (o.coverage < COMPLETE) return 'Walk towards the orange gaps on the map and film them';
  return 'Looks complete: press Finish';
}

export interface CameraInfo {
  deviceId: string;
  label: string;
}
export interface CameraProbe {
  zoom?: { min: number; max: number };
}

/**
 * The widest back camera: one named ultra wide (iPhone), or else the back camera that zooms out the
 * furthest, set to that zoom (Android often reaches its ultra-wide lens at zoom 0.5-0.6). null when it
 * cannot tell: the page then keeps the default back camera. `probe` opens a camera and reads what it can do.
 */
export async function pickWidest(cams: CameraInfo[], probe: (deviceId: string) => Promise<CameraProbe | null>): Promise<{ deviceId: string; label: string; zoom?: number } | null> {
  const back = cams.filter((c) => /back|rear|environment|facing back/i.test(c.label));
  if (!back.length) return null;
  const ultra = back.find((c) => /ultra\s*-?\s*wide/i.test(c.label));
  if (ultra) return { deviceId: ultra.deviceId, label: ultra.label, zoom: undefined };
  let best: { c: CameraInfo; min: number } | null = null;
  for (const c of back) {
    let p: CameraProbe | null = null;
    try {
      p = await probe(c.deviceId);
    } catch {
      p = null;
    }
    const min = p?.zoom?.min;
    if (typeof min === 'number' && Number.isFinite(min) && (!best || min < best.min)) best = { c, min };
  }
  if (!best || best.min >= 1) return null;
  return { deviceId: best.c.deviceId, label: best.c.label, zoom: best.min };
}
