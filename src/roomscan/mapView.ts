/**
 * Drawing the scan's map (preview.json from roomscan/pipeline/preview.py) and the coverage ring.
 * The map is painted once per new map into an image, then drawn turned and scaled as often as needed.
 */
import { SECTORS, type Ring } from './coverage';

export interface ScanMap {
  version: number;
  cell: number;
  x0: number;
  z0: number;
  nx: number;
  nz: number;
  /** one string per z row; per cell: '.' floor seen, '#' standing, 'W' wall, '?' gap, ' ' outside */
  rows: string[];
  /** where each photo of the map was taken: x, z (m) and facing (degrees clockwise from map up) */
  cams: [number, number, number][];
  coverage: number;
  compassOffsetDeg: number | null;
  made?: number;
  photosUsed?: number;
  photosTotal?: number;
}

const PX = 4; // image pixels per cell
const COLOURS: Record<string, string> = { '.': '#d8d3c6', '#': '#7a7f88', W: '#33363d' };
const ORANGE = '#F0561C';
const GREEN = '#43C463';

/** the map painted once, a few pixels per cell: floor, things, walls, hatched gaps and the path walked */
export function paintMap(map: ScanMap): HTMLCanvasElement {
  const c = document.createElement('canvas');
  c.width = map.nx * PX;
  c.height = map.nz * PX;
  const g = c.getContext('2d')!;
  for (let k = 0; k < map.nz; k++) {
    const row = map.rows[k] ?? '';
    for (let i = 0; i < map.nx; i++) {
      const ch = row[i];
      if (ch === '?') {
        g.fillStyle = 'rgba(240,86,28,0.45)';
        g.fillRect(i * PX, k * PX, PX, PX);
        // hatching: a diagonal stripe every few cells, so gaps read as gaps even without colour
        if ((i + k) % 3 === 0) {
          g.fillStyle = ORANGE;
          g.fillRect(i * PX, k * PX, PX, PX);
        }
      } else if (COLOURS[ch]) {
        g.fillStyle = COLOURS[ch];
        g.fillRect(i * PX, k * PX, PX, PX);
      }
    }
  }
  g.fillStyle = GREEN;
  for (const [x, z] of map.cams) {
    g.beginPath();
    g.arc(((x - map.x0) / map.cell) * PX, ((z - map.z0) / map.cell) * PX, PX * 0.8, 0, Math.PI * 2);
    g.fill();
  }
  return c;
}

/**
 * Draw the painted map into a canvas. `up` turns the map so that direction (degrees, map frame) points
 * up the screen (null: the map as it is). `facing` points the "you are here" arrow at the last photo's place.
 */
export function drawMap(canvas: HTMLCanvasElement, map: ScanMap, painted: HTMLCanvasElement, up: number | null, facing: number | null) {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth * dpr;
  const h = canvas.clientHeight * dpr;
  if (canvas.width !== w || canvas.height !== h) [canvas.width, canvas.height] = [w, h];
  const g = canvas.getContext('2d')!;
  g.setTransform(1, 0, 0, 1, 0, 0);
  g.clearRect(0, 0, w, h);
  const fit = up === null ? Math.min(w / map.nx, h / map.nz) : Math.min(w, h) / Math.hypot(map.nx, map.nz);
  const s = (fit * 0.94) / PX; // canvas pixels per image pixel
  g.translate(w / 2, h / 2);
  if (up !== null) g.rotate((-up * Math.PI) / 180);
  g.scale(s, s);
  g.translate((-map.nx * PX) / 2, (-map.nz * PX) / 2);
  g.imageSmoothingEnabled = false;
  g.drawImage(painted, 0, 0);
  const last = map.cams[map.cams.length - 1];
  if (last) {
    const [x, z, yaw] = last;
    g.translate(((x - map.x0) / map.cell) * PX, ((z - map.z0) / map.cell) * PX);
    g.rotate((((facing ?? yaw) * Math.PI) / 180));
    const r = (Math.min(w, h) * 0.07) / s;
    g.beginPath();
    g.moveTo(0, -r * 1.4);
    g.lineTo(r * 0.8, r * 0.8);
    g.lineTo(0, r * 0.3);
    g.lineTo(-r * 0.8, r * 0.8);
    g.closePath();
    g.fillStyle = '#fff';
    g.strokeStyle = ORANGE;
    g.lineWidth = r * 0.35;
    g.stroke();
    g.fill();
  }
}

/**
 * The ring of directions filmed, turned so the way the phone faces is at the top. Outer band: level,
 * inner band: the floor. Green filmed, grey not yet.
 */
export function drawRing(canvas: HTMLCanvasElement, ring: Ring, heading: number, pitch: number) {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth * dpr;
  if (canvas.width !== w || canvas.height !== w) [canvas.width, canvas.height] = [w, w];
  const g = canvas.getContext('2d')!;
  g.setTransform(1, 0, 0, 1, 0, 0);
  g.clearRect(0, 0, w, w);
  const R = w / 2;
  g.translate(R, R);
  g.fillStyle = 'rgba(27,29,33,0.7)';
  g.beginPath();
  g.arc(0, 0, R, 0, Math.PI * 2);
  g.fill();
  const step = (Math.PI * 2) / SECTORS;
  const bands: [boolean[], number, number][] = [
    [ring.level, R * 0.68, R * 0.95],
    [ring.floor, R * 0.36, R * 0.64],
  ];
  for (const [filled, r0, r1] of bands)
    for (let sct = 0; sct < SECTORS; sct++) {
      // sector s covers headings [s*15, s*15+15); the phone's heading is drawn at the top
      const a0 = (sct * 360) / SECTORS - heading;
      const t0 = ((a0 - 90) * Math.PI) / 180 + 0.02;
      g.beginPath();
      g.arc(0, 0, r1, t0, t0 + step - 0.04);
      g.arc(0, 0, r0, t0 + step - 0.04, t0, true);
      g.closePath();
      g.fillStyle = filled[sct] ? 'rgba(67,196,99,0.9)' : 'rgba(255,255,255,0.18)';
      g.fill();
    }
  // where the phone points: a marker at the top, on the band it is looking into
  const r = pitch < -25 ? R * 0.5 : R * 0.82;
  g.fillStyle = '#fff';
  g.beginPath();
  g.moveTo(0, -r - R * 0.14);
  g.lineTo(R * 0.09, -r + R * 0.06);
  g.lineTo(-R * 0.09, -r + R * 0.06);
  g.closePath();
  g.fill();
}

/** how long ago, in words */
export function ago(ms: number) {
  const s = Math.max(0, Math.round(ms / 1000));
  return s < 60 ? `${s} s ago` : `${Math.round(s / 60)} min ago`;
}
