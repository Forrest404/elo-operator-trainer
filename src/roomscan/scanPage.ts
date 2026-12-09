/**
 * The phone side of "build your own space" (scan.html, opened from the QR code): films the room with
 * the back camera, keeps the sharpest frame of every ~0.6 s, and sends each one straight to the room
 * server with the session's token. Finish works once there are enough photos.
 *
 * While filming it shows what has been filmed: a ring of the directions the camera has pointed (from the
 * motion sensors, at once), a map of the room so far from the computer (every ~15 s), and a hint for
 * what to do next. It uses the phone's widest back camera.
 */
import { cameraDirection, hint, pickWidest, Ring, type CameraProbe } from './coverage';
import { ago, drawMap, drawRing, paintMap, type ScanMap } from './mapView';

const MIN_PHOTOS = 20;
const MAX_PHOTOS = 200;
/** one photo is kept from each window this long: the sharpest frame in it (ms) */
const WINDOW_MS = 600;
/** frames looked at in each window */
const LOOKS = 3;
/** the photo's long side (px); the 3D step works at 518 */
const LONG_SIDE = 1920; // the photos paint the room: as sharp as the camera gives

const $ = <T extends HTMLElement = HTMLElement>(id: string) => document.getElementById(id) as T;
const params = new URLSearchParams(location.search);
const sid = params.get('s') ?? '';
const token = params.get('t') ?? '';

let sent = 0;
let busy = false;
let finishing = false;
let stopped = false;
const queue: { blob: Blob; dir: { heading: number; pitch: number } | null }[] = [];

// ---- which way the camera points
const ring = new Ring();
let dir: { heading: number; pitch: number } | null = null;
function listenToSensors() {
  const on = (e: DeviceOrientationEvent) => {
    if (e.alpha === null || e.beta === null || e.gamma === null) return;
    dir = cameraDirection(e.alpha, e.beta, e.gamma);
  };
  window.addEventListener('deviceorientation', on);
}
/** iPhone asks for the motion sensors; it has to be asked straight from the tap on Start */
function askForSensors(): Promise<void> {
  const DOE = (window as any).DeviceOrientationEvent;
  const asked: Promise<string> = typeof DOE?.requestPermission === 'function' ? DOE.requestPermission().catch(() => 'denied') : Promise.resolve('granted');
  return asked.then((a) => {
    if (a === 'granted') listenToSensors();
  });
}

// ---- the map from the computer
let map: ScanMap | null = null;
let painted: HTMLCanvasElement | null = null;
let mapState = 'waiting';
async function pollMap() {
  if (stopped) return;
  try {
    const r = await fetch(`api/session/${sid}/preview`);
    if (r.ok) {
      const got = (await r.json()) as { state: string; map: ScanMap | null };
      mapState = got.state;
      if (got.map && got.map.made !== map?.made) {
        map = got.map;
        painted = paintMap(map);
      }
    }
  } catch {}
  setTimeout(pollMap, 3000);
}

function mapNote(): string {
  if (map) return `${Math.round(map.coverage * 100)}% · ${ago(Date.now() - (map.made ?? Date.now()))}`;
  if (mapState === 'paused') return 'map paused: another room is being built';
  if (mapState === 'failed') return 'map unavailable';
  if (mapState === 'off') return '';
  return sent < 8 ? `map after ${8 - sent} more photos` : 'map coming…';
}

/** redraw the ring, map and hint, ~10 times a second */
function drawLoop() {
  if (stopped) return;
  const portrait = innerWidth < innerHeight;
  $('top').textContent = portrait ? 'Turn the phone sideways' : hint({ ring, sensors: !!dir, heading: dir?.heading ?? null, coverage: map?.coverage ?? null });
  $('ring').hidden = !dir;
  if (dir) drawRing($<HTMLCanvasElement>('ring'), ring, dir.heading, dir.pitch);
  $('map-box').hidden = mapState === 'off';
  if (map && painted) {
    // turn the map so the way the phone faces is up, once the computer knows how its headings line up
    const off = map.compassOffsetDeg;
    const facing = dir && off !== null ? (dir.heading - off + 360) % 360 : null;
    drawMap($<HTMLCanvasElement>('map'), map, painted, facing, facing);
  }
  $('map-note').textContent = mapNote();
  setTimeout(() => requestAnimationFrame(drawLoop), 100);
}

// ---- the widest back camera
async function openWidest(): Promise<{ stream: MediaStream; lens: string }> {
  const size = { width: { ideal: 1920 }, height: { ideal: 1080 } };
  let stream = await navigator.mediaDevices.getUserMedia({ video: { facingMode: { ideal: 'environment' }, ...size }, audio: false });
  try {
    const cams = (await navigator.mediaDevices.enumerateDevices()).filter((d) => d.kind === 'videoinput').map((d) => ({ deviceId: d.deviceId, label: d.label }));
    const current = stream.getVideoTracks()[0];
    const currentId = current.getSettings().deviceId;
    const probe = async (id: string): Promise<CameraProbe | null> => {
      if (id === currentId) return { zoom: (current.getCapabilities?.() as any)?.zoom };
      // one camera open at a time: some phones can't open two
      stream.getTracks().forEach((t) => t.stop());
      const s = await navigator.mediaDevices.getUserMedia({ video: { deviceId: { exact: id } }, audio: false });
      const zoom = (s.getVideoTracks()[0].getCapabilities?.() as any)?.zoom;
      s.getTracks().forEach((t) => t.stop());
      return { zoom };
    };
    const remembered = localStorage.getItem('elo.scan.camera');
    let pick = remembered ? JSON.parse(remembered) : null;
    if (!pick || !cams.some((c) => c.label === pick.label)) pick = await pickWidest(cams, probe);
    else pick.deviceId = cams.find((c) => c.label === pick.label)!.deviceId;
    if (pick) {
      localStorage.setItem('elo.scan.camera', JSON.stringify({ label: pick.label, zoom: pick.zoom }));
      if (pick.deviceId !== currentId || current.readyState === 'ended') {
        stream.getTracks().forEach((t) => t.stop());
        stream = await navigator.mediaDevices.getUserMedia({ video: { deviceId: { exact: pick.deviceId }, ...size }, audio: false });
      }
      if (pick.zoom) await stream.getVideoTracks()[0].applyConstraints({ advanced: [{ zoom: pick.zoom } as any] }).catch(() => {});
      return { stream, lens: /ultra/i.test(pick.label) ? 'ultra wide lens' : pick.zoom ? `widest lens (${pick.zoom}×)` : 'main camera' };
    }
  } catch {
    // whatever went wrong, the default back camera will do
  }
  if (stream.getVideoTracks()[0]?.readyState !== 'live') stream = await navigator.mediaDevices.getUserMedia({ video: { facingMode: { ideal: 'environment' }, ...size }, audio: false });
  return { stream, lens: 'main camera' };
}

function end(title: string, msg: string) {
  stopped = true;
  for (const id of ['video', 'hud', 'top', 'ring', 'map-box', 'lens']) $(id).hidden = true;
  $('end').hidden = false;
  $('end-title').textContent = title;
  $('end-msg').textContent = msg;
  const v = $<HTMLVideoElement>('video');
  (v.srcObject as MediaStream | null)?.getTracks().forEach((t) => t.stop());
}

/** how sharp a frame is: the spread of a Laplacian over a small grey copy */
function sharpness(ctx: CanvasRenderingContext2D, w: number, h: number) {
  const d = ctx.getImageData(0, 0, w, h).data;
  const g = new Float32Array(w * h);
  for (let i = 0; i < w * h; i++) g[i] = 0.299 * d[i * 4] + 0.587 * d[i * 4 + 1] + 0.114 * d[i * 4 + 2];
  let sum = 0;
  let sq = 0;
  let n = 0;
  for (let y = 1; y < h - 1; y++)
    for (let x = 1; x < w - 1; x++) {
      const i = y * w + x;
      const l = 4 * g[i] - g[i - 1] - g[i + 1] - g[i - w] - g[i + w];
      sum += l;
      sq += l * l;
      n++;
    }
  return sq / n - (sum / n) ** 2;
}

async function upload() {
  if (busy) return;
  busy = true;
  while (queue.length && !stopped) {
    const { blob, dir: d } = queue[0];
    const headers: Record<string, string> = { 'x-token': token, 'content-type': 'image/jpeg' };
    if (d) [headers['x-heading'], headers['x-pitch']] = [d.heading.toFixed(1), d.pitch.toFixed(1)];
    let ok = false;
    for (let attempt = 0; attempt < 3 && !ok; attempt++) {
      try {
        const r = await fetch(`api/session/${sid}/photo`, { method: 'POST', body: blob, headers });
        if (r.ok) {
          sent = (await r.json()).photos;
          ok = true;
        } else if (r.status === 429) {
          queue.length = 0;
          $('tip').textContent = 'that is plenty: press Finish';
          ok = true;
        } else if (r.status === 404 || r.status === 403 || r.status === 409) {
          return end('This scan has ended', (await r.json().catch(() => ({}))).error ?? 'Start again from the computer.');
        } else await new Promise((res) => setTimeout(res, 800));
      } catch {
        await new Promise((res) => setTimeout(res, 1000));
      }
    }
    queue.shift();
    $('count').textContent = String(sent);
    $<HTMLButtonElement>('finish').disabled = sent < MIN_PHOTOS;
    if (sent < MIN_PHOTOS) $('tip').textContent = `photos · ${MIN_PHOTOS - sent} more before you can finish`;
    else if (sent < MAX_PHOTOS) $('tip').textContent = 'photos · keep going round, then Finish';
  }
  busy = false;
}

async function film() {
  $('intro-msg').textContent = '';
  if (!sid || !token) return ($('intro-msg').textContent = 'This link is incomplete: scan the code on the computer again.');
  if (!navigator.mediaDevices?.getUserMedia) return ($('intro-msg').textContent = 'This browser cannot use the camera here. Open the link in Safari or Chrome.');
  const sensors = askForSensors();
  let stream: MediaStream;
  let lens: string;
  try {
    ({ stream, lens } = await openWidest());
  } catch (e) {
    return ($('intro-msg').textContent = `The camera did not open (${(e as Error).name}). Allow the camera for this page and press Start again.`);
  }
  const video = $<HTMLVideoElement>('video');
  video.srcObject = stream;
  await video.play();
  $('intro').hidden = true;
  for (const id of ['video', 'hud', 'top', 'lens']) $(id).hidden = false;
  $('lens').textContent = lens;
  await sensors;
  pollMap();
  drawLoop();
  $('tip').textContent = `photos · ${MIN_PHOTOS} before you can finish`;
  (navigator as any).wakeLock?.request('screen').catch(() => {});
  capture(video);
}

async function capture(video: HTMLVideoElement) {
  const small = document.createElement('canvas');
  small.width = 160;
  small.height = 90;
  const sctx = small.getContext('2d', { willReadFrequently: true })!;
  const big = document.createElement('canvas');
  const bctx = big.getContext('2d')!;

  while (!stopped && !finishing) {
    // look at a few frames, keep the sharpest
    let best = -1;
    let at: typeof dir = null;
    for (let k = 0; k < LOOKS; k++) {
      await new Promise((r) => setTimeout(r, WINDOW_MS / LOOKS));
      const vw = video.videoWidth;
      const vh = video.videoHeight;
      if (!vw) continue;
      small.height = Math.round((160 * vh) / vw);
      sctx.drawImage(video, 0, 0, small.width, small.height);
      const s = sharpness(sctx, small.width, small.height);
      if (s > best) {
        best = s;
        const f = Math.min(1, LONG_SIDE / Math.max(vw, vh));
        big.width = Math.round(vw * f);
        big.height = Math.round(vh * f);
        bctx.drawImage(video, 0, 0, big.width, big.height);
        at = dir;
      }
    }
    if (best < 0 || sent + queue.length >= MAX_PHOTOS || finishing) continue;
    const blob = await new Promise<Blob | null>((r) => big.toBlob(r, 'image/jpeg', 0.85));
    if (!blob) continue;
    queue.push({ blob, dir: at });
    if (at) ring.mark(at.heading, at.pitch);
    $('flash').classList.add('on');
    requestAnimationFrame(() => $('flash').classList.remove('on'));
    upload();
  }
}

async function finish() {
  finishing = true;
  $<HTMLButtonElement>('finish').disabled = true;
  $('tip').textContent = 'sending the last photos…';
  while (queue.length || busy) await new Promise((r) => setTimeout(r, 200));
  if (stopped) return;
  try {
    const r = await fetch(`api/session/${sid}/finish`, { method: 'POST', headers: { 'x-token': token } });
    if (!r.ok) {
      finishing = false;
      $('tip').textContent = (await r.json()).error ?? 'could not finish';
      $<HTMLButtonElement>('finish').disabled = sent < MIN_PHOTOS;
      capture($<HTMLVideoElement>('video'));
      return;
    }
  } catch {
    finishing = false;
    $<HTMLButtonElement>('finish').disabled = false;
    $('tip').textContent = 'no connection: press Finish again';
    return;
  }
  end('Done', `${sent} photos sent. Look at your computer: your room is being built.`);
}

$('start').onclick = film;
$('map').onclick = () => $('map-box').classList.toggle('big');
$('finish').onclick = finish;

export {};
