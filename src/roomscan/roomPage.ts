/**
 * The laptop side of "build your own space" (room.html): a QR code for the phone, the photos coming
 * in, the room being built, then a link to drive in it. Talks to roomscan/server.mjs.
 */

import { COMPLETE } from './coverage';
import { drawMap, paintMap, type ScanMap } from './mapView';

const $ = <T extends HTMLElement = HTMLElement>(id: string) => document.getElementById(id) as T;
const show = (id: 'scan' | 'work' | 'ready' | 'failed') => {
  for (const k of ['scan', 'work', 'ready', 'failed']) $(k).hidden = k !== id;
};

/** the pipeline's stages (roomscan/pipeline/run.py), as the page names them */
const STAGES: [string, string][] = [
  ['queued', 'Waiting for the room before it'],
  ['model', 'Loading the 3D model'],
  ['3d', 'Working out the room in 3D'],
  ['room', 'Finding the floor, walls and worktops'],
  ['mesh', 'Building the room you will see'],
  ['save', 'Saving'],
];

interface SessionState {
  state: 'waiting' | 'uploading' | 'queued' | 'processing' | 'done' | 'failed';
  photos: number;
  room?: string;
  status?: { stage: string; percent: number; message: string; notes?: string[] } | null;
}

let session: { id: string; scanUrl: string } | null = null;
let publicBase = location.origin;
let timer = 0;

/** the map of the scan so far, drawn large while the photos come in */
let map: ScanMap | null = null;
let mapTimer = 0;
let mapFor: string | null = null;
async function pollMap(id: string) {
  clearTimeout(mapTimer);
  if (session?.id !== id) return;
  try {
    const got = (await (await fetch(`api/session/${id}/preview`)).json()) as { state: string; map: ScanMap | null };
    if (got.map && got.map.made !== map?.made) {
      map = got.map;
      $('qr-box').hidden = true;
      $('live').hidden = false;
      drawMap($<HTMLCanvasElement>('map'), map, paintMap(map), null, null);
    }
    $('map-msg').textContent = map
      ? `${Math.round(map.coverage * 100)}% of the floor filmed${map.coverage >= COMPLETE ? ': looks complete' : ': orange patches are not filmed yet'}`
      : got.state === 'paused'
        ? 'The map is paused while another room is built.'
        : got.state === 'failed'
          ? 'No map this time (the scan still works).'
          : got.state === 'off'
            ? ''
            : 'The map of the room appears after the first few photos.';
  } catch {}
  mapTimer = window.setTimeout(() => pollMap(id), 3000);
}

async function start() {
  clearTimeout(timer);
  show('scan');
  $('steps').hidden = false;
  $('receiving').hidden = true;
  $('scan-title').textContent = 'Scan this code with your phone';
  map = null;
  mapFor = null;
  clearTimeout(mapTimer);
  $('qr-box').hidden = false;
  $('live').hidden = true;
  $('map-msg').textContent = '';
  try {
    const info = await (await fetch('api/info')).json();
    publicBase = info.public || location.origin;
    const r = await fetch('api/session', { method: 'POST' });
    const body = await r.json();
    if (!r.ok) return fail(body.error ?? 'Could not start a scan.');
    session = body;
  } catch {
    return fail('Could not reach the room scanner. Is "npm run room" still running?');
  }
  $<HTMLImageElement>('qr').src = `api/session/${session!.id}/qr.svg`;
  (window as any).roomSession = session; // for the automated check (the same link is in the QR code on this screen)
  poll();
}

function fail(message: string) {
  show('failed');
  $('fail-msg').textContent = message;
}

async function poll() {
  if (!session) return;
  let s: SessionState;
  try {
    const r = await fetch(`api/session/${session.id}`);
    if (r.status === 404) return fail('This scan expired. Start again.');
    s = await r.json();
  } catch {
    timer = window.setTimeout(poll, 2000);
    return;
  }
  if (s.state === 'waiting' || s.state === 'uploading') {
    show('scan');
    if (s.state === 'uploading') {
      if (mapFor !== session.id) {
        mapFor = session.id;
        pollMap(session.id);
      }
      $('steps').hidden = true;
      $('receiving').hidden = false;
      $('scan-title').textContent = 'Walk slowly round the room';
      $('count').textContent = String(s.photos);
    }
  } else if (s.state === 'queued' || s.state === 'processing') {
    clearTimeout(mapTimer);
    show('work');
    const stage = s.status?.stage ?? 'queued';
    const at = Math.max(0, STAGES.findIndex(([k]) => k === stage));
    $('stages').innerHTML = '';
    STAGES.forEach(([k, label], i) => {
      if (k === 'queued' && stage !== 'queued') return;
      const li = document.createElement('li');
      li.textContent = label;
      li.className = i < at ? 'done' : i === at ? 'now' : '';
      $('stages').append(li);
    });
    $<HTMLElement>('bar').style.width = `${s.status?.percent ?? 0}%`;
    $('work-msg').textContent = `${s.photos} photos · ${s.status?.message ?? ''}`;
  } else if (s.state === 'done') {
    show('ready');
    const room = s.room!;
    $<HTMLAnchorElement>('drive').href = `./?room=${room}`;
    $('headset').textContent = `${publicBase}/?room=${room}`;
    $('notes').innerHTML = '';
    for (const n of s.status?.notes ?? []) {
      const li = document.createElement('li');
      li.textContent = n;
      $('notes').append(li);
    }
    listRooms();
    return;
  } else {
    listRooms();
    return fail(s.status?.message ?? 'Processing failed.');
  }
  timer = window.setTimeout(poll, s.state === 'processing' || s.state === 'queued' ? 1000 : 700);
}

/** earlier rooms: only on the computer running the server (the server refuses the public link) */
async function listRooms() {
  const r = await fetch('api/rooms').catch(() => null);
  if (!r || !r.ok) return;
  const { rooms } = (await r.json()) as { rooms: { id: string; created: number; photos: number; stage: string; message: string }[] };
  const list = $('room-list');
  list.innerHTML = '';
  $('rooms').hidden = rooms.length === 0;
  for (const room of rooms) {
    const row = document.createElement('div');
    row.className = 'room';
    const when = new Date(room.created).toLocaleString([], { dateStyle: 'medium', timeStyle: 'short' });
    const label = document.createElement('span');
    label.textContent = `${when} · ${room.photos} photos · ${room.stage === 'done' ? 'ready' : room.stage === 'failed' ? `failed: ${room.message}` : 'being built'}`;
    row.append(label);
    if (room.stage === 'done') {
      const a = document.createElement('a');
      a.href = `./?room=${room.id}`;
      a.textContent = 'Drive';
      row.append(a);
    }
    if (room.stage === 'done' || room.stage === 'failed') {
      const del = document.createElement('button');
      del.textContent = 'Delete';
      del.onclick = async () => {
        if (!del.classList.contains('sure')) {
          del.classList.add('sure');
          del.textContent = 'Delete for good?';
          return;
        }
        await fetch(`api/rooms/${room.id}`, { method: 'DELETE' });
        listRooms();
      };
      row.append(del);
    }
    list.append(row);
  }
}

$('again-ready').onclick = start;
$('again-failed').onclick = start;
start();
listRooms();

export {};
