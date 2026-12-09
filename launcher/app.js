// The launch page's buttons and live status. Everything real happens in server.mjs.
'use strict';

const $ = (sel, root = document) => root.querySelector(sel);
const cards = [...document.querySelectorAll('.way[data-mode]')].filter((c) => c.dataset.mode !== 'web');
const labels = new Map(cards.map((c) => [c, $('.go', c).textContent]));
const BUSY = ['starting', 'waiting'];

const HEADSET = {
  connected: ['good', 'Headset: connected'],
  unauthorized: ['warn', 'Headset: allow USB debugging'],
  none: ['', 'Headset: not on a cable'],
  'no-adb': ['', 'Headset: adb not installed'],
};
const MOTOR = {
  ready: ['good', 'Trigger motor: ready'],
  'no-board': ['warn', 'Trigger motor: board unplugged'],
  idle: ['', 'Trigger motor: idle'],
  absent: ['', 'Trigger motor: none'],
};

function chip(id, [tone, text]) {
  const el = $(id);
  el.className = tone;
  if (el.textContent !== text) el.textContent = text; // only speak up when it changes
}

const AGAIN = { cable: 'Open in headset again', computer: 'Open again', room: 'Open again' };

function render(s) {
  $('#offline').hidden = true;
  chip('#st-headset', HEADSET[s.headset] ?? HEADSET.none);
  chip('#st-motor', MOTOR[s.motor] ?? MOTOR.absent);

  for (const card of cards) {
    const mode = card.dataset.mode;
    const m = s.modes[mode];
    const go = $('.go', card);
    card.dataset.state = m.state;

    const state = $('.state', card);
    if (state.textContent !== m.message) state.textContent = m.message;

    const running = m.state === 'running';
    const busy = BUSY.includes(m.state);
    go.disabled = busy || (running && mode === 'wifi');
    go.classList.toggle('busy', busy);
    go.textContent = m.state === 'starting' ? 'Starting…'
      : m.state === 'waiting' ? 'Waiting for headset…'
      : running ? (AGAIN[mode] ?? 'Running')
      : m.state === 'error' ? 'Try again'
      : labels.get(card);
    $('.stop', card).hidden = !(busy || running);
    go.hidden = running && mode === 'wifi'; // the address is the action there

    if (mode === 'wifi') {
      $('.address', card).hidden = !running;
      $('output', card).textContent = running ? m.url : '';
    }
  }
}

function offline() {
  $('#offline').hidden = false;
  chip('#st-headset', ['', 'Headset: unknown']);
  chip('#st-motor', ['', 'Trigger motor: unknown']);
  for (const card of cards) {
    $('.go', card).disabled = true;
    $('.stop', card).hidden = true;
  }
}

// a slow status answer must never overwrite a newer one
let asked = 0;
let shown = 0;
async function call(path, mode) {
  const n = ++asked;
  try {
    const res = await fetch(path, mode ? { method: 'POST', headers: { 'X-Elo': '1' }, body: mode } : undefined);
    if (!res.ok) throw new Error(res.status);
    const s = await res.json();
    if (n > shown) {
      shown = n;
      render(s);
    }
  } catch {
    if (n > shown) {
      shown = n;
      offline();
    }
  }
}

for (const card of cards) {
  const mode = card.dataset.mode;
  const go = $('.go', card);
  go.addEventListener('click', () => {
    go.disabled = true; // answer the press at once
    go.classList.add('busy');
    call('/api/launch', mode);
  });
  $('.stop', card).addEventListener('click', () => call('/api/stop', mode));
}

$('.copy').addEventListener('click', async (e) => {
  const button = e.currentTarget;
  try {
    await navigator.clipboard.writeText($('.address output').textContent);
    button.textContent = 'Copied';
  } catch {
    button.textContent = 'Select it';
  }
  setTimeout(() => { button.textContent = 'Copy'; }, 1600);
});

async function poll() {
  if (!document.hidden) await call('/api/status');
  setTimeout(poll, 1500);
}

// On the public website there is no launcher to talk to: the web trainer is the way in, and the
// other buttons (the room scanner's too) lead to their setup steps in the README.
const REPO = 'https://github.com/Forrest404/elo-operator-trainer';
const SETUP = {
  cable: ['How to set it up', `${REPO}#with-a-usb-cable-one-command`],
  wifi: ['How to set it up', `${REPO}#over-wi-fi-no-cable`],
  computer: ['How to install it', `${REPO}#2-run-it-on-your-own-laptop`],
  room: ['How to set it up', `${REPO}#4-build-your-own-space-scan-a-room-with-your-phone`],
};
function hosted() {
  document.body.classList.add('hosted');
  $('#status').hidden = true;
  const start = $('.actions .primary');
  start.textContent = 'Open the trainer';
  start.href = $('.way[data-mode="web"] a.btn').href;
  $('#run-sub').textContent = 'The first three run from the project on your own computer: install it once from GitHub, then run npm start in its folder. The last needs nothing.';
  for (const card of cards) {
    const [label, href] = SETUP[card.dataset.mode];
    const link = Object.assign(document.createElement('a'), { className: 'btn go', href, target: '_blank', rel: 'noopener', textContent: label });
    if (card.dataset.mode === 'cable') link.className = 'btn primary go';
    $('.go', card).replaceWith(link);
    $('.stop', card).remove();
  }
}

if (['127.0.0.1', 'localhost'].includes(location.hostname)) poll();
else hosted();
