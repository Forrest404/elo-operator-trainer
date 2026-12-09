// The launch page's buttons and live status. Everything real happens in server.mjs.
'use strict';

const $ = (sel, root = document) => root.querySelector(sel);
const cards = [...document.querySelectorAll('.card[data-mode]')].filter((c) => c.dataset.mode !== 'web');
const labels = new Map(cards.map((c) => [c, $('.go', c).textContent]));
const BUSY = ['starting', 'waiting'];

const HEADSET = {
  connected: ['good', 'Headset connected'],
  unauthorized: ['warn', 'Headset: allow USB'],
  none: ['', 'No headset on cable'],
  'no-adb': ['', 'adb not installed'],
};
const MOTOR = {
  ready: ['good', 'Trigger motor ready'],
  'no-board': ['warn', 'Motor board unplugged'],
  idle: ['', 'Trigger motor idle'],
  absent: ['', 'No trigger motor'],
};

function chip(id, [tone, text]) {
  const el = $(id);
  el.className = `chip ${tone}`;
  const span = $('span', el);
  if (span.textContent !== text) span.textContent = text; // only speak up when it changes
}

const AGAIN = { cable: 'Open in headset again', computer: 'Open again' };

function render(s) {
  $('#offline').hidden = true;
  chip('#chip-headset', HEADSET[s.headset] ?? HEADSET.none);
  chip('#chip-motor', MOTOR[s.motor] ?? MOTOR.absent);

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
  chip('#chip-headset', ['', 'Headset']);
  chip('#chip-motor', ['', 'Trigger motor']);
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
poll();
