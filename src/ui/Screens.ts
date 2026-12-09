import { Panel } from './Panel';
import type { CleanupTask } from '../task/CleanupTask';
import { wrapLog } from './wrapLog';

const MUTED = 'rgba(255,255,255,0.65)';
const ORANGE = '#F0561C';
const GREEN = '#43C463';
const fmt = (s: number) => `${Math.floor(s / 60)}:${Math.floor(s % 60).toString().padStart(2, '0')}`;

export function drawMenu(p: Panel, best: number | null, xr: boolean, note = '', subtitle = 'Kitchen cleanup drill · physics simulation') {
  p.begin();
  p.text('ELO', 60, 120, 96, ORANGE, 800);
  p.text('Operator Trainer', 260, 120, 64, '#fff', 600);
  p.text(subtitle, 62, 180, 34, MUTED);
  const lines = xr
    ? ['Left stick: drive   ·   Right stick: turn', 'Triggers: close the claw as far as you pull (half = half closed)', 'B / A: shaft up / down   ·   Lean forward: hip lean', 'Y: switch camera   ·   X: back to this menu']
    : ['WASD drive · Q/E turn · R/F shaft · V lean', 'IJKL / U O move hand, [ ] , . tilt/roll (Shift = left)', 'M / N squeeze claw (B / Z half) · drag mouse to look', 'C: switch camera · Esc: back to this menu'];
  lines.forEach((l, i) => p.text(l, 62, 260 + i * 50, 32, '#ddd'));
  p.button('start', 'Start', 62, 490, 300, 92);
  if (note) p.text(note, 400, 515, 28, note.startsWith('Physics') ? GREEN : ORANGE, 600);
  if (best != null) p.text(`Best score: ${best.toFixed(1)} s`, 400, 548, 34, MUTED);
  p.end();
}

export function drawAlign(p: Panel, st: Record<'L' | 'R', { pos: boolean; rot: boolean; dist: number; angle: number }>, xr: boolean) {
  p.begin();
  p.text('Line up your hands', 60, 96, 58, '#fff', 700);
  if (xr) p.text('↓ look down', 760, 96, 40, ORANGE, 700);
  p.text(xr ? 'Put each controller inside the robot hand and turn it so its' : 'Your virtual hands are lined up automatically.', 62, 150, 32, MUTED);
  if (xr) p.text('red / green / blue arrows match the robot hand’s arrows.', 62, 190, 32, MUTED);
  const row = (label: string, s: { pos: boolean; rot: boolean; dist: number; angle: number }, y: number) => {
    const ok = s.pos && s.rot;
    p.ctx.fillStyle = ok ? GREEN : 'rgba(255,255,255,0.25)';
    p.ctx.beginPath();
    p.ctx.arc(80, y - 12, 18, 0, Math.PI * 2);
    p.ctx.fill();
    p.text(label, 114, y, 36, ok ? '#fff' : MUTED, 600);
    p.text(s.pos ? 'position ✓' : `move ${Math.round(s.dist * 100)} cm`, 380, y, 32, s.pos ? GREEN : '#ffd2bf', 600);
    p.text(s.rot ? 'rotation ✓' : `turn ${Math.round((s.angle * 180) / Math.PI)}°`, 640, y, 32, s.rot ? GREEN : '#ffd2bf', 600);
  };
  row('Left hand', st.L, 268);
  row('Right hand', st.R, 328);
  const ready = st.L.pos && st.L.rot && st.R.pos && st.R.rot;
  p.text(ready ? (xr ? 'Press A to begin' : 'Press Enter to begin') : 'Line up both hands…', 62, 420, 48, ready ? GREEN : '#fff', 700);
  p.text(xr ? 'X returns to the menu' : 'Esc returns to the menu', 62, 478, 30, MUTED);
  p.end();
}

export function drawHud(p: Panel, t: CleanupTask, log: string[], trashTotal: number, dishTotal: number, trashDone: number, dishDone: number) {
  p.begin(0.8);
  p.text(fmt(t.elapsed), 40, 92, 72, '#fff', 700);
  if (t.penalty > 0) p.text(`+${t.penalty}s`, 250, 92, 44, ORANGE, 700);
  p.text(`Trash in bin  ${trashDone}/${trashTotal}`, 40, 160, 34, '#fff', 600);
  p.bar(40, 176, 440, 14, trashDone / Math.max(1, trashTotal));
  if (dishTotal > 0) {
    p.text(`Dishes to sink/rack  ${dishDone}/${dishTotal}`, 40, 236, 34, '#fff', 600);
    p.bar(40, 252, 440, 14, dishDone / Math.max(1, dishTotal), GREEN);
  }
  // messages wrap to the board's width (the long ones used to run off its edge); the newest is lit
  const font = '500 28px system-ui, -apple-system, Segoe UI, Roboto, sans-serif';
  p.ctx.font = font;
  const fits = (s: string) => p.ctx.measureText(s).width <= 440;
  wrapLog(log.slice(-3), fits, 3).forEach((l, i) => p.text(l.text, 40, 320 + i * 38, 28, l.newest ? '#ffd2bf' : MUTED));
  p.end();
}

export function drawResults(p: Panel, t: CleanupTask, best: number | null, newBest: boolean, xr: boolean) {
  p.begin();
  p.text('Drill complete', 60, 100, 60, '#fff', 700);
  p.text(t.grade(), 860, 150, 160, ORANGE, 800, 'center');
  const rows: [string, string][] = [
    ['Time', fmt(t.elapsed)],
    ['Items placed', `${t.done} / ${t.total}`],
    ['Dropped on floor', `${t.lost}  (+${t.lost * 5}s)`],
    ['Dishes broken', `${t.broken.size}  (+${t.broken.size * 10}s)`],
    ['Collisions', `${t.bumps}  (+${t.bumps * 2}s)`],
  ];
  rows.forEach(([a, b], i) => {
    p.text(a, 62, 190 + i * 52, 36, MUTED);
    p.text(b, 520, 190 + i * 52, 36, '#fff', 600, 'right');
  });
  p.text(`Score ${t.score.toFixed(1)} s`, 62, 490, 52, '#fff', 800);
  if (newBest) p.text('New best!', 460, 490, 40, GREEN, 700);
  else if (best != null) p.text(`Best ${best.toFixed(1)} s`, 460, 490, 34, MUTED);
  p.text(xr ? 'Press X for the menu to try again' : 'Press Esc for the menu to try again', 62, 560, 30, MUTED);
  p.end();
}
