import { Panel } from './Panel';
import type { CleanupTask } from '../task/CleanupTask';

const MUTED = 'rgba(255,255,255,0.65)';
const ORANGE = '#F0561C';
const GREEN = '#43C463';
const fmt = (s: number) => `${Math.floor(s / 60)}:${Math.floor(s % 60).toString().padStart(2, '0')}`;

export function drawMenu(p: Panel, best: number | null, xr: boolean) {
  p.begin();
  p.text('ELO', 60, 120, 96, ORANGE, 800);
  p.text('Operator Trainer', 260, 120, 64, '#fff', 600);
  p.text('Kitchen cleanup drill · physics simulation', 62, 180, 34, MUTED);
  const lines = xr
    ? ['Left stick: drive   ·   Right stick: turn', 'Triggers: close the claw as far as you pull (half = half closed)', 'B / A: shaft up / down   ·   Lean forward: hip lean', 'Y: switch camera   ·   X: back to this menu']
    : ['WASD drive · Q/E turn · R/F shaft · V lean', 'IJKL / U O move hand, [ ] , . tilt/roll (Shift = left)', 'M / N squeeze claw (B / Z half) · drag mouse to look', 'C: switch camera · Esc: back to this menu'];
  lines.forEach((l, i) => p.text(l, 62, 260 + i * 50, 32, '#ddd'));
  p.button('start', 'Start', 62, 490, 300, 92);
  if (best != null) p.text(`Best score: ${best.toFixed(1)} s`, 400, 548, 34, MUTED);
  p.end();
}

export function drawAlign(p: Panel, aligned: { L: boolean; R: boolean }, xr: boolean) {
  p.begin();
  p.text('Align your hands', 60, 100, 60, '#fff', 700);
  p.text(xr ? 'Hold the controllers inside the glowing hands' : 'Your virtual hands are aligned automatically', 62, 160, 34, MUTED);
  p.text('so your arms match the robot’s arms.', 62, 204, 34, MUTED);
  const dot = (label: string, ok: boolean, x: number) => {
    p.ctx.fillStyle = ok ? GREEN : 'rgba(255,255,255,0.25)';
    p.ctx.beginPath();
    p.ctx.arc(x, 290, 18, 0, Math.PI * 2);
    p.ctx.fill();
    p.text(label, x + 34, 302, 36, ok ? '#fff' : MUTED, 600);
  };
  dot('Left hand', aligned.L, 80);
  dot('Right hand', aligned.R, 420);
  const ready = aligned.L && aligned.R;
  p.text(ready ? (xr ? 'Press A to begin' : 'Press Enter to begin') : 'Waiting for both hands…', 62, 400, 48, ready ? GREEN : '#fff', 700);
  p.text(xr ? 'X returns to the menu' : 'Esc returns to the menu', 62, 460, 30, MUTED);
  p.end();
}

export function drawHud(p: Panel, t: CleanupTask, log: string[], trashTotal: number, dishTotal: number, trashDone: number, dishDone: number) {
  p.begin(0.8);
  p.text(fmt(t.elapsed), 40, 92, 72, '#fff', 700);
  if (t.penalty > 0) p.text(`+${t.penalty}s`, 250, 92, 44, ORANGE, 700);
  p.text(`Trash in bin  ${trashDone}/${trashTotal}`, 40, 160, 34, '#fff', 600);
  p.bar(40, 176, 440, 14, trashDone / Math.max(1, trashTotal));
  p.text(`Dishes to sink  ${dishDone}/${dishTotal}`, 40, 236, 34, '#fff', 600);
  p.bar(40, 252, 440, 14, dishDone / Math.max(1, dishTotal), GREEN);
  log.slice(-3).forEach((l, i) => p.text(l, 40, 320 + i * 38, 28, i === log.length - 1 || log.length < 3 ? '#ffd2bf' : MUTED));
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
