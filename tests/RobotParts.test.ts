import { describe, it, expect } from 'vitest';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';

/**
 * Checks on the robot's parts list as the build wrote it (`npm run robot:describe -- --parts`),
 * beside the CAD read-out. The read-out stays outside the repository, so these run only on a
 * computer that has it.
 */
const cadDir = process.env.ELO_CAD_DIR ?? path.join(os.homedir(), 'Documents', 'elo-cad-extract');
const partsFile = path.join(cadDir, 'robot_parts.json');

interface Part {
  link: string;
  part: string;
  component: string;
  matrix: number[];
  mesh: { file: string; offset: number; floats: number };
}

const files = new Map<string, Buffer>();
/** A part's corners in the robot frame (m), at most `most` of them. */
function points(p: Part, most = Infinity) {
  if (!files.has(p.mesh.file)) files.set(p.mesh.file, fs.readFileSync(path.join(cadDir, p.mesh.file)));
  const buf = files.get(p.mesh.file)!;
  const v = new Float32Array(buf.buffer.slice(buf.byteOffset + p.mesh.offset, buf.byteOffset + p.mesh.offset + 4 * p.mesh.floats));
  const n = v.length / 3;
  const every = Math.max(1, Math.floor(n / most));
  const m = p.matrix;
  const out: number[][] = [];
  for (let i = 0; i < n; i += every) {
    const [x, y, z] = [v[3 * i], v[3 * i + 1], v[3 * i + 2]];
    out.push([0, 1, 2].map((r) => (m[4 * r] * x + m[4 * r + 1] * y + m[4 * r + 2] * z + m[4 * r + 3]) / 100));
  }
  return out;
}

const isFastener = (p: Part) => /screw|torx|bolt|nut\b|washer/i.test(p.component);

describe.skipIf(!fs.existsSync(partsFile))('the robot parts list, beside the CAD read-out', () => {
  it('every screw and pin in a claw goes with the part it is fastened to, so it moves with that part', () => {
    const { parts } = JSON.parse(fs.readFileSync(partsFile, 'utf8')) as { parts: Part[] };
    const claw = /^[LR]_(link7|cam|rod_[ul]|pad_[ul])$/;
    const mine = parts.filter((p) => claw.test(p.link));
    const bodies = mine.filter((p) => !isFastener(p)).map((p) => ({ p, at: points(p) }));
    const wrong: string[] = [];
    for (const s of mine.filter(isFastener)) {
      const at = points(s, 120);
      let best = { d: Infinity, link: '', name: '' };
      for (const b of bodies) {
        let d = Infinity;
        for (const q of at) for (const r of b.at) d = Math.min(d, Math.hypot(q[0] - r[0], q[1] - r[1], q[2] - r[2]));
        if (d < best.d) best = { d, link: b.p.link, name: b.p.component };
      }
      if (best.link !== s.link) wrong.push(`${s.link} ${s.part.split('+').pop()}: fastened to ${best.name} of ${best.link} (${(best.d * 1000).toFixed(1)} mm)`);
    }
    expect(wrong).toEqual([]);
  }, 120_000);
});
