// Picks out what can be seen of the robot: for each link, the CAD triangles in view from outside
// it, grouped by colour. The motors, screws and ribs inside the shells are left out.
//
//   node tools/cad/build_description.mjs --parts     (lists the CAD bodies of each link)
//   node tools/cad/build_visual.mjs                  (this)
//   then blender/build_robot_cad.py makes public/assets/robot.glb from the result
//
// Reads and writes beside the CAD read-out, outside the repository (set ELO_CAD_DIR to point at
// it): the result still has the CAD's full detail.
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { visibleTriangles } from './lib/visible.mjs';

const here = path.dirname(fileURLToPath(import.meta.url));
const repo = path.join(here, '..', '..');
const cadDir = process.env.ELO_CAD_DIR ?? path.join(os.homedir(), 'Documents', 'elo-cad-extract');
const outDir = path.join(cadDir, 'visual');

/** A solid body showing less than this is left out: screw heads, pin ends (m2). */
const LEAST_SHOWING = 0.4e-4;
/** ...unless it is this much of its own surface (a small part that is all on show). */
const LEAST_SHARE = 0.3;
const CM = 0.01;

const description = JSON.parse(fs.readFileSync(path.join(repo, 'src', 'robot', 'elo', 'description.json'), 'utf8'));
const colours = JSON.parse(fs.readFileSync(path.join(repo, 'robot', 'colours.json'), 'utf8'));
const { parts } = JSON.parse(fs.readFileSync(path.join(cadDir, 'robot_parts.json'), 'utf8'));

function colourOf(appearance) {
  const named = colours.appearances[appearance];
  if (named) return named.rgb;
  const m = /^Opaque\((\d+),(\d+),(\d+)\)$/.exec(appearance ?? '');
  if (m) return [Number(m[1]), Number(m[2]), Number(m[3])];
  throw new Error(`robot/colours.json has no colour for the CAD appearance "${appearance}"`);
}

const files = new Map();
function meshOf(part) {
  if (!files.has(part.mesh.file)) files.set(part.mesh.file, fs.readFileSync(path.join(cadDir, part.mesh.file)));
  const buf = files.get(part.mesh.file);
  const start = buf.byteOffset + part.mesh.offset;
  const positions = new Float32Array(buf.buffer.slice(start, start + 4 * part.mesh.floats));
  const indices = new Uint32Array(buf.buffer.slice(start + 4 * part.mesh.floats, start + 4 * (part.mesh.floats + part.mesh.indices)));
  return { positions, indices };
}

/** Where each link's own frame sits in the robot at the zero pose: on the joint to its parent. */
const origin = new Map([[description.links[0].name, [0, 0, 0]]]);
for (const j of description.joints) origin.set(j.child, j.pos);

const triArea = (p, a, b, c) => {
  const ux = p[3 * b] - p[3 * a], uy = p[3 * b + 1] - p[3 * a + 1], uz = p[3 * b + 2] - p[3 * a + 2];
  const vx = p[3 * c] - p[3 * a], vy = p[3 * c + 1] - p[3 * a + 1], vz = p[3 * c + 2] - p[3 * a + 2];
  return 0.5 * Math.hypot(uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx);
};

fs.mkdirSync(outDir, { recursive: true });
const chunks = [];
let offset = 0;
const push = (typed) => {
  const at = offset;
  chunks.push(Buffer.from(typed.buffer, typed.byteOffset, typed.byteLength));
  offset += typed.byteLength;
  return at;
};

const out = { note: 'positions: float32 xyz in metres in the link frame (trainer axes); indices: uint32; offsets in bytes into visual.bin', links: [] };
const only = process.argv.find((a) => a.startsWith('--link='))?.slice(7);
let totalIn = 0;
let totalOut = 0;
for (const link of description.links) {
  if (only && link.name !== only) continue;
  const mine = parts.filter((p) => p.link === link.name);
  const o = origin.get(link.name);
  let nv = 0;
  let nt = 0;
  for (const p of mine) {
    nv += p.mesh.floats / 3;
    nt += p.mesh.indices / 3;
  }
  const positions = new Float32Array(nv * 3);
  const indices = new Uint32Array(nt * 3);
  const twoSided = new Uint8Array(nt);
  const owner = new Int32Array(nt);
  let v = 0;
  let t = 0;
  mine.forEach((p, k) => {
    const m = meshOf(p);
    const M = p.matrix;
    const det = M[0] * (M[5] * M[10] - M[6] * M[9]) - M[1] * (M[4] * M[10] - M[6] * M[8]) + M[2] * (M[4] * M[9] - M[5] * M[8]);
    for (let i = 0; i < m.positions.length; i += 3) {
      const x = m.positions[i], y = m.positions[i + 1], z = m.positions[i + 2];
      positions[3 * v + i] = (M[0] * x + M[1] * y + M[2] * z + M[3]) * CM - o[0];
      positions[3 * v + i + 1] = (M[4] * x + M[5] * y + M[6] * z + M[7]) * CM - o[1];
      positions[3 * v + i + 2] = (M[8] * x + M[9] * y + M[10] * z + M[11]) * CM - o[2];
    }
    for (let i = 0; i < m.indices.length; i += 3) {
      // a mirrored part would otherwise face inwards
      indices[3 * t] = v + m.indices[i];
      indices[3 * t + 1] = v + m.indices[det < 0 ? i + 2 : i + 1];
      indices[3 * t + 2] = v + m.indices[det < 0 ? i + 1 : i + 2];
      twoSided[t] = p.solid ? 0 : 1;
      owner[t] = k;
      t++;
    }
    v += m.positions.length / 3;
  });

  const started = Date.now();
  const seen = visibleTriangles({ positions, indices, twoSided });

  const showing = new Float64Array(mine.length);
  const whole = new Float64Array(mine.length);
  for (let i = 0; i < nt; i++) {
    const a = triArea(positions, indices[3 * i], indices[3 * i + 1], indices[3 * i + 2]);
    whole[owner[i]] += a;
    if (seen[i]) showing[owner[i]] += a;
  }
  const kept = mine.map((p, k) => showing[k] > 0 && (!p.solid || showing[k] >= LEAST_SHOWING || showing[k] >= LEAST_SHARE * whole[k]));

  // one mesh per colour, loose surfaces apart from solids
  const groups = new Map();
  for (let i = 0; i < nt; i++) {
    if (!seen[i] || !kept[owner[i]]) continue;
    const p = mine[owner[i]];
    const rgb = colourOf(p.appearance);
    const key = `${rgb.join(',')}|${p.solid ? 's' : 'l'}`;
    if (!groups.has(key)) groups.set(key, { rgb, twoSided: !p.solid, tris: [], appearances: new Set() });
    const g = groups.get(key);
    g.tris.push(i);
    g.appearances.add(p.appearance);
  }
  const linkOut = { name: link.name, origin: o, groups: [] };
  let keptTris = 0;
  for (const g of groups.values()) {
    // only the corners these triangles use
    const remap = new Map();
    const gi = new Uint32Array(g.tris.length * 3);
    const gp = [];
    g.tris.forEach((i, n) => {
      for (let c = 0; c < 3; c++) {
        const from = indices[3 * i + c];
        let to = remap.get(from);
        if (to === undefined) {
          to = remap.size;
          remap.set(from, to);
          gp.push(positions[3 * from], positions[3 * from + 1], positions[3 * from + 2]);
        }
        gi[3 * n + c] = to;
      }
    });
    const pos = new Float32Array(gp);
    let area = 0;
    for (let n = 0; n < g.tris.length; n++) area += triArea(pos, gi[3 * n], gi[3 * n + 1], gi[3 * n + 2]);
    linkOut.groups.push({
      rgb: g.rgb,
      twoSided: g.twoSided,
      appearances: [...g.appearances].sort(),
      area: Number(area.toFixed(6)),
      positions: { offset: push(pos), count: pos.length },
      indices: { offset: push(gi), count: gi.length },
    });
    keptTris += g.tris.length;
  }
  out.links.push(linkOut);
  totalIn += nt;
  totalOut += keptTris;
  const dropped = kept.filter((x) => !x).length;
  console.log(`${link.name.padEnd(12)} ${String(nt).padStart(8)} -> ${String(keptTris).padStart(7)} triangles, ${mine.length - dropped} of ${mine.length} bodies, ${linkOut.groups.length} colours, ${((Date.now() - started) / 1000).toFixed(1)} s`);
}

fs.writeFileSync(path.join(outDir, 'visual.bin'), Buffer.concat(chunks));
fs.writeFileSync(path.join(outDir, 'visual.json'), JSON.stringify(out));
console.log(`${totalIn} -> ${totalOut} triangles, written beside the CAD read-out (visual/)`);
