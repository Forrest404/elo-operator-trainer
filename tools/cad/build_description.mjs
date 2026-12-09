#!/usr/bin/env node
// Builds src/robot/elo/description.json, the simulated robot, from the CAD read-out that
// tools/cad/extract_robot.py wrote (kept outside the repository; set ELO_CAD_DIR to point at it).
//
//   node tools/cad/build_description.mjs            write the description, print a summary
//   node tools/cad/build_description.mjs --report   also list every link's parts and weights
//
// Inputs you can edit: robot/materials.json (what parts are made of), robot/motors.json (the
// makers' figures), robot/limits.json (joint ranges), tools/cad/links.mjs (which parts move together).
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { loadCad } from './lib/cad.mjs';
import { meshProps, placed, combine, boxMesh, applyPoint, applyVector } from './lib/meshprops.mjs';
import { makeFrame, CM } from './lib/frame.mjs';
import { makeAssigner, under, fullName, fullPath } from './lib/assign.mjs';
import { weigh } from './lib/mass.mjs';
import { fourBar, polyfit, polyval } from './lib/linkage.mjs';
import { fitCircleRadius } from './lib/fit.mjs';
import { fitShape } from './lib/shapes.mjs';
import * as cfg from './links.mjs';

const repo = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../..');
const cadDir = process.env.ELO_CAD_DIR ?? path.join(os.homedir(), 'Documents', 'elo-cad-extract');
const verbose = process.argv.includes('--report');
const readJson = (rel) => JSON.parse(fs.readFileSync(path.join(repo, rel), 'utf8'));
const materials = readJson('robot/materials.json');
const motors = readJson('robot/motors.json');
const limits = fs.existsSync(path.join(repo, 'robot/limits.json')) ? readJson('robot/limits.json') : { joints: {} };

const cad = loadCad(cadDir);
const byPath = new Map(cad.occurrences.map((o) => [o.path, o]));
// links.mjs may name an outermost part, or a component, by how its name starts ("PincOpen*:1")
const topLevel = cad.occurrences.map((o) => o.path).filter((p) => !p.includes('+'));
const gripperIn = fullName(cfg.GRIPPER.in, cad.joints.map((j) => j.parent));

// ---------------------------------------------------------------- small vector helpers
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const scale = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const unit = (a) => scale(a, 1 / Math.hypot(...a));
const round = (v, digits = 6) => {
  const k = 10 ** digits;
  const r = Math.round(v * k) / k;
  return r === 0 ? 0 : r;
};
const roundAll = (a, digits = 6) => a.map((v) => round(v, digits));

/** A part is shown when it and everything it sits inside are switched on. */
function shown(o) {
  const segs = o.path.split('+');
  for (let i = 1; i <= segs.length; i++) {
    const p = byPath.get(segs.slice(0, i).join('+'));
    if (p && (!p.visible || !p.bulb)) return false;
  }
  return true;
}

/** Every vertex of a part's switched-on bodies, placed by `T` (row-major 4x4). */
function vertices(o, T, out = []) {
  for (const b of cad.bodiesOf(o)) {
    if (!b.bulb) continue;
    const m = cad.mesh(b);
    if (!m) {
      if (b.box) for (const x of [0, 1]) for (const y of [0, 1]) for (const z of [0, 1]) out.push(applyPoint(T, [b.box[x][0], b.box[y][1], b.box[z][2]]));
      continue;
    }
    for (let i = 0; i < m.positions.length; i += 3) out.push(applyPoint(T, [m.positions[i], m.positions[i + 1], m.positions[i + 2]]));
  }
  return out;
}

function cadJoint(name, parent = 'master_assembly') {
  const j = cad.joints.find((x) => x.name === name && x.parent === parent && !x.suppressed);
  if (!j) throw new Error(`the CAD has no joint "${name}" in ${parent}`);
  return j;
}

// ---------------------------------------------------------------- wheels and the floor
const wheelJoints = cfg.WHEEL_JOINTS.names.map((n) => cadJoint(n, cfg.WHEEL_JOINTS.in));
const wheels = cfg.WHEEL_PARTS.map((prefix) => {
  const pts = [];
  for (const o of cad.occurrences) if (under(o.path, prefix) && cfg.ROLLERS.includes(o.component) && shown(o)) vertices(o, o.transform, pts);
  if (!pts.length) throw new Error(`no rollers found under ${prefix}`);
  const centroid = scale(pts.reduce(add, [0, 0, 0]), 1 / pts.length);
  const j = wheelJoints.reduce((best, x) => (Math.hypot(...sub(centroid, x.geometryOne.origin)) < Math.hypot(...sub(centroid, best.geometryOne.origin)) ? x : best));
  const axis = unit(j.motion.axis);
  const origin = j.geometryOne.origin;
  const centre = add(origin, scale(axis, dot(sub(centroid, origin), axis)));
  return { prefix, cad: j.name, axis, centre, radius: fitCircleRadius(pts, origin, axis) };
});
if (new Set(wheels.map((w) => w.cad)).size !== 3) throw new Error('two wheels matched the same CAD axle');
const wheelRadius = wheels.reduce((s, w) => s + w.radius, 0) / 3; // cm
const groundZ = wheels.reduce((s, w) => s + w.centre[2], 0) / 3 - wheelRadius; // cm
const frame = makeFrame(groundZ);
{
  // name them by where they are: X is forward and Y is left in the CAD
  const front = wheels.reduce((a, b) => (b.centre[0] > a.centre[0] ? b : a));
  const left = wheels.reduce((a, b) => (b.centre[1] > a.centre[1] ? b : a));
  const right = wheels.reduce((a, b) => (b.centre[1] < a.centre[1] ? b : a));
  front.name = 'wheel_front';
  left.name = 'wheel_left';
  right.name = 'wheel_right';
}

// ---------------------------------------------------------------- which part is in which link
const links = cfg.LINKS.map((l) => ({ ...l, parts: l.parts.map((p) => fullPath(p, topLevel)) }));
for (const w of wheels) links.find((l) => l.name === w.name).parts = [w.prefix];
const assign = makeAssigner(links);

const items = [];
const unassigned = new Set();
for (const o of cad.occurrences) {
  if (!shown(o)) continue;
  const bodies = cad.bodiesOf(o).filter((b) => b.bulb && b.solid);
  if (!bodies.length) continue;
  const link = assign(o.path);
  if (!link) {
    unassigned.add(o.path.split('+')[0]);
    continue;
  }
  for (const b of bodies) {
    const p = cad.props(b);
    const volume = b.volume ?? p?.volume;
    if (!(volume > 1e-4)) continue;
    const area = b.area ?? 6 * volume ** (2 / 3);
    items.push({ o, b, link, path: o.path, appearance: b.appearance ?? o.appearance, volume, area });
  }
}
if (unassigned.size) throw new Error(`shown CAD parts that no link owns: ${[...unassigned].join(', ')}`);

const weighed = weigh(items, materials, motors);
items.forEach((it, i) => {
  it.mass = weighed.masses[i];
  it.kind = weighed.kinds[i];
});
for (const extra of materials.hidden_but_weighed ?? []) {
  const o = byPath.get(extra.match);
  if (!o) throw new Error(`materials.json weighs "${extra.match}", which the CAD does not have`);
  const bodies = cad.bodiesOf(o).filter((b) => b.solid && (b.volume ?? 0) > 0);
  const total = bodies.reduce((s, b) => s + b.volume, 0);
  for (const b of bodies) items.push({ o, b, link: extra.link, path: o.path, appearance: b.appearance, volume: b.volume, area: b.area ?? 0, mass: (extra.mass_kg * b.volume) / total, kind: 'hidden but weighed' });
}

/** One body's weight placed in the trainer frame (metres). */
function placedBody(it) {
  let p = cad.props(it.b);
  // no usable triangles (too heavy to read, or not closed): stand in the body's box
  if (!p || !(p.volume > 0.5 * it.volume)) {
    const box = boxMesh(it.b.box[0], it.b.box[1]);
    p = meshProps(box.positions, box.indices);
  }
  const at = placed(p, frame.matrix(it.o.transform), it.mass);
  return { mass: at.mass, com: scale(at.com, CM), inertia: at.inertia.map((v) => v * CM * CM) };
}

const outLinks = links.map((l) => {
  const mine = items.filter((it) => it.link === l.name);
  if (!mine.length) throw new Error(`link ${l.name} has no parts`);
  const c = combine(mine.map(placedBody));
  return { name: l.name, parent: l.parent, mass: round(c.mass, 5), com: roundAll(c.com), inertia: c.inertia.map((v) => round(v, 9)), shapes: [] };
});

// ---------------------------------------------------------------- joints
const outJoints = [];
const couplings = [];
const rangeOf = (name, fallback = null) => limits.joints?.[name]?.range ?? fallback;

for (const w of ['wheel_front', 'wheel_right', 'wheel_left'].map((n) => wheels.find((x) => x.name === n))) {
  outJoints.push({ name: w.name, type: 'ball', parent: 'base', child: w.name, pos: roundAll(frame.point(w.centre)), axis: roundAll(unit(frame.vector(w.axis))), range: null, motor: cfg.WHEEL_JOINTS.motor, cad: w.cad });
}

for (const j of cfg.JOINTS) {
  const c = cadJoint(j.cad, j.in);
  let axis = unit(c.motion.axis);
  let range = null;
  if (j.type === 'slide') {
    // the CAD's sliders point down and run -30..0 cm; store them pointing up from 0
    const { min, max } = c.motion.limits;
    if (max <= 0) {
      axis = scale(axis, -1);
      range = [round(-max * CM), round(-min * CM)];
    } else range = [round(min * CM), round(max * CM)];
  } else {
    const { min, max } = c.motion.limits ?? {};
    range = rangeOf(j.name, min != null && max != null ? [round(min), round(max)] : null);
  }
  outJoints.push({ name: j.name, type: j.type, parent: j.parent, child: j.child, pos: roundAll(frame.point(c.geometryOne.origin)), axis: roundAll(unit(frame.vector(axis))), range, motor: j.motor, cad: j.cad });
}
couplings.push({ joint: 'lift_b', driver: 'lift_a', poly: [0, 1] });
// the CAD limits only the right shoulder (+-160 degrees); the left is the same joint mirrored
{
  const r = outJoints.find((j) => j.name === 'R_j1'), l = outJoints.find((j) => j.name === 'L_j1');
  if (r.range && !l.range) l.range = [...r.range];
}

// ---------------------------------------------------------------- grippers
const arms = {};
const gripperReport = [];
for (const S of cfg.SIDES) {
  const g = byPath.get(fullPath(cfg.gripperOf(S), topLevel));
  // The gripper's pivots are drawn in the frame its sub-assemblies sit in (fingers along +X, jaws
  // open along Y, pivots about Z), which is not the frame of the gripper part itself.
  const T = byPath.get(`${g.path}+${cfg.GRIPPER.frame}`).transform;
  const local = (name) => cadJoint(name, gripperIn).geometryOne.origin; // cm, gripper frame
  const world = (p) => roundAll(frame.point(applyPoint(T, p)));
  const inv = (p) => {
    const d = sub(p, [T[3], T[7], T[11]]);
    return [T[0] * d[0] + T[4] * d[1] + T[8] * d[2], T[1] * d[0] + T[5] * d[1] + T[9] * d[2], T[2] * d[0] + T[6] * d[1] + T[10] * d[2]];
  };
  /** Box around some of the gripper's parts, in the gripper frame (cm). */
  const boxOf = (paths, components) => {
    const pts = [];
    for (const o of cad.occurrences) {
      if (!shown(o) || !paths.some((q) => under(o.path, `${g.path}+${q}`))) continue;
      if (components && !components.includes(o.component)) continue;
      vertices(o, o.transform, pts);
    }
    if (!pts.length) throw new Error(`gripper ${S}: no shape for ${paths.join(', ')}`);
    const q = pts.map(inv);
    return { lo: [0, 1, 2].map((i) => Math.min(...q.map((v) => v[i]))), hi: [0, 1, 2].map((i) => Math.max(...q.map((v) => v[i]))) };
  };
  const inside = (pt, box, slack = 0.1) => [0, 1].every((i) => pt[i] > box.lo[i] - slack && pt[i] < box.hi[i] + slack);

  const zAxis = roundAll(unit(frame.vector(applyVector(T, [0, 0, 1]))));
  const A = local(cfg.GRIPPER.cam.pivot);
  {
    // the cam must turn about the middle of the motor's output horn, or the frame is not what I think
    const horn = boxOf([cfg.GRIPPER.cam.horn]);
    const off = Math.hypot((horn.lo[0] + horn.hi[0]) / 2 - A[0], (horn.lo[1] + horn.hi[1]) / 2 - A[1]);
    if (off > 0.05) throw new Error(`gripper ${S}: the cam pivot is ${(off * 10).toFixed(2)} mm from the motor horn's centre`);
  }
  outJoints.push({ name: `${S}_grip`, type: 'hinge', parent: `${S}_link7`, child: `${S}_cam`, pos: world(A), axis: zAxis, range: null, motor: cfg.GRIPPER.motor, cad: cfg.GRIPPER.cam.pivot });

  const jaws = {};
  for (const [k, jaw] of Object.entries(cfg.GRIPPER.jaws)) {
    const D = local(jaw.rodPivot), P = local(jaw.padPivot), C = local(jaw.drivePin), B = local(jaw.camPin);
    const rod = boxOf([jaw.rod[0]]);
    for (const [what, pt] of [['frame pivot', D], ['pad pivot', P], ['drive pin', C]]) {
      if (!inside(pt, rod)) throw new Error(`gripper ${S} jaw ${k}: the ${what} is not on the finger rod`);
    }
    const follow = fourBar({ A, B, C, D });
    const tip = boxOf([jaw.tip], cfg.GRIPPER.tipParts);
    // the gripping face is the one that looks at the other jaw
    const face = k === 'u' ? tip.lo[1] : tip.hi[1];
    jaws[k] = { A, B, C, D, P, follow, tip, face };
    outJoints.push({ name: `${S}_rod_${k}`, type: 'hinge', parent: `${S}_link7`, child: `${S}_rod_${k}`, pos: world(D), axis: zAxis, range: null, motor: null, cad: jaw.rodPivot });
    outJoints.push({ name: `${S}_pad_${k}`, type: 'hinge', parent: `${S}_rod_${k}`, child: `${S}_pad_${k}`, pos: world(P), axis: zAxis, range: null, motor: null, cad: jaw.padPivot });
    // the outer rod: frame pin E, fingertip pin F. A parallelogram with D and P, so it turns as the inner rod does
    const E = local(jaw.outerPivot), F = local(jaw.outerPadPivot);
    const outer = boxOf(jaw.outer);
    for (const [what, pt] of [['frame pin', E], ['fingertip pin', F]]) {
      if (!inside(pt, outer)) throw new Error(`gripper ${S} jaw ${k}: the outer rod's ${what} is not on the outer rod`);
    }
    const skew = Math.hypot(F[0] - E[0] - (P[0] - D[0]), F[1] - E[1] - (P[1] - D[1]));
    if (skew > 0.02) throw new Error(`gripper ${S} jaw ${k}: the finger is not a parallelogram (off by ${(skew * 10).toFixed(2)} mm)`);
    outJoints.push({ name: `${S}_outer_${k}`, type: 'hinge', parent: `${S}_link7`, child: `${S}_outer_${k}`, pos: world(E), axis: zAxis, range: null, motor: null, cad: jaw.outerPivot });
  }
  /** Where a jaw's gripping face is across the opening (cm) with the cam turned by `a`. */
  const faceY = (k, a) => {
    const j = jaws[k], t = j.follow(a);
    const r = sub(j.P, j.D);
    return j.face + (Math.sin(t) * r[0] + Math.cos(t) * r[1]) - r[1]; // the pad keeps its attitude
  };
  const gap = (a) => faceY('u', a) - faceY('l', a);
  const closing = gap(0.05) < gap(-0.05) ? 1 : -1;
  const step = 0.002;
  // shut: until the pads have just met
  let shut = 0;
  while (gap(shut + closing * step) > -0.05) {
    shut += closing * step;
    if (Math.abs(shut) > Math.PI) throw new Error(`gripper ${S}: the jaws never meet`);
  }
  // open: until one finger is a little short of its dead centre (where the cam stops moving it)
  let open = 0;
  const opens = (a) => Object.keys(jaws).every((k) => Math.sign(faceY(k, a - closing * step) - faceY(k, a)) === (k === 'u' ? 1 : -1));
  while (opens(open) && Math.abs(open) < Math.PI) open -= closing * step;
  open += (closing * cfg.GRIPPER.openMarginDeg * Math.PI) / 180;
  const range = [Math.min(shut, open), Math.max(shut, open)];
  outJoints.find((j) => j.name === `${S}_grip`).range = roundAll(range, 4);
  for (const k of Object.keys(jaws)) {
    const xs = [], ys = [];
    for (let i = 0; i <= 80; i++) {
      const a = range[0] + ((range[1] - range[0]) * i) / 80;
      xs.push(a);
      ys.push(jaws[k].follow(a));
    }
    // through zero exactly (both angles are zero in the CAD pose): fit y/x with a cubic
    const keep = xs.map((x, i) => i).filter((i) => Math.abs(xs[i]) > 1e-9);
    const poly = [0, ...polyfit(keep.map((i) => xs[i]), keep.map((i) => ys[i] / xs[i]), 3)];
    const worst = Math.max(...xs.map((x, i) => Math.abs(polyval(poly, x) - ys[i])));
    if (worst > cfg.GRIPPER.fitTolerance) throw new Error(`gripper ${S} jaw ${k}: the cam polynomial is off by ${(worst * 57.3).toFixed(2)} degrees`);
    couplings.push({ joint: `${S}_rod_${k}`, driver: `${S}_grip`, poly: roundAll(poly, 6) });
    couplings.push({ joint: `${S}_pad_${k}`, driver: `${S}_rod_${k}`, poly: [0, -1] });
    couplings.push({ joint: `${S}_outer_${k}`, driver: `${S}_rod_${k}`, poly: [0, 1] });
    outJoints.find((j) => j.name === `${S}_rod_${k}`).range = roundAll([jaws[k].follow(range[0]), jaws[k].follow(range[1])].sort((x, y) => x - y), 4);
    outJoints.find((j) => j.name === `${S}_outer_${k}`).range = outJoints.find((j) => j.name === `${S}_rod_${k}`).range;
    gripperReport.push(`${S} jaw ${k}: finger turns ${(jaws[k].follow(range[0]) * 57.3).toFixed(1)} to ${(jaws[k].follow(range[1]) * 57.3).toFixed(1)} deg, polynomial off by at most ${(worst * 57.3).toFixed(3)} deg`);
  }
  gripperReport.push(`${S} gripper: motor ${(range[0] * 57.3).toFixed(1)} to ${(range[1] * 57.3).toFixed(1)} deg, ${closing > 0 ? '+' : '-'} closes; gap ${(gap(open) * 10).toFixed(1)} mm open, ${(gap(0) * 10).toFixed(1)} mm in the CAD pose`);

  // the point between the pads, the way the fingers point and the way the jaws open
  const u = jaws.u.tip, l = jaws.l.tip;
  const tcpLocal = [(u.lo[0] + u.hi[0] + l.lo[0] + l.hi[0]) / 4, (jaws.u.face + jaws.l.face) / 2, (u.lo[2] + u.hi[2] + l.lo[2] + l.hi[2]) / 4];
  const dir = (v) => roundAll(unit(frame.vector(applyVector(T, v))));
  arms[S] = {
    joints: cfg.ARM_MOTORS.map((_, i) => `${S}_j${i + 1}`),
    grip: `${S}_grip`,
    hand: `${S}_link7`,
    tcp: world(tcpLocal),
    approach: dir([1, 0, 0]),
    open: dir([0, 1, 0]),
    closing,
    opening: { cad: round(gap(0) * CM, 5), max: round(gap(open) * CM, 5) },
    // the cam linkage of each jaw, in the plane of the pivots (gripper frame x and y, metres): the
    // cam turns about A carrying pin B; a rod joins B to pin C on the finger, which turns about D
    linkage: Object.fromEntries(Object.entries(jaws).map(([k, j]) => [k, Object.fromEntries(['A', 'B', 'C', 'D'].map((n) => [n, roundAll([j[n][0] * CM, j[n][1] * CM])]))])),
    // each pad as a box in the gripper frame: centre, half sizes, and the frame's three axes
    pads: Object.fromEntries(
      Object.entries(jaws).map(([k, j]) => [
        k,
        {
          link: `${S}_pad_${k}`,
          pos: world(j.tip.lo.map((v, i) => (v + j.tip.hi[i]) / 2)),
          half: roundAll(j.tip.lo.map((v, i) => ((j.tip.hi[i] - v) / 2) * CM)),
          axes: [dir([1, 0, 0]), dir([0, 1, 0]), dir([0, 0, 1])],
        },
      ]),
    ),
  };
}

// ---------------------------------------------------------------- the camera the operator sees through
const eyePart = byPath.get(cfg.EYE.part);
const eyePts = [];
for (const o of cad.occurrences) if (under(o.path, eyePart.path) && shown(o)) vertices(o, o.transform, eyePts);
const eyeLo = [0, 1, 2].map((i) => Math.min(...eyePts.map((p) => p[i])));
const eyeHi = [0, 1, 2].map((i) => Math.max(...eyePts.map((p) => p[i])));
// on the front face of the camera board, looking forward (+X in the CAD)
const eye = { link: cfg.EYE.link, pos: roundAll(frame.point([eyeHi[0], (eyeLo[1] + eyeHi[1]) / 2, (eyeLo[2] + eyeHi[2]) / 2])), forward: [0, 0, -1], up: [0, 1, 0] };

// ---------------------------------------------------------------- parts list for the Blender tools
// (joint limits, the drawn model). It names every CAD body, so it stays beside the read-out,
// outside the repository.
if (process.argv.includes('--parts')) {
  const parts = [];
  const listed = new Set();
  for (const it of items) {
    if (it.kind === 'hidden but weighed') continue;
    listed.add(it.b);
    parts.push({ link: it.link, part: it.path, component: it.o.component, body: it.b.body, appearance: it.appearance, solid: true, matrix: frame.matrix(it.o.transform), mesh: it.b.mesh ?? null, box: it.b.box });
  }
  // surfaces (lettering and the like) weigh nothing but are drawn
  for (const o of cad.occurrences) {
    if (!shown(o)) continue;
    const link = assign(o.path);
    if (!link) continue;
    for (const b of cad.bodiesOf(o)) {
      if (!b.bulb || b.solid || !b.mesh) continue;
      parts.push({ link, part: o.path, component: o.component, body: b.body, appearance: b.appearance ?? o.appearance, solid: false, matrix: frame.matrix(o.transform), mesh: b.mesh, box: b.box });
    }
  }
  fs.writeFileSync(path.join(cadDir, 'robot_parts.json'), JSON.stringify({ note: 'matrix: row-major 4x4, body frame to the trainer axes, lengths in cm', parts }));
  console.log(`wrote ${parts.length} parts to robot_parts.json beside the CAD read-out`);
}

// ---------------------------------------------------------------- collision shapes
const linkNamed = (n) => outLinks.find((l) => l.name === n);
const roundShape = (sh) => Object.fromEntries(Object.entries(sh).map(([k, v]) => [k, typeof v === 'number' ? round(v, 5) : Array.isArray(v) ? v.map((x) => (Array.isArray(x) ? roundAll(x, 5) : round(x, 5))) : v]));
for (const l of outLinks) {
  const specs = cfg.SHAPES[l.name];
  if (!specs) throw new Error(`link ${l.name} has no entry in SHAPES (tools/cad/links.mjs)`);
  const occs = [...new Set(items.filter((it) => it.link === l.name && it.kind !== 'hidden but weighed').map((it) => it.o))];
  for (const spec of specs) {
    const pts = [];
    for (const o of occs) if (!spec.parts || spec.parts.some((part) => o.path.includes(part))) vertices(o, o.transform, pts);
    if (!pts.length) throw new Error(`link ${l.name}: a ${spec.type} names parts the link does not have (${(spec.parts ?? []).join(', ')})`);
    l.shapes.push(roundShape(fitShape(spec, pts.map((pt) => frame.point(pt)))));
  }
}
// a wheel is a ball of the wheel's radius about its centre
for (const w of wheels) linkNamed(w.name).shapes.push({ type: 'sphere', pos: roundAll(frame.point(w.centre)), radius: round(wheelRadius * CM, 5) });
// a fingertip is the box round its tip, in the gripper's own axes
for (const S of cfg.SIDES) for (const pad of Object.values(arms[S].pads)) linkNamed(pad.link).shapes.push({ type: 'box', pos: pad.pos, half: pad.half, axes: pad.axes, pad: true });
for (const [a, b] of cfg.NO_CONTACT) if (!linkNamed(a) || !linkNamed(b)) throw new Error(`NO_CONTACT names a link that does not exist: ${a}, ${b}`);

// ---------------------------------------------------------------- motors
// the numbers the simulated motors are built from, for the motors the joints name
const motorNames = [...new Set(outJoints.map((j) => j.motor).filter(Boolean))].sort();
const motorsOut = Object.fromEntries(
  motorNames.map((k) => {
    const m = motors.motors[k];
    if (!m) throw new Error(`robot/motors.json has no motor "${k}"`);
    return [
      k,
      {
        drive: m.drive,
        volts: m.at_volts,
        stall: m.stall_torque_nm,
        rated: m.rated_torque_nm ?? null,
        no_load: round((m.no_load_rpm * 2 * Math.PI) / 60, 4),
        armature: m.armature_kgm2,
        friction: m.friction_nm,
        estimated: m.estimated ?? [],
      },
    ];
  }),
);
const liftOut = { force: motors.lift.force_n, speed: motors.lift.speed_m_s, armature: motors.lift.armature_kg, friction: motors.lift.friction_n, estimated: motors.lift.estimated ?? [] };

// ---------------------------------------------------------------- write
const total = outLinks.reduce((s, l) => s + l.mass, 0);
const description = {
  note: 'Generated by tools/cad/build_description.mjs from the CAD. Do not edit: change robot/materials.json, robot/motors.json, robot/limits.json or tools/cad/links.mjs and run `npm run robot:describe`.',
  units: 'metres, kilograms, radians, newtons; motors: N m and rad/s at the joint. X right, Y up, forward along -Z. Every position is in the robot frame at its zero pose (the CAD pose: arms hanging, lift down), origin on the floor under the centre of the base. A link frame sits at the joint to its parent, aligned with the robot frame; inertia is [xx, yy, zz, xy, xz, yz] about the centre of mass.',
  cad: { document: cad.document.name, version: cad.document.version, groundZ_mm: round(groundZ * 10, 3) },
  mass: round(total, 5),
  wheels: { radius: round(wheelRadius * CM, 5) },
  links: outLinks,
  joints: outJoints,
  couplings,
  motors: motorsOut,
  lift: liftOut,
  no_contact: cfg.NO_CONTACT,
  arms,
  eye,
};
const text = JSON.stringify(description, null, 1).replace(/\[\s+([^[\]{}]*?)\s+\]/g, (_, inner) => `[${inner.replace(/\s+/g, ' ')}]`);
const outFile = path.join(repo, 'src/robot/elo/description.json');
fs.mkdirSync(path.dirname(outFile), { recursive: true });
fs.writeFileSync(outFile, text + '\n');

// ---------------------------------------------------------------- summary
const kg = (v) => v.toFixed(3).padStart(8);
console.log(`CAD ${cad.document.name} v${cad.document.version}: ${items.length} bodies in ${outLinks.length} links, ${outJoints.length} joints`);
console.log(`floor ${(groundZ * 10).toFixed(2)} mm in the CAD; wheel radius ${(wheelRadius * 10).toFixed(2)} mm (${wheels.map((w) => (w.radius * 10).toFixed(2)).join(', ')})`);
console.log(`total ${total.toFixed(2)} kg`);
for (const l of outLinks) console.log(`  ${l.name.padEnd(12)} ${kg(l.mass)} kg  centre (${l.com.map((v) => v.toFixed(3)).join(', ')})  ${l.shapes.length} shape(s)`);
const byKind = {};
for (const it of items) byKind[it.kind] = (byKind[it.kind] ?? 0) + it.mass;
console.log('by material or part:');
for (const [k, m] of Object.entries(byKind).sort((a, b) => b[1] - a[1])) console.log(`  ${k.padEnd(28)} ${kg(m)} kg`);
if (Object.keys(weighed.unknown).length) {
  console.log(`colours with no material (weighed as ${materials.fallback}):`);
  for (const [k, v] of Object.entries(weighed.unknown).sort((a, b) => b[1] - a[1])) console.log(`  ${k.padEnd(28)} ${v.toFixed(1).padStart(8)} cm3`);
}
for (const line of gripperReport) console.log(line);
if (verbose) {
  for (const l of outLinks) {
    console.log(`\n${l.name}:`);
    const rows = {};
    for (const it of items.filter((x) => x.link === l.name)) {
      const key = `${it.o.component} [${it.kind}]`;
      rows[key] = (rows[key] ?? 0) + it.mass;
    }
    for (const [k, m] of Object.entries(rows).sort((a, b) => b[1] - a[1]).slice(0, 14)) console.log(`  ${kg(m)} kg  ${k}`);
  }
}
console.log(`wrote ${path.relative(repo, outFile)}`);
