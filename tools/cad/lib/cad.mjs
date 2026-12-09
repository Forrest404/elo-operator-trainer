// Reads what tools/cad/extract_robot.py wrote (the raw CAD read-out, kept outside the repository).
import fs from 'node:fs';
import path from 'node:path';
import { meshProps } from './meshprops.mjs';

const lines = (file) =>
  fs
    .readFileSync(file, 'utf8')
    .split('\n')
    .filter(Boolean)
    .map((l) => JSON.parse(l));

/**
 * Fusion's component id is only unique within the design it came from: two parts copied from one
 * file share it (front_face and front_face_eyes do). Name and id together are unique here.
 */
export const componentKey = (x) => `${x.component}\u0000${x.componentId}`;

export function loadCad(dir) {
  const state = JSON.parse(fs.readFileSync(path.join(dir, 'state.json'), 'utf8'));
  if (state.phase !== 'done') throw new Error(`the CAD read-out in ${dir} is not finished (phase ${state.phase})`);
  const occurrences = lines(path.join(dir, 'occurrences.jsonl'));
  const groups = lines(path.join(dir, 'groups.jsonl'));
  const joints = lines(path.join(dir, 'joints.jsonl'));
  const bodies = lines(path.join(dir, 'bodies.jsonl'));
  const bodiesByComponent = new Map();
  for (const b of bodies) {
    const k = componentKey(b);
    if (!bodiesByComponent.has(k)) bodiesByComponent.set(k, []);
    bodiesByComponent.get(k).push(b);
  }
  /** The bodies of the component an occurrence places. */
  const bodiesOf = (occurrence) => bodiesByComponent.get(componentKey(occurrence)) ?? [];
  const files = new Map();
  /** Triangles of one body, in its component's frame (centimetres). */
  const mesh = (body) => {
    if (!body.mesh) return null;
    if (!files.has(body.mesh.file)) files.set(body.mesh.file, fs.readFileSync(path.join(dir, body.mesh.file)));
    const buf = files.get(body.mesh.file);
    const start = buf.byteOffset + body.mesh.offset;
    // copies: the file buffer is not guaranteed to be 4-byte aligned
    const positions = new Float32Array(buf.buffer.slice(start, start + 4 * body.mesh.floats));
    const indices = new Uint32Array(buf.buffer.slice(start + 4 * body.mesh.floats, start + 4 * body.mesh.floats + 4 * body.mesh.indices));
    return { positions, indices };
  };
  const measured = new Map();
  /** Mesh mass properties of one body (cached), in its component's frame. */
  const props = (body) => {
    if (!measured.has(body)) {
      const m = mesh(body);
      measured.set(body, m ? meshProps(m.positions, m.indices) : null);
    }
    return measured.get(body);
  };
  return { document: state.document, occurrences, groups, joints, bodies, bodiesOf, mesh, props };
}
