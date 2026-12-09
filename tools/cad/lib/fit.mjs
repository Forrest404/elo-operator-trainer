// Simple collision shapes fitted to a cloud of CAD vertices (points are [x, y, z]).

const extent = (pts) => {
  const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
  for (const p of pts)
    for (let k = 0; k < 3; k++) {
      if (p[k] < lo[k]) lo[k] = p[k];
      if (p[k] > hi[k]) hi[k] = p[k];
    }
  return { lo, hi };
};

/** The value below which the fraction `q` of the numbers lie. */
function quantile(values, q) {
  const s = Float64Array.from(values).sort();
  return s[Math.min(s.length - 1, Math.max(0, Math.round(q * (s.length - 1))))];
}

/** Seen along an axis from (cu, cv): the farthest point in each of `sectors` directions; the middle one of those. */
function skinRadius(pts, u, v, cu, cv, sectors = 24) {
  const far = new Float64Array(sectors);
  for (const p of pts) {
    const du = p[u] - cu, dv = p[v] - cv;
    const k = Math.min(sectors - 1, Math.floor(((Math.atan2(dv, du) + Math.PI) / (2 * Math.PI)) * sectors));
    const r = Math.hypot(du, dv);
    if (r > far[k]) far[k] = r;
  }
  return quantile(far, 0.5);
}

/** Axis-aligned box around every point. */
export function fitBox(pts) {
  const { lo, hi } = extent(pts);
  return { center: lo.map((v, k) => (v + hi[k]) / 2), half: lo.map((v, k) => (hi[k] - v) / 2) };
}

/**
 * A box round every point, turned about one of the frame's axes (0, 1 or 2) to the angle at which
 * it is smallest across that axis: for a part that lies at a slant, where a box with its sides
 * along the frame's axes would take in a lot of empty space. `axes` are the box's own three
 * directions, the last one the axis it was turned about.
 */
export function fitTurnedBox(pts, axis) {
  const u = (axis + 1) % 3, v = (axis + 2) % 3;
  const span = (angle) => {
    const c = Math.cos(angle), s = Math.sin(angle);
    let lo0 = Infinity, hi0 = -Infinity, lo1 = Infinity, hi1 = -Infinity;
    for (const p of pts) {
      const a = p[u] * c + p[v] * s, b = p[v] * c - p[u] * s;
      if (a < lo0) lo0 = a;
      if (a > hi0) hi0 = a;
      if (b < lo1) lo1 = b;
      if (b > hi1) hi1 = b;
    }
    return { lo0, hi0, lo1, hi1, area: (hi0 - lo0) * (hi1 - lo1) };
  };
  // a quarter turn covers every rectangle; first coarsely, then finely round the best
  let best = 0, least = Infinity;
  const look = (from, to, step) => {
    for (let a = from; a <= to; a += step) {
      const area = span(a).area;
      if (area < least - 1e-15) {
        least = area;
        best = a;
      }
    }
  };
  const D = Math.PI / 180;
  look(0, 90 * D - 1e-9, 0.5 * D);
  look(best - 0.5 * D, best + 0.5 * D, 0.005 * D);
  const r = span(best);
  const c = Math.cos(best), s = Math.sin(best);
  const mid0 = (r.lo0 + r.hi0) / 2, mid1 = (r.lo1 + r.hi1) / 2;
  const { lo, hi } = extent(pts);
  const center = [0, 0, 0], a0 = [0, 0, 0], a1 = [0, 0, 0], a2 = [0, 0, 0], half = [0, 0, 0];
  center[u] = mid0 * c - mid1 * s;
  center[v] = mid0 * s + mid1 * c;
  center[axis] = (lo[axis] + hi[axis]) / 2;
  a0[u] = c;
  a0[v] = s;
  a1[u] = -s;
  a1[v] = c;
  a2[axis] = 1;
  half[0] = (r.hi0 - r.lo0) / 2;
  half[1] = (r.hi1 - r.lo1) / 2;
  half[2] = (hi[axis] - lo[axis]) / 2;
  return { center, half, axes: [a0, a1, a2] };
}

/**
 * A capsule along one of the frame's axes (the longest side of the cloud unless `axis` is given).
 * The radius is that of the outer skin: looking along the axis, the farthest point in each of 24
 * directions, and the middle one of those. So it does not matter how many points lie inside (a
 * motor has far more than the shell round it), and one clip or screw head does not fatten it.
 */
export function fitCapsule(pts, axis) {
  const { lo, hi } = extent(pts);
  if (axis === undefined) {
    const size = hi.map((v, k) => v - lo[k]);
    axis = size.indexOf(Math.max(...size));
  }
  const u = (axis + 1) % 3, v = (axis + 2) % 3;
  // the centre line goes through the middle of the cloud's cross-section
  let cu = (lo[u] + hi[u]) / 2;
  let cv = (lo[v] + hi[v]) / 2;
  let radius = skinRadius(pts, u, v, cu, cv);
  // centre again on what lies inside that skin, so a clip does not pull the centre line over
  const inside = extent(pts.filter((p) => Math.hypot(p[u] - cu, p[v] - cv) <= 1.15 * radius));
  cu = (inside.lo[u] + inside.hi[u]) / 2;
  cv = (inside.lo[v] + inside.hi[v]) / 2;
  radius = skinRadius(pts, u, v, cu, cv);
  const center = [0, 0, 0];
  center[axis] = (lo[axis] + hi[axis]) / 2;
  center[u] = cu;
  center[v] = cv;
  const halfLength = Math.max(0, (hi[axis] - lo[axis]) / 2 - radius);
  return { axis, radius, halfLength, center };
}

/** A cylinder about the given frame axis, enclosing all but the farthest 1% of points. */
export function fitCylinder(pts, axis) {
  const { lo, hi } = extent(pts);
  const u = (axis + 1) % 3, v = (axis + 2) % 3;
  const cu = (lo[u] + hi[u]) / 2, cv = (lo[v] + hi[v]) / 2;
  const radius = quantile(pts.map((p) => Math.hypot(p[u] - cu, p[v] - cv)), 0.99);
  const center = [0, 0, 0];
  center[axis] = (lo[axis] + hi[axis]) / 2;
  center[u] = cu;
  center[v] = cv;
  return { axis, radius, halfLength: (hi[axis] - lo[axis]) / 2, center };
}

/**
 * At most `count` points of the cloud that between them reach its extremes in every direction:
 * the corners of a convex hull coarse enough for a physics engine.
 */
export function supportPoints(pts, count = 32) {
  const out = new Set();
  for (let i = 0; i < count; i++) {
    // evenly spread directions (Fibonacci sphere)
    const z = 1 - (2 * (i + 0.5)) / count;
    const r = Math.sqrt(1 - z * z);
    const a = i * 2.399963229728653;
    const d = [r * Math.cos(a), r * Math.sin(a), z];
    let best = null, bestDot = -Infinity;
    for (const p of pts) {
      const dot = p[0] * d[0] + p[1] * d[1] + p[2] * d[2];
      if (dot > bestDot) {
        bestDot = dot;
        best = p;
      }
    }
    out.add(best);
  }
  return [...out];
}

/** How far the cloud reaches from a line (a point on it and its direction): a wheel's radius. */
export function fitCircleRadius(pts, origin, dir) {
  const n = Math.hypot(...dir);
  const d = dir.map((v) => v / n);
  let r = 0;
  for (const p of pts) {
    const w = [p[0] - origin[0], p[1] - origin[1], p[2] - origin[2]];
    const along = w[0] * d[0] + w[1] * d[1] + w[2] * d[2];
    r = Math.max(r, Math.hypot(w[0] - along * d[0], w[1] - along * d[1], w[2] - along * d[2]));
  }
  return r;
}
