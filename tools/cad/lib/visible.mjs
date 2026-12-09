// Which triangles of a part can be seen from outside it. Used to draw the robot from the CAD
// without the motors, screws and ribs that sit inside its shells.

/** `n` directions spread evenly over the sphere. */
export function sphereDirections(n) {
  const out = [];
  const golden = Math.PI * (3 - Math.sqrt(5));
  for (let i = 0; i < n; i++) {
    const y = 1 - (2 * (i + 0.5)) / n;
    const r = Math.sqrt(1 - y * y);
    out.push([Math.cos(golden * i) * r, y, Math.sin(golden * i) * r]);
  }
  return out;
}

/**
 * Marks the triangles that are in view from at least one direction, looking at the whole mesh
 * from far away: 1 = seen, 0 = never seen.
 *
 * From each direction the mesh is drawn into a grid of `pixel`-sized cells, keeping the nearest
 * surface in each. A triangle is seen when it is that nearest surface in some cell it covers, or
 * lies on it (within a tenth of a cell: two surfaces lying on each other are both seen). A
 * triangle too thin to cover the middle of any cell is seen when it is within two cells of the
 * nearest surface where it lies.
 *
 * Triangles of solids face outwards and are only looked at from their front. `twoSided` marks
 * triangles of loose surfaces (lettering), which are looked at from both sides.
 */
export function visibleTriangles({ positions, indices, twoSided = null, pixel = 0.0005, directions = 96 }) {
  const nv = positions.length / 3;
  const nt = indices.length / 3;
  const seen = new Uint8Array(nt);
  if (!nt) return seen;
  const U = new Float64Array(nv);
  const V = new Float64Array(nv);
  const W = new Float64Array(nv);
  let depth = new Float32Array(0);
  const k = 1 / pixel;
  const onSurface = pixel / 10;
  const nearSurface = 2 * pixel;

  for (const d of typeof directions === 'number' ? sphereDirections(directions) : directions) {
    // a right-handed frame (u, v, d): u x v = d
    const pick = Math.abs(d[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0];
    let u = [pick[1] * d[2] - pick[2] * d[1], pick[2] * d[0] - pick[0] * d[2], pick[0] * d[1] - pick[1] * d[0]];
    const ul = Math.hypot(u[0], u[1], u[2]);
    u = [u[0] / ul, u[1] / ul, u[2] / ul];
    const v = [d[1] * u[2] - d[2] * u[1], d[2] * u[0] - d[0] * u[2], d[0] * u[1] - d[1] * u[0]];
    let u0 = Infinity, u1 = -Infinity, v0 = Infinity, v1 = -Infinity;
    for (let i = 0; i < nv; i++) {
      const x = positions[3 * i], y = positions[3 * i + 1], z = positions[3 * i + 2];
      const a = x * u[0] + y * u[1] + z * u[2];
      const b = x * v[0] + y * v[1] + z * v[2];
      if (a < u0) u0 = a;
      if (a > u1) u1 = a;
      if (b < v0) v0 = b;
      if (b > v1) v1 = b;
      U[i] = a;
      V[i] = b;
      W[i] = x * d[0] + y * d[1] + z * d[2];
    }
    // in cells, with the middle of cell (0, 0) half a cell inside the corner
    for (let i = 0; i < nv; i++) {
      U[i] = (U[i] - u0) * k + 0.5;
      V[i] = (V[i] - v0) * k + 0.5;
    }
    const w = Math.ceil((u1 - u0) * k) + 2;
    const h = Math.ceil((v1 - v0) * k) + 2;
    if (depth.length < w * h) depth = new Float32Array(w * h);
    depth.fill(Infinity, 0, w * h);

    // first the nearest surface in every cell, then which triangles are on it
    for (let pass = 0; pass < 2; pass++) {
      for (let t = 0; t < nt; t++) {
        if (pass === 1 && seen[t]) continue;
        const ia = indices[3 * t], ib = indices[3 * t + 1], ic = indices[3 * t + 2];
        const ax = U[ia], ay = V[ia], bx = U[ib], by = V[ib], cx = U[ic], cy = V[ic];
        const area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        // facing away (its normal points along the view), or edge-on
        if (area === 0 || (area > 0 && !(twoSided && twoSided[t]))) continue;
        const za = W[ia], zb = W[ib], zc = W[ic];
        const x0 = Math.max(0, Math.ceil(Math.min(ax, bx, cx) - 0.5));
        const x1 = Math.min(w - 1, Math.floor(Math.max(ax, bx, cx) - 0.5));
        const y0 = Math.max(0, Math.ceil(Math.min(ay, by, cy) - 0.5));
        const y1 = Math.min(h - 1, Math.floor(Math.max(ay, by, cy) - 0.5));
        const inv = 1 / area;
        let covered = false;
        scan: for (let y = y0; y <= y1; y++) {
          const py = y + 0.5;
          for (let x = x0; x <= x1; x++) {
            const px = x + 0.5;
            const wa = ((bx - px) * (cy - py) - (by - py) * (cx - px)) * inv;
            const wb = ((cx - px) * (ay - py) - (cy - py) * (ax - px)) * inv;
            const wc = 1 - wa - wb;
            if (wa < 0 || wb < 0 || wc < 0) continue;
            covered = true;
            const z = wa * za + wb * zb + wc * zc;
            const at = y * w + x;
            if (pass === 0) {
              if (z < depth[at]) depth[at] = z;
            } else if (z <= depth[at] + onSurface) {
              seen[t] = 1;
              break scan;
            }
          }
        }
        if (pass === 1 && !covered) {
          const x = Math.min(w - 1, Math.max(0, Math.floor((ax + bx + cx) / 3)));
          const y = Math.min(h - 1, Math.max(0, Math.floor((ay + by + cy) / 3)));
          if ((za + zb + zc) / 3 <= depth[y * w + x] + nearSurface) seen[t] = 1;
        }
      }
    }
  }
  return seen;
}
