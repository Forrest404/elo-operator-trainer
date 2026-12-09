// Mass properties of closed triangle meshes, and how to place and add them up.
// An inertia is [Ixx, Iyy, Izz, Ixy, Ixz, Iyz]: the elements of the inertia matrix about the
// body's own centre of mass (the same order MuJoCo's `fullinertia` takes).

/**
 * Volume, centre and inertia (for density 1) of a closed mesh with outward-facing triangles.
 * A mesh that is inside out gives a negative volume.
 */
export function meshProps(positions, indices) {
  let vol6 = 0;
  let mx = 0, my = 0, mz = 0; // first moments x 24
  let cxx = 0, cyy = 0, czz = 0, cxy = 0, cxz = 0, cyz = 0; // second moments x 120
  for (let t = 0; t < indices.length; t += 3) {
    const a = 3 * indices[t], b = 3 * indices[t + 1], c = 3 * indices[t + 2];
    const ax = positions[a], ay = positions[a + 1], az = positions[a + 2];
    const bx = positions[b], by = positions[b + 1], bz = positions[b + 2];
    const cx = positions[c], cy = positions[c + 1], cz = positions[c + 2];
    // signed volume x 6 of the tetrahedron (origin, a, b, c)
    const det = ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
    vol6 += det;
    const sx = ax + bx + cx, sy = ay + by + cy, sz = az + bz + cz;
    mx += det * sx;
    my += det * sy;
    mz += det * sz;
    cxx += det * (ax * ax + bx * bx + cx * cx + sx * sx);
    cyy += det * (ay * ay + by * by + cy * cy + sy * sy);
    czz += det * (az * az + bz * bz + cz * cz + sz * sz);
    cxy += det * (ax * ay + bx * by + cx * cy + sx * sy);
    cxz += det * (ax * az + bx * bz + cx * cz + sx * sz);
    cyz += det * (ay * az + by * bz + cy * cz + sy * sz);
  }
  const volume = vol6 / 6;
  if (volume === 0) return { volume: 0, com: [0, 0, 0], inertia: [0, 0, 0, 0, 0, 0] };
  const com = [mx / 24 / volume, my / 24 / volume, mz / 24 / volume];
  const xx = cxx / 120, yy = cyy / 120, zz = czz / 120, xy = cxy / 120, xz = cxz / 120, yz = cyz / 120;
  // about the origin, then moved to the centre of mass
  const [x, y, z] = com;
  const inertia = [
    yy + zz - volume * (y * y + z * z),
    xx + zz - volume * (x * x + z * z),
    xx + yy - volume * (x * x + y * y),
    -xy + volume * x * y,
    -xz + volume * x * z,
    -yz + volume * y * z,
  ];
  return { volume, com, inertia };
}

const sym = (i) => [
  [i[0], i[3], i[4]],
  [i[3], i[1], i[5]],
  [i[4], i[5], i[2]],
];
const unsym = (m) => [m[0][0], m[1][1], m[2][2], m[0][1], m[0][2], m[1][2]];

/** R I R^T for a row-major 3x3 rotation taken from a 4x4. */
function rotateInertia(inertia, T) {
  const R = [
    [T[0], T[1], T[2]],
    [T[4], T[5], T[6]],
    [T[8], T[9], T[10]],
  ];
  const I = sym(inertia);
  const out = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < 3; i++)
    for (let j = 0; j < 3; j++) {
      let s = 0;
      for (let k = 0; k < 3; k++) for (let l = 0; l < 3; l++) s += R[i][k] * I[k][l] * R[j][l];
      out[i][j] = s;
    }
  return unsym(out);
}

export const applyPoint = (T, p) => [
  T[0] * p[0] + T[1] * p[1] + T[2] * p[2] + T[3],
  T[4] * p[0] + T[5] * p[1] + T[6] * p[2] + T[7],
  T[8] * p[0] + T[9] * p[1] + T[10] * p[2] + T[11],
];
export const applyVector = (T, v) => [
  T[0] * v[0] + T[1] * v[1] + T[2] * v[2],
  T[4] * v[0] + T[5] * v[1] + T[6] * v[2],
  T[8] * v[0] + T[9] * v[1] + T[10] * v[2],
];

/**
 * A measured mesh put somewhere (rigid row-major 4x4 `T`) with a given mass: the shape's
 * uniform-density inertia is scaled to that mass.
 */
export function placed(props, T, mass) {
  const k = mass / props.volume;
  return { mass, com: applyPoint(T, props.com), inertia: rotateInertia(props.inertia, T).map((v) => v * k) };
}

/** Several placed bodies as one: total mass, common centre, inertia about that centre. */
export function combine(parts) {
  let mass = 0;
  const com = [0, 0, 0];
  for (const p of parts) {
    mass += p.mass;
    for (let k = 0; k < 3; k++) com[k] += p.mass * p.com[k];
  }
  if (mass === 0) return { mass: 0, com: [0, 0, 0], inertia: [0, 0, 0, 0, 0, 0] };
  for (let k = 0; k < 3; k++) com[k] /= mass;
  const inertia = [0, 0, 0, 0, 0, 0];
  for (const p of parts) {
    const x = p.com[0] - com[0], y = p.com[1] - com[1], z = p.com[2] - com[2];
    inertia[0] += p.inertia[0] + p.mass * (y * y + z * z);
    inertia[1] += p.inertia[1] + p.mass * (x * x + z * z);
    inertia[2] += p.inertia[2] + p.mass * (x * x + y * y);
    inertia[3] += p.inertia[3] - p.mass * x * y;
    inertia[4] += p.inertia[4] - p.mass * x * z;
    inertia[5] += p.inertia[5] - p.mass * y * z;
  }
  return { mass, com, inertia };
}

/** Principal moments and axes (a right-handed frame) of an inertia, by Jacobi rotations. */
export function principal(inertia) {
  const A = sym(inertia);
  const V = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  for (let sweep = 0; sweep < 60; sweep++) {
    let off = 0;
    for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) off += A[p][q] * A[p][q];
    if (off < 1e-30) break;
    for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
      if (Math.abs(A[p][q]) < 1e-300) continue;
      const theta = (A[q][q] - A[p][p]) / (2 * A[p][q]);
      const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
      const c = 1 / Math.sqrt(t * t + 1), s = t * c;
      for (let k = 0; k < 3; k++) {
        const akp = A[k][p], akq = A[k][q];
        A[k][p] = c * akp - s * akq;
        A[k][q] = s * akp + c * akq;
      }
      for (let k = 0; k < 3; k++) {
        const apk = A[p][k], aqk = A[q][k];
        A[p][k] = c * apk - s * aqk;
        A[q][k] = s * apk + c * aqk;
      }
      for (let k = 0; k < 3; k++) {
        const vkp = V[k][p], vkq = V[k][q];
        V[k][p] = c * vkp - s * vkq;
        V[k][q] = s * vkp + c * vkq;
      }
    }
  }
  const axes = [0, 1, 2].map((j) => [V[0][j], V[1][j], V[2][j]]);
  const [ex, ey] = axes;
  // third axis from the first two, so the frame is right-handed whatever signs Jacobi left
  axes[2] = [ex[1] * ey[2] - ex[2] * ey[1], ex[2] * ey[0] - ex[0] * ey[2], ex[0] * ey[1] - ex[1] * ey[0]];
  return { moments: [A[0][0], A[1][1], A[2][2]], axes };
}

/** An axis-aligned box as 12 outward triangles (used by tests and as a stand-in shape). */
export function boxMesh(min, max) {
  const [x0, y0, z0] = min, [x1, y1, z1] = max;
  const positions = [x0, y0, z0, x1, y0, z0, x1, y1, z0, x0, y1, z0, x0, y0, z1, x1, y0, z1, x1, y1, z1, x0, y1, z1];
  const indices = [
    0, 2, 1, 0, 3, 2, // -z
    4, 5, 6, 4, 6, 7, // +z
    0, 1, 5, 0, 5, 4, // -y
    3, 6, 2, 3, 7, 6, // +y
    0, 4, 7, 0, 7, 3, // -x
    1, 2, 6, 1, 6, 5, // +x
  ];
  return { positions, indices };
}
