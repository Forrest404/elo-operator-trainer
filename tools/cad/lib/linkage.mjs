// The gripper's cam linkage, in the plane of its pivots.

/**
 * A four-bar linkage drawn in one pose: the crank turns about A and carries pin B, the follower
 * turns about D and carries pin C, and a rod of fixed length joins B to C. Returns a function
 * giving how far the follower has turned (radians, same sense as the crank) for a crank angle,
 * or NaN where the rod cannot reach.
 */
export function fourBar({ A, B, C, D }) {
  const rod = Math.hypot(C[0] - B[0], C[1] - B[1]);
  const r = Math.hypot(C[0] - D[0], C[1] - D[1]);
  const start = Math.atan2(C[1] - D[1], C[0] - D[0]);
  // which side of the line D-B the pin C sits on; the linkage stays on that side
  const side = Math.sign((B[0] - D[0]) * (C[1] - D[1]) - (B[1] - D[1]) * (C[0] - D[0])) || 1;
  return (angle) => {
    const c = Math.cos(angle), s = Math.sin(angle);
    const bx = A[0] + c * (B[0] - A[0]) - s * (B[1] - A[1]);
    const by = A[1] + s * (B[0] - A[0]) + c * (B[1] - A[1]);
    const dx = bx - D[0], dy = by - D[1];
    const d = Math.hypot(dx, dy);
    if (d > rod + r || d < Math.abs(rod - r) || d === 0) return NaN;
    const along = (r * r - rod * rod + d * d) / (2 * d);
    const off = Math.sqrt(Math.max(0, r * r - along * along));
    const cx = (along * dx - side * off * dy) / d;
    const cy = (along * dy + side * off * dx) / d;
    let turned = Math.atan2(cy, cx) - start;
    while (turned > Math.PI) turned -= 2 * Math.PI;
    while (turned < -Math.PI) turned += 2 * Math.PI;
    return turned;
  };
}

/** c0 + c1 x + c2 x^2 + ... */
export const polyval = (c, x) => c.reduceRight((acc, k) => acc * x + k, 0);

/** Least-squares polynomial of the given degree through the samples; coefficients low order first. */
export function polyfit(xs, ys, degree) {
  const n = degree + 1;
  const M = Array.from({ length: n }, () => new Array(n + 1).fill(0));
  for (let k = 0; k < xs.length; k++) {
    const pow = [1];
    for (let i = 1; i < 2 * n; i++) pow.push(pow[i - 1] * xs[k]);
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < n; j++) M[i][j] += pow[i + j];
      M[i][n] += pow[i] * ys[k];
    }
  }
  // Gaussian elimination with partial pivoting
  for (let i = 0; i < n; i++) {
    let p = i;
    for (let r = i + 1; r < n; r++) if (Math.abs(M[r][i]) > Math.abs(M[p][i])) p = r;
    [M[i], M[p]] = [M[p], M[i]];
    for (let r = 0; r < n; r++) {
      if (r === i) continue;
      const f = M[r][i] / M[i][i];
      for (let c = i; c <= n; c++) M[r][c] -= f * M[i][c];
    }
  }
  return M.map((row, i) => row[n] / row[i]);
}
