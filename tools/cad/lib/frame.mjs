// From the CAD's frame (centimetres; X forward, Y left, Z up) to the trainer's
// (metres; X right, Y up, forward along -Z), with the floor at y = 0.

export const CM = 0.01;

/** `groundZ` is the height of the floor in the CAD, in centimetres. */
export function makeFrame(groundZ) {
  return {
    groundZ,
    /** A CAD point (cm) as a trainer point (m). */
    point: ([x, y, z]) => [-y * CM, (z - groundZ) * CM, -x * CM],
    /** A CAD direction as a trainer direction (same length). */
    vector: ([x, y, z]) => [-y, z, -x],
    /**
     * A part's placement (row-major 4x4, part frame to CAD world, cm) as a placement into the
     * trainer's axes. Lengths stay in centimetres so the result is still a rigid transform.
     */
    matrix: (T) => [
      -T[4], -T[5], -T[6], -T[7],
      T[8], T[9], T[10], T[11] - groundZ,
      -T[0], -T[1], -T[2], -T[3],
      0, 0, 0, 1,
    ],
  };
}
