// One collision shape fitted round a cloud of points, in the frame the points are given in.
import { fitBox, fitCapsule, fitCylinder, fitTurnedBox, supportPoints } from './fit.mjs';

const AXIS = { x: 0, y: 1, z: 2 };

/** The two ends of a shape lying along one of the frame's axes. */
function ends(f) {
  const from = [...f.center];
  const to = [...f.center];
  from[f.axis] -= f.halfLength;
  to[f.axis] += f.halfLength;
  return { from, to };
}

/**
 * spec.type: 'box' (sides along the frame's axes; or with spec.turn: 'x' | 'y' | 'z', turned about
 * that axis to lie along a slanted part), 'cylinder' or 'capsule' (along spec.axis:
 * 'x' | 'y' | 'z'; a capsule's round ends stop where the points do), or 'hull' (at most
 * spec.points of the outermost points; the physics engine wraps a convex skin round them).
 */
export function fitShape(spec, pts) {
  if (!pts.length) throw new Error(`a ${spec.type} has no points to fit`);
  switch (spec.type) {
    case 'box': {
      if (spec.turn) {
        const b = fitTurnedBox(pts, AXIS[spec.turn]);
        return { type: 'box', pos: b.center, half: b.half, axes: b.axes };
      }
      const b = fitBox(pts);
      return { type: 'box', pos: b.center, half: b.half };
    }
    case 'cylinder': {
      const c = fitCylinder(pts, AXIS[spec.axis]);
      return { type: 'cylinder', ...ends(c), radius: c.radius };
    }
    case 'capsule': {
      const c = fitCapsule(pts, AXIS[spec.axis]);
      return { type: 'capsule', ...ends(c), radius: c.radius };
    }
    case 'hull':
      return { type: 'hull', points: supportPoints(pts, spec.points ?? 32).map((p) => [...p]) };
    default:
      throw new Error(`unknown shape type "${spec.type}"`);
  }
}
