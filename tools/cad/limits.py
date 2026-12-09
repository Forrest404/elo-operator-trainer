"""
Work out how far each joint can turn before parts of the robot run into each other.

Runs in Blender (for its triangle-overlap test), on the CAD read-out and the parts list that
`node tools/cad/build_description.mjs --parts` writes beside it:

    /Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup \
        --python tools/cad/limits.py -- <folder of the CAD read-out> [joint names...]

For each joint it turns the link below the joint, a few degrees at a time, until one of its bodies
runs into a body of the link above the joint: the joint's own stop. (An arm reaching the body or
the other arm depends on the other joints too, and is left to the physics.) Two surfaces count as
running into each other only where the moving one travels INTO the other: surfaces that slide
along each other (a bearing in its seat, the motor horn in its socket, the face plate inside the
head shell) cut through each other at every angle and are not stops. Where two bodies are drawn
overlapping in the CAD, so that they block whichever way the joint turns (a servo horn on its
spline, a flange drawn 2 mm into the plate it sits on), the slice along the axis where they
overlap is left out for those two bodies: a stop elsewhere along the axis, or against another
body (a stop tab, a screw head), still counts.

Three things the sweep cannot settle are set below, each with its reason: left-arm joints whose
parts are drawn sitting on their stop in the CAD pose take the right arm's range (SAME_AS), and
the neck, which has no stop in the CAD, keeps the view limits the trainer already used (NO_STOP).

The result goes to robot/limits.json, a small margin inside the angle of contact;
`npm run robot:describe` then puts it into the robot description.
"""
import json
import math
import os
import sys
import time

import numpy as np
from mathutils.bvhtree import BVHTree

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
MARGIN = math.radians(2.0)     # stop this far short of contact
STEP = math.radians(3.0)       # sweep step before homing in on the contact angle
TRAVEL = math.pi               # nothing turns more than half a turn each way from the CAD pose
SMALL = 0.008                  # bodies under 8 mm across (screws, board parts) are ignored
HEAD_ON = 0.3                  # a surface is hit, not slid along, when the motion is over ~17 degrees into it
SLICE = 0.002                  # margin on a slice along the axis where bodies are drawn overlapping

# joint: (joint to copy, +1 same sense or -1 mirrored sense, why)
SAME_AS = {
    'L_j1': ('R_j1', -1, 'the left shoulder is drawn sitting on its stop in the CAD pose; the right has the CAD\'s own limits'),
    'L_j2': ('R_j2', +1, 'the left shoulder shell is an older one-piece copy that blocks the arm at 22 degrees'),
    'L_j5': ('R_j5', -1, 'the left forearm is drawn sitting on its stop in the CAD pose'),
}
# joint: (range in degrees, why), used only where the sweep finds no stop
NO_STOP = {
    'pan': ((-90.0, 90.0), 'no stop in the CAD; the view limit the trainer already used'),
    'tilt': ((-40.0, 35.0), 'no stop in the CAD (the face turns inside the head shell); the view limit the trainer already used'),
}


def load_parts(cad_dir):
    """Every solid body as (link, name, vertices in metres [n,3], triangles [m,3])."""
    with open(os.path.join(cad_dir, 'robot_parts.json')) as f:
        parts = json.load(f)['parts']
    files = {}
    out = []
    for p in parts:
        if not p['solid'] or not p['mesh']:
            continue
        m = p['mesh']
        if m['file'] not in files:
            files[m['file']] = np.fromfile(os.path.join(cad_dir, m['file']), dtype=np.uint8)
        raw = files[m['file']]
        v = np.frombuffer(raw, dtype=np.float32, count=m['floats'], offset=m['offset']).reshape(-1, 3).astype(np.float64)
        t = np.frombuffer(raw, dtype=np.uint32, count=m['indices'], offset=m['offset'] + 4 * m['floats']).reshape(-1, 3)
        M = np.array(p['matrix']).reshape(4, 4)
        v = (v @ M[:3, :3].T + M[:3, 3]) * 0.01
        if np.linalg.norm(v.max(axis=0) - v.min(axis=0)) < SMALL:
            continue
        out.append((p['link'], '%s / %s' % (p['part'].split('+')[-1], p['body']), v, t.astype(np.int64)))
    return out


def merged(bodies):
    """One vertex array, one triangle array, and the body each triangle belongs to."""
    vs, ts, owner, base = [], [], [], 0
    for i, (_, _, v, t) in enumerate(bodies):
        vs.append(v)
        ts.append(t + base)
        owner.append(np.full(len(t), i, dtype=np.int64))
        base += len(v)
    return np.concatenate(vs), np.concatenate(ts), np.concatenate(owner)


def tree(v, t):
    return BVHTree.FromPolygons(v.tolist(), t.tolist(), all_triangles=True, epsilon=0.0)


def normals(v, t):
    n = np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]])
    length = np.linalg.norm(n, axis=1, keepdims=True)
    return np.divide(n, length, out=np.zeros_like(n), where=length > 1e-14)


def rotation(axis, angle):
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    C = 1 - c
    return np.array([
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ])


class Sweep:
    def __init__(self, joint, child_bodies, fixed_bodies):
        self.pos = np.array(joint['pos'])
        self.axis = np.array(joint['axis'])
        self.child = child_bodies
        self.fixed = fixed_bodies
        self.cv, self.ct, self.cowner = merged(child_bodies)
        fv, ft, self.fowner = merged(fixed_bodies)
        self.fixed_tree = tree(fv, ft)
        self.fn = normals(fv, ft)
        self.cn = normals(self.cv, self.ct)
        self.cc = self.cv[self.ct].mean(axis=1)
        self.slices = {}
        self.fc = fv[ft].mean(axis=1)
        self.evals = 0

    def contacts(self, angle):
        """Head-on overlaps with the joint at `angle`: body pair, and where it is around the axis
        (distance from the axis and position along it, of the moving and of the fixed triangle)."""
        self.evals += 1
        R = rotation(self.axis, angle)
        v = (self.cv - self.pos) @ R.T + self.pos
        hits = tree(v, self.ct).overlap(self.fixed_tree)
        if not hits:
            return []
        h = np.array(hits, dtype=np.int64)
        # the way each moving triangle travels as the joint turns
        arm = (self.cc[h[:, 0]] - self.pos) @ R.T
        travel = np.cross(self.axis, arm)
        length = np.linalg.norm(travel, axis=1, keepdims=True)
        travel = np.divide(travel, length, out=np.zeros_like(travel), where=length > 1e-12)
        into_fixed = np.abs(np.einsum('ij,ij->i', travel, self.fn[h[:, 1]]))
        into_moving = np.abs(np.einsum('ij,ij->i', travel, self.cn[h[:, 0]] @ R.T))
        keep = np.maximum(into_fixed, into_moving) > HEAD_ON
        h, arm = h[keep], arm[keep]
        far = self.fc[h[:, 1]] - self.pos
        za, zb = arm @ self.axis, far @ self.axis
        ra = np.linalg.norm(arm - np.outer(za, self.axis), axis=1)
        rb = np.linalg.norm(far - np.outer(zb, self.axis), axis=1)
        return list(zip(self.cowner[h[:, 0]].tolist(), self.fowner[h[:, 1]].tolist(), ra.tolist(), za.tolist(), rb.tolist(), zb.tolist()))

    def find_drawn_overlapping(self):
        eps = math.radians(0.25)
        a, b = self.contacts(eps), self.contacts(-eps)
        both = {(c, f) for c, f, *_ in a} & {(c, f) for c, f, *_ in b}
        found = {}
        for c, f, ra, za, rb, zb in a + b:
            if (c, f) not in both:
                continue
            lo_hi = found.setdefault((c, f), [math.inf, -math.inf])
            lo_hi[0] = min(lo_hi[0], za - SLICE, zb - SLICE)
            lo_hi[1] = max(lo_hi[1], za + SLICE, zb + SLICE)
        self.slices = found

    def blocked(self, angle):
        out = set()
        for c, f, ra, za, rb, zb in self.contacts(angle):
            lo, hi = self.slices.get((c, f), (1.0, -1.0))
            if lo <= za <= hi or lo <= zb <= hi:
                continue
            out.add((c, f))
        return out

    def limit(self, sign):
        """(angle of first contact or None, what touched)."""
        if self.blocked(sign * math.radians(0.25)):
            # already against a stop on this side in the CAD pose
            hit = self.blocked(sign * math.radians(0.25))
            return 0.0, self.describe(hit)
        free, a = 0.0, 0.0
        while a < TRAVEL:
            a = min(TRAVEL, a + STEP)
            hit = self.blocked(sign * a)
            if hit:
                lo, hi, what = free, a, hit
                for _ in range(6):
                    mid = (lo + hi) / 2
                    h = self.blocked(sign * mid)
                    if h:
                        hi, what = mid, h
                    else:
                        lo = mid
                return sign * lo, self.describe(what)
            free = a
        return None, None

    def describe(self, hit):
        c, f = sorted(hit)[0]
        return '%s (%s) meets %s (%s)' % (self.child[c][1], self.child[c][0], self.fixed[f][1], self.fixed[f][0])


def main():
    args = sys.argv[sys.argv.index('--') + 1:]
    cad_dir, only = args[0], args[1:]
    with open(os.path.join(REPO, 'src/robot/elo/description.json')) as f:
        d = json.load(f)
    with open(os.path.join(REPO, 'robot/motors.json')) as f:
        motors = json.load(f)['motors']
    out_file = os.path.join(REPO, 'robot/limits.json')
    result = {'joints': {}}
    if os.path.exists(out_file):
        with open(out_file) as f:
            result = json.load(f)
    result['note'] = ('How far each joint turns from the CAD pose (radians). Worked out by tools/cad/limits.py: the joint is '
                      'turned until parts meet, then backed off %.0f degrees; `stop` says what met. Edit a range here to '
                      'override it, then run `npm run robot:describe`.' % math.degrees(MARGIN))

    bodies = load_parts(cad_dir)
    # motor-driven hinges only; fingers follow the gripper motor and wheels turn freely
    todo = [j for j in d['joints'] if j['type'] == 'hinge' and j['motor'] and not j['name'].endswith('_grip')]
    for j in todo:
        if only and j['name'] not in only:
            continue
        t0 = time.time()
        # a joint's own stop is between the two links it joins; an arm reaching the body or the
        # other arm depends on the other joints and is left to the physics
        sweep = Sweep(j, [b for b in bodies if b[0] == j['child']], [b for b in bodies if b[0] == j['parent']])
        sweep.find_drawn_overlapping()
        lo, lo_what = sweep.limit(-1)
        hi, hi_what = sweep.limit(+1)
        travel = motors[j['motor']].get('travel_deg')
        cap = math.radians(travel) / 2 if travel else TRAVEL
        rng = [-cap if lo is None else max(-cap, min(0.0, lo + MARGIN)), cap if hi is None else min(cap, max(0.0, hi - MARGIN))]
        result['joints'][j['name']] = {
            'range': [round(rng[0], 4), round(rng[1], 4)],
            'degrees': [round(math.degrees(rng[0]), 1), round(math.degrees(rng[1]), 1)],
            'stop': [lo_what or 'nothing in half a turn', hi_what or 'nothing in half a turn'],
        }
        print('%-6s %7.1f .. %6.1f deg   %d tests, %.0f s   %d slices drawn overlapping\n        - %s\n        + %s' % (
            j['name'], math.degrees(rng[0]), math.degrees(rng[1]), sweep.evals, time.time() - t0, len(sweep.slices),
            lo_what or 'free', hi_what or 'free'), flush=True)
    for name, ((lo, hi), why) in NO_STOP.items():
        e = result['joints'].get(name)
        if e and e['stop'] == ['nothing in half a turn', 'nothing in half a turn']:
            e.update(range=[round(math.radians(lo), 4), round(math.radians(hi), 4)], degrees=[lo, hi], stop=[why, why])
    for name, (other, sense, why) in SAME_AS.items():
        if name in result['joints'] and other in result['joints']:
            lo, hi = result['joints'][other]['range']
            rng = [lo, hi] if sense > 0 else [-hi, -lo]
            result['joints'][name] = {
                'range': rng,
                'degrees': [round(math.degrees(rng[0]), 1), round(math.degrees(rng[1]), 1)],
                'stop': ['as %s: %s' % (other, why)] * 2,
            }
    with open(out_file, 'w') as f:
        json.dump(result, f, indent=1)
        f.write('\n')
    for name, e in result['joints'].items():
        print('%-6s %7.1f .. %6.1f deg' % (name, e['degrees'][0], e['degrees'][1]))


main()
