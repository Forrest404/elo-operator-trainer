"""Find surfaces that would shimmer ("z-fight") in the headset: faces of two different objects lying
in the same plane, facing the same way, and overlapping. Run on the built scene:

    Blender -b blender/kitchen.blend --python blender/check_overlaps.py

Prints one line per pair of objects with the overlapping area, and OVERLAPS <count> at the end.
build_kitchen.py's geometry should leave this at 0.
"""
import bpy, sys
from collections import defaultdict
from mathutils import Vector

MIN_FACE = 1e-4   # m^2: ignore faces smaller than 1 cm^2
MIN_OVERLAP = 0.5e-4  # m^2
GAP = 0.0004      # m: planes closer than this fight at a few metres' distance
CELL = 0.001


def clip(subject, clipper):
    """Sutherland-Hodgman: the part of convex polygon `subject` inside convex polygon `clipper` (2D, CCW)."""
    out = subject
    n = len(clipper)
    for i in range(n):
        a, b = clipper[i], clipper[(i + 1) % n]
        inp, out = out, []
        if not inp:
            break
        ex, ey = b[0] - a[0], b[1] - a[1]
        def side(p):
            return ex * (p[1] - a[1]) - ey * (p[0] - a[0])
        s = inp[-1]
        for e in inp:
            se, ss = side(e), side(s)
            if se >= 0:
                if ss < 0:
                    t = ss / (ss - se)
                    out.append((s[0] + t * (e[0] - s[0]), s[1] + t * (e[1] - s[1])))
                out.append(e)
            elif ss >= 0:
                t = ss / (ss - se)
                out.append((s[0] + t * (e[0] - s[0]), s[1] + t * (e[1] - s[1])))
            s = e
    return out


def area(poly):
    return 0.5 * sum(poly[i][0] * poly[(i + 1) % len(poly)][1] - poly[(i + 1) % len(poly)][0] * poly[i][1] for i in range(len(poly)))


def basis(n):
    a = Vector((1, 0, 0)) if abs(n.x) < 0.9 else Vector((0, 1, 0))
    u = n.cross(a).normalized()
    return u, n.cross(u)


dg = bpy.context.evaluated_depsgraph_get()
buckets = defaultdict(list)
for o in bpy.context.scene.objects:
    if o.type != 'MESH' or o.name.startswith(('COL_', 'ZONE_', 'SPAWN_')) or o.hide_render:
        continue
    ev = o.evaluated_get(dg)
    me = ev.to_mesh()
    mw = o.matrix_world
    nm = mw.to_3x3().inverted().transposed()
    for p in me.polygons:
        if p.area < MIN_FACE:
            continue
        n = (nm @ p.normal).normalized()
        pts = [mw @ me.vertices[i].co for i in p.vertices]
        d = n.dot(pts[0])
        key = (round(n.x, 2), round(n.y, 2), round(n.z, 2))
        buckets[key].append((d, o.name, n, pts))
    ev.to_mesh_clear()

found = defaultdict(float)
for key, faces in buckets.items():
    faces.sort(key=lambda f: f[0])
    n = faces[0][2]
    u, v = basis(n)
    flat = [(d, name, [(p.dot(u), p.dot(v)) for p in pts]) for d, name, _, pts in faces]
    j0 = 0
    for i, (d, name, poly) in enumerate(flat):
        while flat[j0][0] < d - GAP:
            j0 += 1
        if area(poly) < 0:
            poly = poly[::-1]
        xs = [p[0] for p in poly]; ys = [p[1] for p in poly]
        for j in range(j0, i):
            d2, name2, poly2 = flat[j]
            if name2 == name:
                continue
            xs2 = [p[0] for p in poly2]; ys2 = [p[1] for p in poly2]
            if max(xs2) <= min(xs) or min(xs2) >= max(xs) or max(ys2) <= min(ys) or min(ys2) >= max(ys):
                continue
            q = poly2 if area(poly2) > 0 else poly2[::-1]
            inter = clip(q, poly)
            if len(inter) >= 3:
                a = abs(area(inter))
                if a > MIN_OVERLAP:
                    found[tuple(sorted((name, name2))) + (key,)] += a

rows = sorted(found.items(), key=lambda kv: -kv[1])
for (a, b, key), ar in rows:
    print(f'OVERLAP {ar * 1e4:8.1f} cm2  {a}  |  {b}  normal {key}')
print('OVERLAPS', len(rows))
