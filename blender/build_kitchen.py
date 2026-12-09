"""Builds the kitchen environment, its moving parts and its physical props, then exports
public/assets/kitchen.glb (without baked lighting; run bake_kitchen.py afterwards for that).

Run headless:  Blender -b --factory-startup --python blender/build_kitchen.py
Needs the Poly Haven assets:  python3 blender/fetch_assets.py

Room: 6 m (X) x 5 m (Y), 2.6 m ceiling, origin at floor centre. The robot spawns at SPAWN_Robot
facing +Y (towards the back counter). Real-world sizes throughout (metres, kilograms).

Physics metadata (exported as glTF extras):
  * Dynamic props: root object has body='dynamic', mass, friction, kind, label. Mass and friction
    come from kitchen/objects.json, by label.
    Their collision shapes are child empties named COL_*.
  * Moving parts (doors, drawers): root empty named PART_* with joint='hinge'|'slide', axis (in the
    root's own frame, glTF axes), range [closed=0, open], mass, damping, frictionloss, catch (holding
    force/torque near closed), catchRange. Its COL_* children move with it.
  * Static geometry: COL_* empties anywhere else (world-space boxes/cylinders).
  * COL_* empty props: shape='box' (hx, hy, hz), 'cyl' (hh, r) or 'ball' (r).
    Extents are in glTF (Y-up) terms: hy is the vertical half-extent.
  * ZONE_* empties: task zones (box: hx, hy, hz). SPAWN_Robot: robot start.
"""
import bpy, bmesh, json, math, os, sys
import numpy as np
from mathutils import Vector
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import importlib, common, textures, kitchen_materials
importlib.reload(common); importlib.reload(textures); importlib.reload(kitchen_materials)
from common import *
from textures import kraft, quartz, textured
from kitchen_materials import scanned, plain, PH as PH_DIR

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_GLB = os.path.join(ROOT, 'public', 'assets', 'kitchen.glb')
OUT_BLEND = os.path.join(ROOT, 'blender', 'kitchen.blend')
D = math.radians
with open(os.path.join(ROOT, 'kitchen', 'objects.json')) as _f:
    OBJ = json.load(_f)  # every weight and friction, by label

# ---- sized for the robot (docs/specs/2026-12-09-robot-fit-kitchen-design.md; checked by tests/KitchenFit.test.ts) ----
KICK_H = 0.17       # toe kick height: the robot's base (0.147 m tall) slides under the fronts
KICK_IN = 0.17      # how far the toe kick is set back from the fronts: as far as the base goes before its column meets them
HANDLE_OUT = 0.038  # handle bar centre, out from the front: the fingertips pass 15 mm behind the bar's centre
LOOSE_DECOR = {'Kettle', 'Toaster', 'Cutting board', 'Fruit bowl', 'Fruit', 'Utensil jug', 'Cleaner', 'Wine bottles', 'Basket', 'Pot plant'}

reset_scene()
K = collection('Kitchen')      # fixed: baked lighting
PA = collection('Parts')       # doors and drawers: baked closed, move in the app
P = collection('Props')        # loose items
PH = collection('Physics')     # collider / zone helpers

# ---------------- materials ----------------
M = dict(
    floor=scanned('Floor_Laminate', 'laminate_floor_02', 2048, rough_scale=0.9),
    wall=plain('Wall_Paint', srgb('#EDEAE3'), rough=0.88),
    ceiling=plain('Ceiling_Paint', srgb('#F4F3EF'), rough=0.92),
    oak=scanned('Oak_Veneer', 'oak_veneer_01', 1024, rough_scale=0.85),
    quartz=textured(plain('Worktop_Quartz', (1, 1, 1), rough=0.16, coat=0.3), quartz()),
    tiles=scanned('Splash_Tiles', 'long_white_tiles', 1024, rough_scale=0.6),
    front=plain('Cabinet_Sage', srgb('#7C8B78'), rough=0.5),
    white_cab=plain('Cabinet_White', srgb('#F1F0EB'), rough=0.42),
    carcass=plain('Carcass_White', srgb('#E9E7E1'), rough=0.6),
    kick=plain('Toe_Kick', srgb('#2B2B29'), rough=0.8),
    steel=plain('Brushed_Steel', srgb('#C6C8CA'), rough=0.3, metal=1.0),
    chrome=plain('Chrome', srgb('#E6E6E6'), rough=0.06, metal=1.0),
    black_glass=plain('Black_Glass', srgb('#0B0B0D'), rough=0.05, coat=1.0),
    black_steel=plain('Black_Steel', srgb('#1D1D1E'), rough=0.42, metal=0.8),
    black_plastic=plain('Black_Plastic', srgb('#1A1A1A'), rough=0.55),
    white_plastic=plain('White_Plastic', srgb('#EEEEEA'), rough=0.35),
    shelf_glass=plain('Shelf_Glass', srgb('#D8E6E4'), rough=0.05, alpha=0.25),
    frame=plain('Window_Frame', srgb('#F2F2F0'), rough=0.45),
    light=plain('Light_Panel', srgb('#FFFFFF'), rough=0.5, emit=(1.0, 0.95, 0.88), emit_strength=8.0),
    terracotta=plain('Terracotta', srgb('#B8643F'), rough=0.85),
    towel=scanned('Tea_Towel', 'terry_cloth', 512, tint=(0.75, 0.82, 0.9)),
    # props
    mug=plain('Ceramic_Mug', srgb('#3F6F8F'), rough=0.3, coat=1.0),
    mug2=plain('Ceramic_Mug_Sand', srgb('#D9CBB5'), rough=0.35, coat=1.0),
    ceramic=plain('Ceramic_White', srgb('#F4F2EC'), rough=0.3, coat=1.0),
    stoneware=plain('Stoneware_Grey', srgb('#8E918C'), rough=0.5, coat=0.6),
    glass=plain('Glass_Clear', srgb('#E4EEF0'), rough=0.03, alpha=0.18),
    jar_lid=plain('Jar_Lid', srgb('#B9A37E'), rough=0.6),
    pasta=plain('Pasta', srgb('#E3C27A'), rough=0.8),
    rice=plain('Rice', srgb('#F0EDE4'), rough=0.9),
    can=plain('Can_Red', srgb('#C7161E'), rough=0.28, metal=0.9),
    can_top=plain('Can_Alu', srgb('#D7D8DA'), rough=0.25, metal=1.0),
    pet=plain('PET_Bottle', srgb('#BFE3F2'), rough=0.05, alpha=0.4),
    cap=plain('Bottle_Cap', srgb('#1D5FB8'), rough=0.4),
    paper=plain('Paper', srgb('#ECEAE2'), rough=0.95),
    kraft=textured(plain('Kraft_Box', (1, 1, 1), rough=0.9), kraft()),
    banana=plain('Banana_Peel', srgb('#E0BE3C'), rough=0.7),
    banana_dark=plain('Banana_Bruise', srgb('#5A4423'), rough=0.8),
    apple=plain('Apple_Red', srgb('#B3202A'), rough=0.35),
    stem=plain('Apple_Stem', srgb('#4A3520'), rough=0.8),
    carton=plain('Carton_White', srgb('#F3F1EA'), rough=0.6),
    carton_blue=plain('Carton_Blue', srgb('#2E64B0'), rough=0.6),
    carton_orange=plain('Carton_Orange', srgb('#EE8A1F'), rough=0.6),
    egg_box=plain('Egg_Box', srgb('#C9BFA6'), rough=0.95),
    butter=plain('Butter_Pack', srgb('#F2D35B'), rough=0.6),
    pan=plain('Pan_Nonstick', srgb('#2A2A2B'), rough=0.5, metal=0.3),
    sky=plain('Window_View', srgb('#BFD9EA'), rough=1.0, emit=(0.78, 0.88, 0.95), emit_strength=2.5),
)

FRICTION = dict(quartz=0.5, wood=0.5, floor=0.45, steel=0.35, wall=0.5, plastic=0.5, ceramic=0.55)


def uv_cube(obj, size=1.0):
    bpy.context.view_layer.objects.active = obj
    for o in bpy.context.selected_objects:
        o.select_set(False)
    obj.select_set(True)
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_all(action='SELECT')
    bpy.ops.uv.cube_project(cube_size=size)
    bpy.ops.object.mode_set(mode='OBJECT')
    return obj


# texture world size (m) per scanned material, for cube projection
UV = {'Floor_Laminate': 2.0, 'Oak_Veneer': 1.2, 'Worktop_Quartz': 1.0, 'Splash_Tiles': 0.9, 'Tea_Towel': 0.3}


def tex_uv(o):
    """Cube-project UVs at the real-world scale of the object's scanned material."""
    m = o.data.materials[0] if o.data and o.data.materials else None
    if m is not None and m.name in UV:
        uv_cube(o, UV[m.name])
    return o


# ---------------- collider helpers ----------------
def col_box(name, center, dims, parent_obj=None, rot_z=0.0, friction=0.5, restitution=0.1):
    e = empty('COL_' + name, center, PH, size=0.02, display='CUBE')
    e.rotation_euler = (0, 0, rot_z)
    e['shape'] = 'box'
    e['hx'], e['hy'], e['hz'] = dims[0] / 2, dims[2] / 2, dims[1] / 2
    e['friction'], e['restitution'] = friction, restitution
    if parent_obj is not None:
        parent(e, parent_obj)
    return e


def col_cyl(name, center, r, h, parent_obj=None, friction=0.5, restitution=0.1):
    e = empty('COL_' + name, center, PH, size=0.02, display='CIRCLE')
    e['shape'] = 'cyl'
    e['hh'], e['r'] = h / 2, r
    e['friction'], e['restitution'] = friction, restitution
    if parent_obj is not None:
        parent(e, parent_obj)
    return e


def col_ball(name, center, r, parent_obj=None):
    e = empty('COL_' + name, center, PH, size=0.02, display='SPHERE')
    e['shape'] = 'ball'
    e['r'] = r
    if parent_obj is not None:
        parent(e, parent_obj)
    return e


def col_ring(name, center, r, h, wall, n, parent_obj=None, z0=None, friction=0.5):
    """Hollow cylinder wall as n boxes (for mugs, glasses, bins, bowls)."""
    cx, cy, cz = center
    zc = cz if z0 is None else z0 + h / 2
    seg = 2 * math.pi * r / n * 1.08
    out = []
    for i in range(n):
        a = 2 * math.pi * i / n
        out.append(col_box(f'{name}_w{i}', (cx + r * math.cos(a), cy + r * math.sin(a), zc), (seg, wall, h), parent_obj,
                           rot_z=a + math.pi / 2, friction=friction))
    return out


def solid(name, dims, center, material, bevel=0.002, collide=True, friction=0.5, col=None, rot_z=0.0, parent_obj=None):
    o = box(name, dims, center, material, col or K, bevel=bevel, rot=(0, 0, rot_z))
    tex_uv(o)
    if collide:
        col_box(name, center, dims, parent_obj, rot_z=rot_z, friction=friction)
    return o


def hollow(name, r_bottom, r_top, h, wall, loc, material, col, verts=40):
    """Open-top vessel: cone/cylinder side + bottom, thickened inward."""
    bpy.ops.mesh.primitive_cone_add(vertices=verts, radius1=r_bottom, radius2=r_top, depth=h,
                                    location=(loc[0], loc[1], loc[2] + h / 2), end_fill_type='NGON')
    o = bpy.context.active_object
    bm = bmesh.new()
    bm.from_mesh(o.data)
    top = [f for f in bm.faces if all(v.co.z > h / 2 - 1e-5 for v in f.verts)]
    bmesh.ops.delete(bm, geom=top, context='FACES')
    bm.to_mesh(o.data)
    bm.free()
    sol = o.modifiers.new('Solidify', 'SOLIDIFY')
    sol.thickness = wall
    sol.offset = -1
    o = common._finish(o, name, material, col, bevel=0.0, angle=60)
    o.modifiers.move(o.modifiers.find('Solidify'), 0)
    return o


# ---------------- frames and moving parts ----------------
class Frame:
    """Build in a local frame (x along the wall, wall at y=0, front towards -y, z up), then place it.
    Everything added is parented to the frame root, which is moved into place by done()."""

    def __init__(self, name, origin, rot):
        self.root = empty(f'RUN_{name}', (0, 0, 0), K, size=0.1)
        self.origin, self.rot, self.items = origin, rot, []

    def add(self, *objs):
        self.items.extend(objs)
        return objs[0] if len(objs) == 1 else objs

    def w(self, lx, ly, lz):
        c, s = math.cos(self.rot), math.sin(self.rot)
        return (self.origin[0] + lx * c - ly * s, self.origin[1] + lx * s + ly * c, lz)

    def done(self):
        for o in self.items:
            if o.parent is None:
                parent(o, self.root)
        self.root.location = self.origin
        self.root.rotation_euler = (0, 0, self.rot)
        bpy.context.view_layer.update()


def blender_to_gltf(v):
    return [v[0], v[2], -v[1]]


def part_root(name, pivot, joint, axis, travel, mass, damping, friction, catch, catch_range, label):
    """A moving part's pivot. axis is in Blender axes of the (unrotated) local frame."""
    e = empty(f'PART_{name}', pivot, PA, size=0.05, display='ARROWS')
    e['joint'], e['axis'], e['range'] = joint, blender_to_gltf(axis), [0.0, travel]
    e['mass'], e['damping'], e['frictionloss'] = mass, damping, friction
    e['catch'], e['catchRange'], e['label'] = catch, catch_range, label
    return e


def pull_bar(name, center, length, part, axis='X'):
    """Bar handle on two standoffs, with a collider the claw can grip."""
    cx, cy, cz = center
    bar = cyl(f'{name}_Bar', 0.0065, length, center, M['steel'], PA, axis=axis, verts=16)
    parent(bar, part)
    for j, s in enumerate((-1, 1)):
        off = (s * (length / 2 - 0.02), 0, 0) if axis == 'X' else (0, 0, s * (length / 2 - 0.02))
        st = cyl(f'{name}_Post{j}', 0.004, HANDLE_OUT, (cx + off[0], cy + HANDLE_OUT / 2, cz + off[2]), M['steel'], PA, axis='Y', verts=10)
        parent(st, part)
    dims = (length, 0.014, 0.014) if axis == 'X' else (0.014, 0.014, length)
    col_box(f'{name}_Bar', center, dims, part, friction=0.6)


def hinged_door(fr, name, x0, x1, z0, z1, yback, mat, hinge='L', thick=0.019, pull_z=None, max_open=D(110), catch=1.0, label='Cupboard door',
                damping=0.5, friction=0.3, mass=None):
    """A door whose back face is at yback, hinged on its left or right edge, opening outwards (-y).
    Hinge friction (N·m) is what makes a real cupboard door stay where you leave it."""
    w, h = x1 - x0, z1 - z0
    mass = mass if mass is not None else w * h * thick * OBJ['parts']['Cupboard door']['density']
    xh = x0 + 0.001 if hinge == 'L' else x1 - 0.001
    # pivot on the front face: the door swings clear of the carcass and of the next door
    part = part_root(name, (xh, yback - thick, z0), 'hinge', (0, 0, -1) if hinge == 'L' else (0, 0, 1), max_open, mass,
                     damping, friction, catch, D(5), label)
    c = ((x0 + x1) / 2, yback - thick / 2, (z0 + z1) / 2)
    parent(box(f'{name}_Panel', (w - 0.003, thick, h), c, mat, PA, bevel=0.0015), part)
    col_box(f'{name}_Panel', c, (w - 0.004, thick, h - 0.002), part)
    px = x1 - 0.06 if hinge == 'L' else x0 + 0.06
    pz = pull_z if pull_z is not None else z1 - 0.05
    pull_bar(name, (px, yback - thick - HANDLE_OUT, pz), min(0.16, h * 0.4), part, axis='Z')
    return fr.add(part)


def drawer(fr, name, x0, x1, z0, z1, yback, front_mat, inner_x0, inner_x1, box_depth=0.46, box_h=0.12, travel=0.4, label='Drawer', pull_z=None):
    """A drawer: front panel + open box behind it, sliding out along -y. Its weight is the table's for
    its label; what is put in it afterwards is added to that."""
    thick, t = 0.019, 0.012
    w, h = x1 - x0, z1 - z0
    bz = z0 + 0.018
    part = part_root(name, ((x0 + x1) / 2, yback, z0), 'slide', (0, -1, 0), travel, OBJ['parts'][label]['mass'], 4.0, 1.2, 4.0, 0.02, label)
    c = ((x0 + x1) / 2, yback - thick / 2, (z0 + z1) / 2)
    parent(box(f'{name}_Front', (w - 0.003, thick, h), c, front_mat, PA, bevel=0.0015), part)
    col_box(f'{name}_Front', c, (w - 0.004, thick, h - 0.002), part)
    pull_bar(name, ((x0 + x1) / 2, yback - thick - HANDLE_OUT, pull_z if pull_z is not None else z0 + h * 0.55), 0.16, part)
    ix, iw = (inner_x0 + inner_x1) / 2, inner_x1 - inner_x0
    yb0, yb1 = yback + 0.004, yback + 0.004 + box_depth
    # (name, collider size, centre, drawn size): drawn with butt joints (ends between the sides, bottom
    # inside the four walls) so no two panels have faces in the same plane
    for nm, dims, cc, drawn in (
        ('Bottom', (iw, box_depth, t), (ix, (yb0 + yb1) / 2, bz + t / 2), (iw - 2 * t, box_depth - 2 * t, t)),
        ('SideL', (t, box_depth, box_h), (inner_x0 + t / 2, (yb0 + yb1) / 2, bz + box_h / 2), None),
        ('SideR', (t, box_depth, box_h), (inner_x1 - t / 2, (yb0 + yb1) / 2, bz + box_h / 2), None),
        ('Back', (iw, t, box_h), (ix, yb1 - t / 2, bz + box_h / 2), (iw - 2 * t, t, box_h)),
        ('Inner', (iw, t, box_h), (ix, yb0 + t / 2, bz + box_h / 2), (iw - 2 * t, t, box_h)),
    ):
        parent(box(f'{name}_{nm}', drawn or dims, cc, M['carcass'], PA), part)
        col_box(f'{name}_{nm}', cc, dims, part, friction=0.6)
    return fr.add(part), (ix, (yb0 + yb1) / 2, bz + t, iw - 2 * t, box_depth - 2 * t)


def carcass(fr, name, x0, x1, z0, z1, y0, y1, shelves=(), mat=None, t=0.018, back=True, top=True):
    """Static open-front box (sides, bottom, top, back, shelves) with colliders."""
    mat = mat or M['carcass']
    cx, cy, w, d, h = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, z1 - z0
    # (name, size, centre, how much narrower the drawn panel is than its collider): the top and bottom
    # are drawn between the sides, so no two panels have faces in the same plane (they would shimmer)
    panels = [('SideL', (t, d, h), (x0 + t / 2, cy, z0 + h / 2), 0), ('SideR', (t, d, h), (x1 - t / 2, cy, z0 + h / 2), 0),
              ('Bottom', (w, d, t), (cx, cy, z0 + t / 2), 2 * t)]
    if top:
        panels.append(('Top', (w, d, t), (cx, cy, z1 - t / 2), 2 * t))
    if back:
        panels.append(('Back', (w - 2 * t, t, h - 2 * t), (cx, y1 - t / 2, z0 + h / 2), 0))
    for k, z in enumerate(shelves):
        panels.append((f'Shelf{k}', (w - 2 * t - 0.002, d - t - 0.02, t), (cx, (y0 + 0.02 + y1 - t) / 2, z + t / 2), 0))
    for nm, dims, c, inset in panels:
        fr.add(box(f'{name}_{nm}', (dims[0] - inset, dims[1], dims[2]), c, mat, K), col_box(f'{name}_{nm}', c, dims, friction=0.55))


# ---------------- items ----------------
def dyn(o, kind, label):
    """Make o a loose object: its weight and friction are the table's for this label."""
    row = OBJ['props'][label]
    o['body'], o['mass'], o['friction'], o['kind'], o['label'] = 'dynamic', row['mass'], row['friction'], kind, label
    return o


def mug(x, y, z, kind='dish', label='Mug', mat='mug', name='PROP_Mug', turn=0.0):
    """66 mm across: the claw opens 79 mm, and a mug is gripped round its body. Its handle points
    along +x, turned by `turn` about the mug's axis."""
    o = hollow(name, 0.033, 0.033, 0.1, 0.004, (x, y, z), M[mat], P)
    h = torus(f'{name}_Handle', 0.026, 0.0055, (x + 0.042, y, z + 0.052), M[mat], P, rot=(D(90), 0, 0))
    parent(h, o)
    dyn(o, kind, label)
    col_ring(name[5:], (x, y, 0), 0.03, 0.095, 0.006, 12, o, z0=z + 0.005)
    col_cyl(name[5:] + '_Bottom', (x, y, z + 0.004), 0.033, 0.008, o)
    col_box(name[5:] + '_Handle', (x + 0.057, y, z + 0.052), (0.014, 0.012, 0.06), o)
    if turn:
        o.rotation_euler = (0, 0, turn)
        bpy.context.view_layer.update()
    return o


def glass_(x, y, z, kind='dish', label='Glass', name='PROP_Glass'):
    o = hollow(name, 0.029, 0.032, 0.12, 0.003, (x, y, z), M['glass'], P)
    dyn(o, kind, label)
    col_ring(name[5:], (x, y, 0), 0.029, 0.112, 0.005, 12, o, z0=z + 0.008)
    col_cyl(name[5:] + '_Bottom', (x, y, z + 0.004), 0.029, 0.008, o)
    return o


def plate(x, y, z, kind='dish', label='Plate', name='PROP_Plate', r=0.135, mat='ceramic'):
    """A deep plate with an upright rim 25 mm tall. The claw cannot get a finger under a flat plate
    lying on a table; it pinches this rim from above."""
    prof = [(0.0, 0.0), (r - 0.006, 0.0), (r, 0.006), (r, 0.033), (r - 0.005, 0.033), (r - 0.005, 0.01), (r - 0.012, 0.008), (0.0, 0.008)]
    o = lathe(name, prof, (x, y, z), M[mat], P)
    dyn(o, kind, label)
    col_cyl(name[5:] + '_Bottom', (x, y, z + 0.004), r - 0.006, 0.008, o)
    col_ring(name[5:], (x, y, 0), r - 0.003, 0.025, 0.006, 20, o, z0=z + 0.008)
    return o


def flat_plate(x, y, z, label, name, r=0.135, mat='ceramic'):
    """A flat plate with a sloping rim, 2 cm tall: these stand in a stack in the cupboard."""
    prof = [(0.0, 0.0), (r * 0.62, 0.0), (r * 0.66, 0.004), (r * 0.7, 0.006), (r * 0.98, 0.018), (r, 0.02),
            (r * 0.97, 0.021), (r * 0.69, 0.009), (r * 0.62, 0.008), (0.0, 0.008)]
    o = lathe(name, prof, (x, y, z), M[mat], P)
    dyn(o, 'item', label)
    col_cyl(name[5:], (x, y, z + 0.01), r, 0.02, o)
    return o


def bowl(x, y, z, kind='dish', label='Bowl', name='PROP_Bowl', mat='ceramic', r=0.08):
    """A bowl r across at its rim (0.08: a cereal bowl; 0.12: a mixing bowl). Its wall is thin enough to pinch."""
    k = r / 0.08
    prof = [(0.0, 0.0), (0.042, 0.0), (0.046, 0.005), (0.062, 0.025), (0.076, 0.05), (0.08, 0.06), (0.075, 0.061),
            (0.07, 0.05), (0.058, 0.028), (0.042, 0.009), (0.0, 0.007)]
    o = lathe(name, [(a * k, b * k) for a, b in prof], (x, y, z), M[mat], P)
    dyn(o, kind, label)
    col_cyl(name[5:] + '_Bottom', (x, y, z + 0.005 * k), 0.046 * k, 0.01 * k, o)
    col_ring(name[5:], (x, y, 0), 0.066 * k, 0.05 * k, 0.008, 12 if k == 1 else 16, o, z0=z + 0.01 * k)
    return o


def lathe(name, prof, loc, material, col, verts=48):
    """Solid of revolution from a closed (r, z) profile, revolved about the local Z axis."""
    me = bpy.data.meshes.new(name)
    bm = bmesh.new()
    axis = {}
    rings = []
    for i in range(verts):
        a = 2 * math.pi * i / verts
        ring = []
        for j, (r, z) in enumerate(prof):
            if r == 0:  # points on the axis are shared by every ring
                axis.setdefault(j, bm.verts.new((0, 0, z)))
                ring.append(axis[j])
            else:
                ring.append(bm.verts.new((r * math.cos(a), r * math.sin(a), z)))
        rings.append(ring)
    for i in range(verts):
        a_, b_ = rings[i], rings[(i + 1) % verts]
        for j in range(len(prof) - 1):
            q = []
            for v in (a_[j], b_[j], b_[j + 1], a_[j + 1]):
                if v not in q:
                    q.append(v)
            if len(q) >= 3:
                bm.faces.new(q)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(me)
    bm.free()
    o = bpy.data.objects.new(name, me)
    o.location = loc
    bpy.context.scene.collection.objects.link(o)
    return common._finish(o, name, material, col, angle=50)


def jar(x, y, z, fill, label, name, h=0.18, r=0.05):
    o = hollow(name, r, r, h, 0.004, (x, y, z), M['glass'], P)
    lid = cyl(f'{name}_Lid', r + 0.002, 0.025, (x, y, z + h + 0.0125), M['jar_lid'], P, verts=40, bevel=0.003)
    inside = cyl(f'{name}_Fill', r - 0.006, h * 0.7, (x, y, z + 0.005 + h * 0.35), M[fill], P, verts=32)
    parent(lid, o); parent(inside, o)
    dyn(o, 'item', label)
    col_cyl(name[5:], (x, y, z + (h + 0.025) / 2), r + 0.002, h + 0.025, o)
    return o


def carton(x, y, z, size, mats, label, name, gable=True):
    """A drinks carton with a folded top (gable), or a plain pack (egg box, butter)."""
    w, d, h = size
    if gable:
        o = box(name, (w, d, h * 0.82), (x, y, z + h * 0.41), M[mats[0]], P, bevel=0.002)
        band = box(f'{name}_Band', (w + 0.002, d + 0.002, h * 0.3), (x, y, z + h * 0.45), M[mats[1]], P)
        # the folded top: a fin standing on the body, a little narrower so it shares no face with it
        roof = box(f'{name}_Roof', (w - 0.006, d * 0.18, h * 0.18), (x, y, z + h * 0.91), M[mats[0]], P)
        parent(band, o); parent(roof, o)
    else:
        o = box(name, (w, d, h), (x, y, z + h / 2), M[mats[0]], P, bevel=0.004)
    dyn(o, 'item', label)
    col_box(name[5:], (x, y, z + h / 2), (w, d, h), o)
    return o


def can(x, y, z):
    o = cyl('PROP_Can', 0.033, 0.122, (x, y, z + 0.061), M['can'], P, verts=40, bevel=0.004)
    t = cyl('PROP_Can_Top', 0.029, 0.003, (x, y, z + 0.1215), M['can_top'], P, verts=32)
    parent(t, o)
    dyn(o, 'trash', 'Soda can')
    col_cyl('Can', (x, y, z + 0.061), 0.033, 0.122, o)
    return o


def bottle(x, y, z):
    o = cyl('PROP_Bottle', 0.033, 0.16, (x, y, z + 0.08), M['pet'], P, verts=32, bevel=0.01)
    nk = cyl('PROP_Bottle_Neck', 0.033, 0.04, (x, y, z + 0.18), M['pet'], P, verts=32, r2=0.014)
    cp = cyl('PROP_Bottle_Cap', 0.015, 0.018, (x, y, z + 0.209), M['cap'], P, verts=24)
    parent(nk, o); parent(cp, o)
    dyn(o, 'trash', 'Plastic bottle')
    col_cyl('Bottle', (x, y, z + 0.08), 0.033, 0.16, o)
    col_cyl('Bottle_Neck', (x, y, z + 0.19), 0.016, 0.04, o)
    return o


def paper_ball(x, y, z, r=0.034):
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=r, location=(x, y, z + r))
    o = bpy.context.active_object
    rng = np.random.default_rng(11)
    for v in o.data.vertices:  # crumple
        v.co *= 1.0 + rng.uniform(-0.22, 0.12)
    o = common._finish(o, 'PROP_PaperBall', M['paper'], P, smooth=False)
    dyn(o, 'trash', 'Paper ball')
    col_ball('PaperBall', (x, y, z + r), r * 0.95, o)
    return o


def takeaway(x, y, z):
    # 64 mm wide, so the claw fits across it from above; its long side points away from the edge the robot stands at
    o = box('PROP_Takeaway', (0.064, 0.14, 0.05), (x, y, z + 0.025), M['kraft'], P, bevel=0.003)
    uv_cube(o, 0.25)
    dyn(o, 'trash', 'Takeaway box')
    col_box('Takeaway', (x, y, z + 0.025), (0.064, 0.14, 0.05), o)
    return o


def banana(x, y, z):
    o = sphere('PROP_BananaPeel', 0.05, (x, y, z + 0.012), M['banana'], P, scale=(1.7, 0.42, 0.25))
    for j, a in enumerate((-22, 22)):
        f = sphere(f'PROP_BananaFlap_{j}', 0.04, (x + 0.06, y + 0.014 * (1 if a > 0 else -1), z + 0.008), M['banana'], P, scale=(1.4, 0.3, 0.18))
        f.rotation_euler = (0, 0, D(a))
        parent(f, o)
    tip = sphere('PROP_BananaTip', 0.012, (x - 0.085, y, z + 0.012), M['banana_dark'], P)
    parent(tip, o)
    dyn(o, 'trash', 'Banana peel')
    col_box('Banana', (x + 0.01, y, z + 0.012), (0.19, 0.06, 0.024), o)
    return o


# ---------------- Poly Haven models ----------------
def ph_model(asset, name, loc, col=K, rot_z=0.0, scale=1.0, height=None, max_tris=None):
    """Import a Poly Haven glTF model as one object, standing with its base centred at loc.
    `height` rescales it to that height (m). Returns the object and its size (x, y, z).
    `max_tris` simplifies each part of a dense, smooth scan (one plant pot is 59k triangles) to that
    many triangles. Never for woven or slatted things (the basket): simplifying shreds them. Leaf
    cards are always left alone."""
    path_dir = os.path.join(PH_DIR, 'models', asset)
    path = next(os.path.join(path_dir, f) for f in os.listdir(path_dir) if f.endswith('.gltf'))
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=path)
    new = [o for o in bpy.data.objects if o not in before]
    meshes = [o for o in new if o.type == 'MESH']
    helpers = [o.name for o in new if o.type != 'MESH']
    for o in bpy.context.selected_objects:
        o.select_set(False)
    for o in meshes:
        o.select_set(True)
    bpy.context.view_layer.objects.active = meshes[0]
    bpy.ops.object.parent_clear(type='CLEAR_KEEP_TRANSFORM')
    for m in meshes:
        tris = sum(len(p.vertices) - 2 for p in m.data.polygons)
        leafy = any('leaves' in (s.material.name if s.material else '') for s in m.material_slots)
        if max_tris and tris > max_tris and not leafy:
            mod = m.modifiers.new('Decimate', 'DECIMATE')
            mod.ratio = max_tris / tris
            mod.use_collapse_triangulate = True
            with bpy.context.temp_override(object=m, active_object=m):
                bpy.ops.object.modifier_apply(modifier=mod.name)
    if len(meshes) > 1:
        bpy.ops.object.join()
    o = bpy.context.active_object
    for n in helpers:
        if n in bpy.data.objects:
            bpy.data.objects.remove(bpy.data.objects[n])
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    pts = np.array([v.co[:] for v in o.data.vertices])
    lo, hi = pts.min(0), pts.max(0)
    s = scale if height is None else height / (hi[2] - lo[2])
    for v in o.data.vertices:
        v.co = Vector(((v.co.x - (lo[0] + hi[0]) / 2) * s, (v.co.y - (lo[1] + hi[1]) / 2) * s, (v.co.z - lo[2]) * s))
    o.name = o.data.name = name
    o.location = loc
    o.rotation_mode = 'XYZ'  # the glTF importer leaves objects in quaternion mode, where the next line does nothing
    o.rotation_euler = (0, 0, rot_z)
    link(o, col)
    size = (hi - lo) * s
    if abs(math.sin(rot_z)) > 0.7:
        size = np.array([size[1], size[0], size[2]])
    return o, size


def ph_static(asset, name, loc, rot_z=0.0, height=None, collide='box', max_tris=None):
    o, size = ph_model(asset, name, loc, rot_z=rot_z, height=height, max_tris=max_tris)
    c = (loc[0], loc[1], loc[2] + size[2] / 2)
    if collide == 'box':
        col_box(name, c, tuple(size), rot_z=0.0)
    elif collide == 'cyl':
        col_cyl(name, c, max(size[0], size[1]) / 2, size[2])
    return o, size


def ph_decor(asset, name, label, loc, rot_z=0.0, height=None, collide='box', max_tris=None):
    """A scanned object standing about the kitchen: loose, with the table's weight for its label, if
    the label is in LOOSE_DECOR; fixed in place otherwise."""
    if label not in LOOSE_DECOR:
        return ph_static(asset, name, loc, rot_z=rot_z, height=height, collide=collide, max_tris=max_tris)
    o, size = ph_model(asset, f'PROP_{name}', loc, col=P, rot_z=rot_z, height=height, max_tris=max_tris)
    dyn(o, 'item', label)
    c = (loc[0], loc[1], loc[2] + size[2] / 2)
    if collide == 'box':
        col_box(name, c, tuple(size), o)
    elif collide == 'cyl':
        col_cyl(name, c, max(size[0], size[1]) / 2, size[2], o)
    elif collide == 'ring':  # an open bowl: a floor and a wall, so what is in it stays in it
        r = max(size[0], size[1]) / 2
        col_cyl(name + '_Bottom', (loc[0], loc[1], loc[2] + 0.008), r * 0.6, 0.016, o)
        col_ring(name, (loc[0], loc[1], 0), r - 0.01, size[2] - 0.016, 0.014, 14, o, z0=loc[2] + 0.016)
    return o, size


# ================= ROOM =================
W, Dp, H = 6.0, 5.0, 2.6
X0, X1, Y0, Y1 = -W / 2, W / 2, -Dp / 2, Dp / 2
solid('Floor', (W, Dp, 0.1), (0, 0, -0.05), M['floor'], bevel=0, friction=FRICTION['floor'])
solid('Ceiling', (W, Dp, 0.05), (0, 0, H + 0.025), M['ceiling'], bevel=0, collide=False)
# walls (back wall has a window opening above the sink: x -1.35..-0.45, z 1.1..2.1)
WX0, WX1, WZ0, WZ1 = -1.35, -0.45, 1.1, 2.1
solid('Wall_Back_A', (WX0 - X0, 0.1, H), ((X0 + WX0) / 2, Y1 + 0.05, H / 2), M['wall'], bevel=0, collide=False)
solid('Wall_Back_B', (X1 - WX1, 0.1, H), ((WX1 + X1) / 2, Y1 + 0.05, H / 2), M['wall'], bevel=0, collide=False)
solid('Wall_Back_Low', (WX1 - WX0, 0.1, WZ0), ((WX0 + WX1) / 2, Y1 + 0.05, WZ0 / 2), M['wall'], bevel=0, collide=False)
solid('Wall_Back_High', (WX1 - WX0, 0.1, H - WZ1), ((WX0 + WX1) / 2, Y1 + 0.05, (WZ1 + H) / 2), M['wall'], bevel=0, collide=False)
col_box('Wall_Back', (0, Y1 + 0.1, H / 2), (W, 0.2, H))
solid('Wall_Left', (0.1, Dp, H), (X0 - 0.05, 0, H / 2), M['wall'], bevel=0, collide=False)
col_box('Wall_Left', (X0 - 0.1, 0, H / 2), (0.2, Dp, H))
solid('Wall_Right', (0.1, Dp, H), (X1 + 0.05, 0, H / 2), M['wall'], bevel=0, collide=False)
col_box('Wall_Right', (X1 + 0.1, 0, H / 2), (0.2, Dp, H))
# front wall with a doorway x -1.6..-0.7
solid('Wall_Front_A', (-1.6 - X0, 0.1, H), ((X0 - 1.6) / 2, Y0 - 0.05, H / 2), M['wall'], bevel=0, collide=False)
solid('Wall_Front_B', (X1 + 0.7, 0.1, H), ((-0.7 + X1) / 2, Y0 - 0.05, H / 2), M['wall'], bevel=0, collide=False)
solid('Wall_Front_Top', (0.9, 0.1, H - 2.1), (-1.15, Y0 - 0.05, (2.1 + H) / 2), M['wall'], bevel=0, collide=False)
col_box('Wall_Front', (0, Y0 - 0.1, H / 2), (W, 0.2, H))
solid('Door', (0.88, 0.04, 2.08), (-1.15, Y0 - 0.12, 1.04), M['white_cab'], collide=False)
for nm, dims, c in (('Door_ArchL', (0.06, 0.015, 2.16), (-1.63, Y0 + 0.0075, 1.08)), ('Door_ArchR', (0.06, 0.015, 2.16), (-0.67, Y0 + 0.0075, 1.08)),
                    ('Door_ArchT', (0.9, 0.015, 0.06), (-1.15, Y0 + 0.0075, 2.13))):
    solid(nm, dims, c, M['frame'], collide=False)
cyl('Door_Handle', 0.009, 0.14, (-0.8, Y0 - 0.08, 1.0), M['steel'], K, axis='X', verts=16)
# skirting
SKL = -0.3 - Y0  # the left wall's skirting stops where the left run of cabinets starts (y = -0.3)
for nm, dims, c in (('Skirt_L', (0.015, SKL, 0.08), (X0 + 0.0075, Y0 + SKL / 2, 0.04)), ('Skirt_R', (0.015, Dp, 0.08), (X1 - 0.0075, 0, 0.04)),
                    ('Skirt_FA', (-1.66 - X0 - 0.015, 0.015, 0.08), ((X0 + 0.015 - 1.66) / 2, Y0 + 0.0075, 0.04)),
                    ('Skirt_FB', (X1 - 0.015 + 0.64, 0.015, 0.08), ((-0.64 + X1 - 0.015) / 2, Y0 + 0.0075, 0.04))):
    solid(nm, dims, c, M['white_cab'], collide=False)
# window
SILL_Z = WZ0 + 0.01  # top of the sill, 1 cm proud of the wall below the opening
WCX = (WX0 + WX1) / 2
for nm, dims, c in (('Win_Sill', (WX1 - WX0 + 0.12, 0.18, 0.04), (WCX, Y1 - 0.03, SILL_Z - 0.02)),
                    ('Win_FrameL', (0.05, 0.06, WZ1 - SILL_Z), (WX0 + 0.025, Y1 + 0.04, (SILL_Z + WZ1) / 2)),
                    ('Win_FrameR', (0.05, 0.06, WZ1 - SILL_Z), (WX1 - 0.025, Y1 + 0.04, (SILL_Z + WZ1) / 2)),
                    ('Win_FrameT', (WX1 - WX0 - 0.1, 0.06, 0.05), (WCX, Y1 + 0.04, WZ1 - 0.025)),
                    ('Win_Mullion', (0.035, 0.04, WZ1 - 0.05 - SILL_Z), (WCX, Y1 + 0.04, (SILL_Z + WZ1 - 0.05) / 2))):
    solid(nm, dims, c, M['frame'], collide=False)
PANE = (WX1 - WX0 - 0.1 - 0.035) / 2  # one pane each side of the mullion
for k, sgn in enumerate((-1, 1)):
    box(f'Win_Glass_{k}', (PANE, 0.006, WZ1 - 0.05 - SILL_Z), (WCX + sgn * (0.0175 + PANE / 2), Y1 + 0.04, (SILL_Z + WZ1 - 0.05) / 2), M['glass'], K)
box('Win_View', (2.6, 0.01, 1.8), (-0.9, Y1 + 0.9, 1.5), M['sky'], K)
# recessed ceiling downlights
for i, (x, y) in enumerate([(-1.5, -1.0), (1.5, -1.0), (-1.5, 1.4), (1.5, 1.4), (0.3, -0.3), (-2.3, 0.6)]):
    cyl(f'Ceiling_Light_{i}', 0.04, 0.004, (x, y, H - 0.006), M['light'], K, verts=32)
    cyl(f'Ceiling_Light_Rim_{i}', 0.05, 0.008, (x, y, H - 0.003), M['white_plastic'], K, verts=32)
LIGHT_SPOTS = [(-1.5, -1.0), (1.5, -1.0), (-1.5, 1.4), (1.5, 1.4), (0.3, -0.3), (-2.3, 0.6)]


# ================= BASE CABINET RUNS =================
TZ, TT = 0.88, 0.04      # worktop centre height and thickness (top surface 0.90)
CZ0, CZ1 = KICK_H, 0.86  # carcass bottom (on the toe kick) / top (under the worktop)
DEPTH = 0.6
YB = -DEPTH              # back face of the doors / drawer fronts
YC = -DEPTH + 0.002      # front edge of the carcass
DRAWER_Z, DOOR_Z = (0.632, 0.852), (CZ0 + 0.003, 0.607)
SHELF_Z = 0.42            # the shelf in each base unit: the lowest the claw reaches into a cupboard
KICK_D = DEPTH + 0.019 - KICK_IN - 0.04   # the toe kick, from 4 cm off the wall to KICK_IN behind the fronts
KICK_Y = -0.04 - KICK_D / 2
CONTENT_SPOTS = []       # (world centre, inner width, inner depth, floor z) of each base shelf, for contents
DRAWER_SPOTS = []


def base_unit(fr, prefix, i, x0, x1, kind, hinge='L'):
    """One 60 cm-ish base unit: open carcass, drawer (or a fixed false front) over a hinged door,
    an oven, or a blind corner (hidden behind the other run, no fronts). kind: 'std' | 'sink' | 'oven' | 'blind'."""
    t = 0.018
    nm = f'{prefix}{i}'
    fr.add(box(f'{nm}_Kick', (x1 - x0, KICK_D, CZ0), ((x0 + x1) / 2, KICK_Y, CZ0 / 2), M['kick'], K))
    fr.add(col_box(f'{nm}_Kick', ((x0 + x1) / 2, KICK_Y, CZ0 / 2), (x1 - x0, KICK_D, CZ0)))
    if kind == 'blind':
        carcass(fr, nm, x0, x1, CZ0, CZ1, YC, 0.0, top=False)
        return
    if kind == 'oven':
        carcass(fr, f'{nm}_Oven', x0, x1, CZ0, CZ1, YC, 0.0, shelves=(), mat=M['black_steel'], back=True, top=True)
        cav = (x0 + 0.06, x1 - 0.06, 0.22, 0.68)
        carcass(fr, f'{nm}_Cavity', cav[0], cav[1], cav[2], cav[3], YC, -0.06, mat=M['black_glass'])
        fr.add(box(f'{nm}_Rack', (cav[1] - cav[0] - 0.04, 0.44, 0.008), ((x0 + x1) / 2, -0.33, 0.42), M['chrome'], K),
               col_box(f'{nm}_Rack', ((x0 + x1) / 2, -0.33, 0.42), (cav[1] - cav[0] - 0.04, 0.44, 0.008)))
        fr.add(box(f'{nm}_Panel', (x1 - x0 - 0.003, 0.02, 0.12), ((x0 + x1) / 2, YB - 0.01, 0.79), M['black_steel'], K, bevel=0.002))
        for k in range(2):
            fr.add(cyl(f'{nm}_Knob{k}', 0.018, 0.022, ((x0 + x1) / 2 + (k - 0.5) * 0.3, YB - 0.03, 0.79), M['steel'], K, axis='Y', verts=24))
        # hinged at the side, with an upright handle: a door that drops down ends below where the claw can go
        oz0, oz1 = CZ0 + 0.02, 0.72
        part = hinged_door(fr, f'{nm}_OvenDoor', x0 + 0.003, x1 - 0.003, oz0, oz1, YB, M['steel'], hinge='L', thick=0.024, pull_z=0.58,
                           max_open=D(95), catch=2.0, label='Oven door', damping=1.0, friction=0.3, mass=OBJ['parts']['Oven door']['mass'])
        parent(box(f'{nm}_OvenDoor_Glass', (x1 - x0 - 0.2, 0.004, 0.3), ((x0 + x1) / 2 - 0.03, YB - 0.025, (oz0 + oz1) / 2), M['black_glass'], PA), part)
        return
    shelves = () if kind == 'sink' else (SHELF_Z,)
    carcass(fr, nm, x0, x1, CZ0, CZ1, YC, 0.0, shelves=shelves, top=False)
    # rails: under the worktop (front) and between the drawer and the door
    for rn, rz in (('RailTop', CZ1 - 0.04), ('RailMid', 0.61)):
        c = ((x0 + x1) / 2, YC + 0.04, rz + 0.009)
        fr.add(box(f'{nm}_{rn}', (x1 - x0 - 2 * t, 0.08, 0.018), c, M['carcass'], K),
               col_box(f'{nm}_{rn}', c, (x1 - x0 - 2 * t, 0.08, 0.018)))
    hinged_door(fr, f'{nm}_Door', x0 + 0.0015, x1 - 0.0015, DOOR_Z[0], DOOR_Z[1], YB, M['front'], hinge=hinge)
    if kind == 'sink':
        c = ((x0 + x1) / 2, YB - 0.0095, sum(DRAWER_Z) / 2)
        fr.add(box(f'{nm}_FalseFront', (x1 - x0 - 0.003, 0.019, DRAWER_Z[1] - DRAWER_Z[0]), c, M['front'], K, bevel=0.0015),
               col_box(f'{nm}_FalseFront', c, (x1 - x0 - 0.004, 0.019, DRAWER_Z[1] - DRAWER_Z[0])))
        CONTENT_SPOTS.append((fr.w((x0 + x1) / 2, -0.3, 0), x1 - x0 - 0.06, 0.5, CZ0 + t, fr.rot, 'sink'))
        return
    _, (bx, by, bz, bw, bd) = drawer(fr, f'{nm}_Drawer', x0 + 0.0015, x1 - 0.0015, DRAWER_Z[0], DRAWER_Z[1], YB, M['front'],
                                     x0 + t + 0.006, x1 - t - 0.006)
    DRAWER_SPOTS.append((fr, f'{nm}_Drawer', bx, by, bz, bw, bd))
    CONTENT_SPOTS.append((fr.w((x0 + x1) / 2, -0.3, 0), x1 - x0 - 0.06, 0.5, CZ0 + t, fr.rot, 'low'))
    CONTENT_SPOTS.append((fr.w((x0 + x1) / 2, -0.3, 0), x1 - x0 - 0.06, 0.5, SHELF_Z + t, fr.rot, 'shelf'))


def worktop(fr, prefix, length, sink=None, cooktop=None):
    top_d = DEPTH + 0.02
    if sink is None:
        o = fr.add(box(f'{prefix}_Top', (length, top_d, TT), (length / 2, -top_d / 2, TZ), M['quartz'], K, bevel=0.004))
        tex_uv(o)
        fr.add(col_box(f'{prefix}_Top', (length / 2, -top_d / 2, TZ), (length, top_d, TT), friction=FRICTION['quartz']))
    else:
        sx, sw, sd = sink
        sy = -0.33
        pieces = [((sx - sw / 2), top_d, (sx - sw / 2) / 2, -top_d / 2),
                  (length - (sx + sw / 2), top_d, (sx + sw / 2 + length) / 2, -top_d / 2),
                  (sw, -sy - sd / 2, sx, (sy + sd / 2) / 2),
                  (sw, top_d + sy - sd / 2, sx, (-top_d + sy - sd / 2) / 2)]
        for j, (w_, d_, cx, cy) in enumerate(pieces):
            o = fr.add(box(f'{prefix}_Top_{j}', (w_, abs(d_), TT), (cx, cy, TZ), M['quartz'], K, bevel=0.003))
            tex_uv(o)
            fr.add(col_box(f'{prefix}_Top_{j}', (cx, cy, TZ), (w_, abs(d_), TT), friction=FRICTION['quartz']))
        # stainless basin (inner depth 0.2)
        bz0 = TZ - 0.2
        fr.add(box(f'{prefix}_SinkBottom', (sw, sd, 0.01), (sx, sy, bz0), M['steel'], K),
               col_box(f'{prefix}_SinkBottom', (sx, sy, bz0 - 0.02), (sw, sd, 0.05), friction=FRICTION['steel']))
        for j, (dims, c) in enumerate((((0.01, sd, 0.2), (sx - sw / 2, sy, bz0 + 0.1)), ((0.01, sd, 0.2), (sx + sw / 2, sy, bz0 + 0.1)),
                                       ((sw, 0.01, 0.2), (sx, sy - sd / 2, bz0 + 0.1)), ((sw, 0.01, 0.2), (sx, sy + sd / 2, bz0 + 0.1)))):
            fr.add(box(f'{prefix}_SinkWall_{j}', dims, c, M['steel'], K),
                   col_box(f'{prefix}_SinkWall_{j}', c, (max(dims[0], 0.03), max(dims[1], 0.03), dims[2]), friction=FRICTION['steel']))
        fr.add(cyl(f'{prefix}_Drain', 0.035, 0.004, (sx, sy, bz0 + 0.006), M['chrome'], K, verts=24))
        tap = to_mesh(curve_tube(f'{prefix}_Faucet', [(sx, -0.06, TZ + 0.02), (sx, -0.06, TZ + 0.3), (sx, -0.14, TZ + 0.38),
                                                        (sx, -0.25, TZ + 0.3), (sx, -0.26, TZ + 0.24)], 0.012, M['chrome'], K))
        fr.add(tap, cyl(f'{prefix}_FaucetBase', 0.025, 0.03, (sx, -0.06, TZ + 0.035), M['chrome'], K, verts=24),
               col_cyl(f'{prefix}_Faucet', (sx, -0.06, TZ + 0.15), 0.014, 0.3),
               col_box(f'{prefix}_Spout', (sx, -0.16, TZ + 0.36), (0.03, 0.22, 0.04)))
    if cooktop is not None:
        fr.add(box(f'{prefix}_Cooktop', (0.58, 0.5, 0.006), (cooktop, -0.3, TZ + 0.022), M['black_glass'], K, bevel=0.002))
        for j, (dx, dy, r) in enumerate(((-0.14, -0.12, 0.09), (0.14, -0.12, 0.07), (-0.14, 0.12, 0.07), (0.14, 0.12, 0.09))):
            fr.add(cyl(f'{prefix}_Ring_{j}', r, 0.001, (cooktop + dx, -0.3 + dy, TZ + 0.0255), M['black_steel'], K, verts=48))


def base_run(prefix, origin, rot, length, sink=None, cooktop=None, blind=0.0, top_extra=0.0, end_filler=0.0):
    """A run of base units along local +x. `blind`: a corner unit hidden behind the other run, with a
    filler strip between the other run's fronts and this run's first door. `end_filler`: a fixed strip
    after the last unit (keeps this run's fronts clear of the other run's handles in the corner).
    Hinges sit on the side away from the corner, so doors never swing into each other."""
    fr = Frame(prefix, origin, rot)
    if blind:
        base_unit(fr, prefix, 'B', 0.0, blind, 'blind')
        c = ((DEPTH + 0.019 + blind) / 2, YB - 0.0095, (CZ0 + CZ1) / 2)
        dims = (blind - DEPTH - 0.02, 0.019, CZ1 - CZ0 - 0.004)
        fr.add(box(f'{prefix}_Filler', dims, c, M['front'], K, bevel=0.001), col_box(f'{prefix}_Filler', c, dims))
    units = length - blind - end_filler
    n = max(1, round(units / 0.6))
    dw = units / n
    for i in range(n):
        x0, x1 = blind + dw * i, blind + dw * (i + 1)
        cx = (x0 + x1) / 2
        kind = 'oven' if cooktop is not None and abs(cx - cooktop) < dw / 2 else 'sink' if sink is not None and abs(cx - sink[0]) < dw / 2 else 'std'
        hinge = ('R' if i % 2 == 0 else 'L') if end_filler else ('L' if i % 2 == 0 else 'R')
        if blind and i == 0:
            hinge = 'R'
        base_unit(fr, prefix, i + (1 if blind else 0), x0, x1, kind, hinge)
    if end_filler:
        c = (length - end_filler / 2, YB - 0.0095, (CZ0 + CZ1) / 2)
        dims = (end_filler - 0.003, 0.019, CZ1 - CZ0 - 0.004)
        fr.add(box(f'{prefix}_EndFiller', dims, c, M['front'], K, bevel=0.001), col_box(f'{prefix}_EndFiller', c, dims))
        fr.add(box(f'{prefix}_EndKick', (end_filler, KICK_D, CZ0), (length - end_filler / 2, KICK_Y, CZ0 / 2), M['kick'], K))
    worktop(fr, prefix, length + top_extra, sink, cooktop)
    return fr


BACK_O, BACK_LEN = (X0, Y1, 0), 4.85   # x -3 .. 1.85
BACK_UNIT = (BACK_LEN - 0.68) / 7     # 7 units after the blind corner
SINK = (0.68 + BACK_UNIT * 2.5, 0.52, 0.42)  # centred on the 3rd unit: local x, width, depth -> world x -0.83
COOK = 0.68 + BACK_UNIT * 5.5               # centred on the 6th unit -> world x 0.96
# the fridge stands at the end of the back run (in the run's frame: x from the left wall)
FX0, FX1 = 1.92 - X0, 2.82 - X0
FRIDGE_GAP = FX0 - 0.008 - BACK_LEN  # between the last unit and the fridge's steel side
# the back run's first 0.68 m is a blind corner behind the left run; its worktop runs on to the fridge
back = base_run('Back', BACK_O, 0.0, BACK_LEN, sink=SINK, cooktop=COOK, blind=0.68, top_extra=FRIDGE_GAP)
# a fixed filler strip closes the gap below the worktop, as in a fitted kitchen
_c = (BACK_LEN + FRIDGE_GAP / 2, YB - 0.0095, (CZ0 + CZ1) / 2)
_d = (FRIDGE_GAP - 0.003, 0.019, CZ1 - CZ0 - 0.004)
back.add(box('Back_FridgeFiller', _d, _c, M['front'], K, bevel=0.001), col_box('Back_FridgeFiller', _c, _d))
back.add(box('Back_FridgeKick', (FRIDGE_GAP, KICK_D, CZ0), (BACK_LEN + FRIDGE_GAP / 2, KICK_Y, CZ0 / 2), M['kick'], K))
# along +Y from y=-0.3 to the back run's front (1.9); local x -> world +Y, front (local -Y) -> world +X.
# Its last 10 cm is a fixed filler, so its drawers slide out clear of the back run's handles.
LEFT_LEN = 2.2
left = base_run('Left', (X0, -0.3, 0), D(90), LEFT_LEN, end_filler=0.1, top_extra=-0.02)
left.done()
# backsplash tiles
for nm, xa, xb, top in (('Backsplash_A', X0 + 0.01, WX0, 1.45), ('Backsplash_W', WX0, WX1, SILL_Z - 0.04), ('Backsplash_B', WX1, X0 + BACK_LEN + FRIDGE_GAP, 1.45)):
    solid(nm, (xb - xa, 0.01, top - 0.9), ((xa + xb) / 2, Y1 - 0.005, (0.9 + top) / 2), M['tiles'], bevel=0, collide=False)
solid('Backsplash_L', (0.01, 2.2, 0.55), (X0 + 0.005, 0.8, 0.9 + 0.275), M['tiles'], bevel=0, collide=False)

# ================= WALL CABINETS (in the back run's frame: x from the left wall, y from the back wall) =================
WC_Z0, WC_Z1, WC_D = 1.45, 2.15, 0.34
WALL_CAB = [(-3.0, -1.45), (-0.35, 0.55), (1.3, 1.85)]
# the upper shelf: no higher than the claw reaches over the worktop (the third cabinet's stands above its tall jars)
WC_SHELF = (1.62, 1.62, 1.72)
WC_UP = WC_SHELF[0] + 0.018
WC_BLIND = 0.68
WALL_SPOTS = []
for i, (a, b) in enumerate(WALL_CAB):
    la, lb = a - X0, b - X0
    carcass(back, f'WallCab{i}', la, lb, WC_Z0, WC_Z1, -WC_D, 0.0, shelves=(WC_SHELF[i],))
    # the corner over the left run has a fixed front, like the blind corner below it: the robot cannot
    # stand where it could reach a door there
    blind = WC_BLIND if i == 0 else 0.0
    if blind:
        c = (la + blind / 2, -WC_D - 0.0115, (WC_Z0 + WC_Z1) / 2)
        dims = (blind - 0.003, 0.019, WC_Z1 - WC_Z0 - 0.004)
        back.add(box(f'WallCab{i}_Filler', dims, c, M['white_cab'], K, bevel=0.0015), col_box(f'WallCab{i}_Filler', c, dims))
    n = max(1, round((b - a - blind) / 0.5))
    dw = (lb - la - blind) / n
    for j in range(n):
        hinged_door(back, f'WallCab{i}_Door{j}', la + blind + dw * j + 0.0015, la + blind + dw * (j + 1) - 0.0015, WC_Z0 + 0.002, WC_Z1 - 0.002,
                    -WC_D - 0.002, M['white_cab'], hinge='L' if j % 2 == 0 else 'R', pull_z=WC_Z0 + 0.06, catch=0.8)
    for z in (WC_Z0 + 0.018, WC_SHELF[i] + 0.018):
        WALL_SPOTS.append((i, a, b, z))
    # LED strip under the cabinet (lights the worktop in the bake)
    back.add(box(f'WallCab{i}_LED', (lb - la - 0.06, 0.012, 0.004), ((la + lb) / 2, -WC_D + 0.04, WC_Z0 - 0.002), M['light'], K))

# range hood
back.add(box('Hood_Canopy', (0.6, 0.45, 0.08), (COOK, -0.225, 1.55), M['steel'], K, bevel=0.004),
         box('Hood_Chimney', (0.28, 0.25, 0.97), (COOK, -0.125, 2.08), M['steel'], K, bevel=0.003),
         col_box('Hood', (COOK, -0.225, 1.55), (0.6, 0.45, 0.08)))

# ================= FRIDGE (built in the back run's frame) =================
FD = 0.68
carcass(back, 'Fridge', FX0, FX1, 0.0, 1.84, -FD, 0.0, shelves=(0.70, 1.1, 1.45), mat=M['white_plastic'], t=0.03)
for side, x in (('L', FX0 - 0.004), ('R', FX1 + 0.004)):  # steel cladding
    back.add(box(f'Fridge_Clad{side}', (0.008, FD, 1.86), (x, -FD / 2, 0.93), M['steel'], K, bevel=0.002))
back.add(box('Fridge_CladTop', (FX1 - FX0, FD - 0.004, 0.01), ((FX0 + FX1) / 2, -FD / 2, 1.848), M['steel'], K))
for k, z in enumerate((1.1, 1.45)):  # glass shelves on top of the white ones
    back.add(box(f'Fridge_Glass{k}', (FX1 - FX0 - 0.07, FD - 0.1, 0.006), ((FX0 + FX1) / 2, -FD / 2 - 0.01, z + 0.033), M['shelf_glass'], K))
back.add(box('Fridge_Light', (0.2, 0.02, 0.006), ((FX0 + FX1) / 2, -0.3, 1.80), M['light'], K))
fdoor = hinged_door(back, 'Fridge_Door', FX0 + 0.002, FX1 - 0.002, 0.72, 1.84, -FD - 0.004, M['steel'], hinge='R', thick=0.05,
                    pull_z=1.25, max_open=D(100), catch=3.5, label='Fridge door', damping=2.0, friction=0.8,  # stops short of the wall
                    mass=OBJ['parts']['Fridge door']['mass'])
# door bins with a couple of bottles (they move with the door)
for k, z in enumerate((0.95, 1.35)):
    bn = box(f'Fridge_Door_Bin{k}', (FX1 - FX0 - 0.12, 0.1, 0.06), ((FX0 + FX1) / 2, -FD + 0.05, z), M['white_plastic'], PA)
    parent(bn, fdoor)
    col_box(f'Fridge_Door_Bin{k}', ((FX0 + FX1) / 2, -FD + 0.05, z), (FX1 - FX0 - 0.12, 0.1, 0.06), fdoor)
for k, (dx, m_) in enumerate(((-0.2, 'pet'), (-0.12, 'glass'), (0.15, 'pet'))):
    bt = cyl(f'Fridge_Door_Bottle{k}', 0.035, 0.16, ((FX0 + FX1) / 2 + dx, -FD + 0.05, 1.01), M[m_], PA, verts=24, bevel=0.01)
    parent(bt, fdoor)
# freezer drawer
_, FZ_SPOT = drawer(back, 'Fridge_Freezer', FX0 + 0.002, FX1 - 0.002, 0.08, 0.69, -FD - 0.004, M['steel'], FX0 + 0.045, FX1 - 0.045,
                    box_depth=0.5, box_h=0.4, travel=0.42, label='Freezer drawer', pull_z=0.62)  # handle at the top of the front, in reach
back.done()

# ================= ISLAND =================
IX, IY = (-1.0, 1.0), (-0.3, 0.6)   # 1.27 m from the back run: room for the robot to turn with its arms out
icx, icy = sum(IX) / 2, sum(IY) / 2
IBZ = (KICK_H + 0.88) / 2
tex_uv(box('Island_Body', (2.0, 0.84, 0.88 - KICK_H), (icx, icy, IBZ), M['oak'], K, bevel=0.003))
box('Island_Kick', (2.0 - 2 * KICK_IN, 0.84 - 2 * KICK_IN, KICK_H), (icx, icy, KICK_H / 2), M['kick'], K)
tex_uv(box('Island_Top', (2.06, 0.92, 0.04), (icx, icy, 0.88), M['quartz'], K, bevel=0.004))
# collision matches what you see: the worktop overhangs the oak body by 4 cm and the toe-kick is
# recessed, so the robot's base can get as close as the body face (not stop at the worktop edge)
col_box('Island_Top', (icx, icy, 0.88), (2.06, 0.92, 0.04), friction=FRICTION['quartz'])
col_box('Island_Body', (icx, icy, IBZ - 0.01), (2.0, 0.84, 0.86 - KICK_H), friction=FRICTION['wood'])
col_box('Island_Kick', (icx, icy, KICK_H / 2), (2.0 - 2 * KICK_IN, 0.84 - 2 * KICK_IN, KICK_H))
# pendants over the island (scanned lamp)
PENDANTS = []
for i, x in enumerate((-0.5, 0.5)):
    lamp, lsz = ph_model('modern_ceiling_lamp_01', f'Pendant_{i}', (x, icy, 0), height=0.42)
    lamp.location.z = H - 0.42 - 0.55
    cyl(f'Pendant_Cord_{i}', 0.003, 0.56, (x, icy, H - 0.28), M['black_plastic'], K, verts=8)
    PENDANTS.append((x, icy, H - 0.97))

# ================= DINING TABLE + CHAIRS =================
TX, TY, TZt = 1.75, -1.65, 0.75   # its long side faces the island across a 0.9 m aisle, with no chairs on that side
tex_uv(box('Table_Top', (1.4, 0.85, 0.035), (TX, TY, TZt + 0.0175), M['oak'], K, bevel=0.004))
col_box('Table_Top', (TX, TY, TZt + 0.0175), (1.4, 0.85, 0.035), friction=FRICTION['wood'])
for i, (dx, dy) in enumerate(((-0.62, -0.36), (0.62, -0.36), (-0.62, 0.36), (0.62, 0.36))):
    solid(f'Table_Leg_{i}', (0.045, 0.045, TZt), (TX + dx, TY + dy, TZt / 2), M['black_steel'], bevel=0.002)


def chair(i, x, y, yaw):
    """A dining chair, built facing +Y and then turned by yaw about the middle of its seat."""
    facing = 1
    seat = box(f'CHAIR_{i}', (0.44, 0.44, 0.03), (x, y, 0.455), M['oak'], P, bevel=0.004)
    tex_uv(seat)
    dyn(seat, 'furniture', 'Chair')
    parts = []
    for j, (dx, dy) in enumerate(((-0.19, -0.19), (0.19, -0.19), (-0.19, 0.19), (0.19, 0.19))):
        parts.append(cyl(f'CHAIR_{i}_Leg{j}', 0.014, 0.44, (x + dx, y + dy, 0.22), M['black_steel'], P, verts=12))
        col_cyl(f'CHAIR_{i}_Leg{j}', (x + dx, y + dy, 0.22), 0.016, 0.44, seat, friction=0.6)
    by = y - facing * 0.2
    parts.append(tex_uv(box(f'CHAIR_{i}_Back', (0.39, 0.016, 0.32), (x, by, 0.74), M['oak'], P, bevel=0.003)))
    parts.append(box(f'CHAIR_{i}_PostL', (0.025, 0.025, 0.45), (x - 0.2075, by, 0.695), M['black_steel'], P, bevel=0.002))
    parts.append(box(f'CHAIR_{i}_PostR', (0.025, 0.025, 0.45), (x + 0.2075, by, 0.695), M['black_steel'], P, bevel=0.002))
    col_box(f'CHAIR_{i}_Seat', (x, y, 0.455), (0.44, 0.44, 0.03), seat)
    col_box(f'CHAIR_{i}_Back', (x, by, 0.72), (0.42, 0.03, 0.42), seat)
    for p_ in parts:
        parent(p_, seat)
    seat.rotation_euler = (0, 0, yaw)
    bpy.context.view_layer.update()


# two on the wall side and one at each end, pushed in; the side facing the island is the robot's
chair(0, TX - 0.35, TY - 0.56, 0)
chair(1, TX + 0.35, TY - 0.56, 0)
chair(2, TX - 0.86, TY, D(-90))
chair(3, TX + 0.86, TY, D(90))

# ================= PEDAL BIN (static, open lid) =================
BX, BY, BR, BH = X0 + 0.25, -0.75, 0.16, 0.62
hollow('Bin_Shell', BR, BR, BH - 0.05, 0.0015, (BX, BY, 0.05), M['steel'], K, verts=48)  # stands on the base
cyl('Bin_Base', BR + 0.004, 0.05, (BX, BY, 0.025), M['black_plastic'], K, verts=48)
hollow('Bin_Liner', BR - 0.004, BR - 0.002, BH - 0.03, 0.001, (BX, BY, 0.015), M['black_plastic'], K, verts=40)
box('Bin_Pedal', (0.1, 0.06, 0.012), (BX + BR + 0.02, BY, 0.03), M['black_plastic'], K, bevel=0.003)
lid = cyl('Bin_Lid', BR + 0.006, 0.012, (BX, BY, BH + 0.006), M['steel'], K, verts=48, bevel=0.003)
lid_pivot = empty('Bin_LidHinge', (BX - BR, BY, BH + 0.012), K)
parent(lid, lid_pivot)
lid_pivot.rotation_euler = (0, D(-100), 0)
bpy.context.view_layer.update()
col_ring('Bin', (BX, BY, 0), BR + 0.008, BH, 0.02, 18, z0=0.0, friction=FRICTION['steel'])
col_cyl('Bin_Bottom', (BX, BY, 0.02), BR, 0.04)
col_box('Bin_Lid', (BX - BR - 0.01, BY, BH + 0.17), (0.02, 0.34, 0.34))
z = empty('ZONE_Bin', (BX, BY, 0.33), PH, size=0.1, display='CUBE')
z['hx'], z['hy'], z['hz'] = BR - 0.01, 0.31, BR - 0.01

# ================= DISH RACK (on the back counter, right of the sink) =================
RX, RY, RZ = -0.18, Y1 - 0.32, 0.9
box('Rack_Tray', (0.46, 0.34, 0.012), (RX, RY, RZ + 0.006), M['black_plastic'], K, bevel=0.003)
for j in range(9):
    cyl(f'Rack_Tine_{j}', 0.003, 0.12, (RX - 0.2 + j * 0.05, RY + 0.12, RZ + 0.07), M['chrome'], K, verts=8)
for nm, dims, c in (('Rack_RailF', (0.46, 0.008, 0.008), (RX, RY - 0.17, RZ + 0.08)),
                    ('Rack_RailB', (0.46, 0.008, 0.008), (RX, RY + 0.17, RZ + 0.12)),
                    ('Rack_RailL', (0.008, 0.34, 0.008), (RX - 0.23, RY, RZ + 0.08)),
                    ('Rack_RailR', (0.008, 0.34, 0.008), (RX + 0.23, RY, RZ + 0.08))):
    box(nm, dims, c, M['chrome'], K)
for nm, (dx, dy) in (('a', (-0.23, -0.17)), ('b', (0.23, -0.17)), ('c', (-0.23, 0.17)), ('d', (0.23, 0.17))):
    cyl(f'Rack_Post_{nm}', 0.004, 0.12, (RX + dx, RY + dy, RZ + 0.06), M['chrome'], K, verts=8)
col_box('Rack_Tray', (RX, RY, RZ + 0.006), (0.46, 0.34, 0.012), friction=0.6)
col_box('Rack_WallF', (RX, RY - 0.17, RZ + 0.045), (0.46, 0.012, 0.075))
col_box('Rack_WallB', (RX, RY + 0.17, RZ + 0.065), (0.46, 0.012, 0.115))
col_box('Rack_WallL', (RX - 0.23, RY, RZ + 0.045), (0.012, 0.34, 0.075))
col_box('Rack_WallR', (RX + 0.23, RY, RZ + 0.045), (0.012, 0.34, 0.075))
z = empty('ZONE_Rack', (RX, RY, RZ + 0.12), PH, size=0.1, display='CUBE')
z['hx'], z['hy'], z['hz'] = 0.23, 0.12, 0.17
sx_w = X0 + SINK[0]
z = empty('ZONE_Sink', (sx_w, Y1 - 0.33, 0.78), PH, size=0.1, display='CUBE')
z['hx'], z['hy'], z['hz'] = SINK[1] / 2, 0.11, SINK[2] / 2

# ================= DECOR (scanned; loose if listed in LOOSE_DECOR) =================
# the kettle lifts off its base; the toaster is loose too
KX, KY = 0.25, Y1 - 0.25
cyl('Kettle_Base', 0.085, 0.02, (KX, KY, 0.91), M['black_plastic'], K, verts=40)
col_cyl('Kettle_Base', (KX, KY, 0.91), 0.085, 0.02)
kettle = cyl('PROP_Kettle', 0.075, 0.18, (KX, KY, 1.01), M['steel'], P, verts=40, bevel=0.01, r2=0.065)
parent(cyl('PROP_Kettle_Lid', 0.04, 0.02, (KX, KY, 1.11), M['black_plastic'], P, verts=32), kettle)
parent(torus('PROP_Kettle_Handle', 0.07, 0.01, (KX + 0.07, KY, 1.02), M['black_plastic'], P, rot=(D(90), 0, 0)), kettle)
dyn(kettle, 'item', 'Kettle')
col_cyl('Kettle', (KX, KY, 1.01), 0.075, 0.18, kettle)
col_box('Kettle_Handle', (KX + 0.14, KY, 1.02), (0.02, 0.02, 0.14), kettle)
toaster = box('PROP_Toaster', (0.28, 0.17, 0.19), (1.5, Y1 - 0.22, 0.995), M['white_cab'], P, bevel=0.02)
for k in range(2):
    parent(box(f'PROP_Toaster_Slot{k}', (0.2, 0.03, 0.004), (1.5, Y1 - 0.25 + k * 0.06, 1.091), M['black_plastic'], P), toaster)
dyn(toaster, 'item', 'Toaster')
col_box('Toaster', (1.5, Y1 - 0.22, 0.995), (0.28, 0.17, 0.19), toaster)
ph_decor('potted_plant_02', 'Plant_Counter', 'Pot plant', (X0 + 0.3, 1.62, 0.9), height=0.42, collide='cyl', max_tris=6000)
ph_static('potted_plant_04', 'Plant_Floor', (X0 + 0.4, Y0 + 0.4, 0.0), height=1.1, collide='cyl')  # front-left corner, clear of the table and door
ph_decor('wooden_cutting_board', 'Board_Cutting', 'Cutting board', (X0 + 0.32, 0.25, 0.9), rot_z=D(90))
fb, fbs = ph_decor('wooden_bowl_01', 'Fruit_Bowl', 'Fruit bowl', (X0 + 0.33, 1.05, 0.9), height=0.09, collide='ring', max_tris=5000)
for k, (a, dx, dy) in enumerate((('food_apple_01', -0.07, -0.02), ('food_lime_01', 0.06, -0.06), ('food_pears_asian_01', 0.012, 0.05))):
    fo, fs = ph_model(a, f'PROP_Fruit_{k}', (X0 + 0.33 + dx, 1.05 + dy, 0.918), col=P, max_tris=3000)
    dyn(fo, 'item', 'Fruit')
    col_ball(f'Fruit_{k}', (X0 + 0.33 + dx, 1.05 + dy, 0.918 + fs[2] / 2), min(fs) / 2, fo)
# the scan is a row of bottles 0.65 m long: on the free stretch left of the sink (it used to run
# through the toaster and into the fridge, unseen while it was fixed in place)
ph_decor('wine_bottles_01', 'Wine_Bottles', 'Wine bottles', (-2.0, Y1 - 0.2, 0.9), height=0.32)
ph_decor('metal_jug', 'Utensil_Jug', 'Utensil jug', (1.2, Y1 - 0.15, 0.9), height=0.2, collide='cyl')
ph_decor('all_purpose_cleaner', 'Cleaner', 'Cleaner', (X0 + SINK[0] - 0.42, Y1 - 0.12, 0.9), height=0.25, collide='cyl')
# a shallow scan (38 x 30 x 12 cm): at 0.2 m high it is a 65 x 50 cm floor basket, long side along the wall
# along the right wall, clear of where the robot stands with the fridge door open
ph_decor('wicker_basket_01', 'Basket', 'Basket', (X1 - 0.3, -0.6, 0.0), rot_z=D(90), height=0.2)

# ================= DRILL PROPS (counted in the score) =================
ITOP, TTOP, LTOP = 0.90, TZt + 0.035, 0.90
# each stands within the claw's reach of an edge the robot can get to (tests/KitchenFit.test.ts)
mug(-0.45, 0.3, ITOP, turn=D(-90))   # handle away from the back run, where the robot comes at it from
glass_(-0.1, -0.05, ITOP)
can(0.35, 0.3, ITOP)
paper_ball(0.65, 0.0, ITOP)
apple_o = sphere('PROP_Apple', 0.034, (0.05, 0.4, ITOP + 0.031), M['apple'], P, scale=(1, 1, 0.92))
parent(cyl('PROP_Apple_Stem', 0.003, 0.02, (0.05, 0.4, ITOP + 0.068), M['stem'], P, verts=8), apple_o)
dyn(apple_o, 'item', 'Apple')
col_ball('Apple', (0.05, 0.4, ITOP + 0.031), 0.033, apple_o)
TEDGE = TY + 0.425   # the table's edge on the island side
plate(TX - 0.4, TEDGE - 0.17, TTOP)
bowl(TX + 0.02, TEDGE - 0.13, TTOP)
takeaway(TX + 0.32, TEDGE - 0.1, TTOP)
bottle(TX + 0.56, TEDGE - 0.22, TTOP)
banana(X0 + 0.44, 0.75, LTOP)

# ================= CONTENTS (kind 'item': realism and practice, not scored) =================
n_items = 0


def nm_(base):
    global n_items
    n_items += 1
    return f'PROP_{base}_{n_items:02d}'


YW = Y1 - 0.17  # wall-cabinet shelf centre line (world y)
# left wall cabinet: plates on the bottom shelf, bowls and tumblers on the top shelf
for sx in (-2.12, -1.84):
    for k in range(4):
        flat_plate(sx, YW, WC_Z0 + 0.018 + k * 0.0205, 'Dinner plate', nm_('DinnerPlate'))
for k in range(4):
    flat_plate(-1.58, YW, WC_Z0 + 0.018 + k * 0.0205, 'Side plate', nm_('SidePlate'), r=0.105, mat='stoneware')
for sx in (-2.2, -2.02, -1.84, -1.66):  # bowls side by side at the back (nested bowls would need concave colliders)
    bowl(sx, YW + 0.07, WC_UP, kind='item', label='Cereal bowl', name=nm_('CerealBowl'))
for sx in (-2.15, -1.95, -1.75, -1.55):  # tumblers in a row in front of them
    glass_(sx, YW - 0.1, WC_UP, kind='item', label='Tumbler', name=nm_('Tumbler'))
# middle wall cabinet: mugs below, glasses above
for k in range(6):
    mug(-0.25 + (k % 3) * 0.14, YW + (0.06 if k < 3 else -0.07), WC_Z0 + 0.018, kind='item', label='Coffee mug',
        mat='mug2' if k % 2 else 'mug', name=nm_('CoffeeMug'))
for k in range(4):
    glass_(0.2 + k * 0.09, YW, WC_UP, kind='item', label='Tumbler', name=nm_('Tumbler'))
# right wall cabinet: storage jars
for k, (fill, lab) in enumerate((('pasta', 'Pasta jar'), ('rice', 'Rice jar'), ('pasta', 'Pasta jar'))):
    jar(1.42 + k * 0.12, YW, WC_Z0 + 0.018, fill, lab, nm_('Jar'))

# base cabinets, all on the shelf (the claw does not reach the cupboard floors): mixing bowls, pot, pan
pot_o, pot_sz = ph_model('pot_enamel_01', 'PROP_Pot', (0, 0, 0), col=P, height=0.14, max_tris=5000)
spots = [s for s in CONTENT_SPOTS if s[5] == 'shelf']
lows = spots[3:5]
pot_o.location = (lows[0][0][0], lows[0][0][1], lows[0][3])
dyn(pot_o, 'item', 'Cooking pot')
col_cyl('Pot_Bottom', (pot_o.location.x, pot_o.location.y, lows[0][3] + 0.005), pot_sz[0] * 0.38, 0.01, pot_o)
col_ring('Pot', (pot_o.location.x, pot_o.location.y, 0), pot_sz[0] * 0.38, pot_sz[2] * 0.9, 0.01, 14, pot_o, z0=lows[0][3])
pan_x, pan_y, pan_z = lows[1][0][0] - 0.08, lows[1][0][1], lows[1][3]  # handle points +x: keep it clear of the side
pan = lathe(nm_('FryingPan'), [(0, 0), (0.1, 0), (0.12, 0.045), (0.125, 0.05), (0.115, 0.05), (0.097, 0.006), (0, 0.006)],
            (pan_x, pan_y, pan_z), M['pan'], P)
hd = box(f'{pan.name}_Handle', (0.18, 0.025, 0.012), (pan_x + 0.2, pan_y, pan_z + 0.045), M['black_plastic'], P, bevel=0.004)
parent(hd, pan)
dyn(pan, 'item', 'Frying pan')
col_cyl(pan.name[5:], (pan_x, pan_y, pan_z + 0.003), 0.11, 0.006, pan)
col_ring(pan.name[5:] + '_Rim', (pan_x, pan_y, 0), 0.118, 0.045, 0.008, 14, pan, z0=pan_z + 0.004)
col_box(pan.name[5:] + '_Handle', (pan_x + 0.2, pan_y, pan_z + 0.045), (0.18, 0.025, 0.012), pan)
for k, s in enumerate(spots[:3]):
    bowl(s[0][0], s[0][1], s[3], kind='item', label='Mixing bowl', name=nm_('MixingBowl'), mat='stoneware' if k % 2 else 'ceramic', r=0.12)
# drawers: cutlery trays and folded towels move with the drawer (part of it, not loose)
for k, (fr, name, bx, by, bz, bw, bd) in enumerate(DRAWER_SPOTS):
    part = bpy.data.objects[f'PART_{name}']
    rz = (0, 0, fr.rot)
    if k % 2 == 0:
        tray = box(f'{name}_Tray', (min(bw, 0.34), 0.38, 0.012), fr.w(bx, by, bz + 0.006), M['oak'], PA, rot=rz)
        parent(tray, part)
        for c in range(5):
            it = box(f'{name}_Cutlery{c}', (0.012, 0.2, 0.004), fr.w(bx - 0.12 + c * 0.06, by, bz + 0.014), M['chrome'], PA, bevel=0.0015, rot=rz)
            parent(it, part)
        part['mass'] += OBJ['parts']['Drawer']['cutlery']
    else:
        tw = box(f'{name}_Towel', (min(bw, 0.3), 0.22, 0.03), fr.w(bx, by, bz + 0.015), M['towel'], PA, bevel=0.01, rot=rz)
        uv_cube(tw, 0.3)
        parent(tw, part)
        part['mass'] += OBJ['parts']['Drawer']['towel']
# fridge: milk, juice, eggs, butter and jars on the shelves
FW = lambda lx, lz: (X0 + lx, Y1 - 0.34, lz)
fx = (FX0 + FX1) / 2
carton(*FW(fx - 0.25, 0.73), (0.07, 0.07, 0.24), ('carton', 'carton_blue'), 'Milk', nm_('Milk'))
carton(*FW(fx - 0.14, 0.73), (0.07, 0.07, 0.24), ('carton', 'carton_orange'), 'Orange juice', nm_('Juice'))
carton(*FW(fx + 0.1, 1.139), (0.15, 0.1, 0.07), ('egg_box', 'egg_box'), 'Eggs', nm_('Eggs'), gable=False)
carton(*FW(fx - 0.15, 1.139), (0.12, 0.07, 0.045), ('butter', 'butter'), 'Butter', nm_('Butter'), gable=False)
jar(*FW(fx + 0.15, 0.73), 'rice', 'Yoghurt', nm_('Yoghurt'), h=0.1, r=0.045)
jar(*FW(fx - 0.05, 1.489), 'pasta', 'Jam', nm_('Jam'), h=0.11, r=0.04)

# light positions for bake_kitchen.py
bpy.context.scene['downlights'] = [list(p) for p in LIGHT_SPOTS]
bpy.context.scene['pendants'] = [list(p) for p in PENDANTS]
spawn = empty('SPAWN_Robot', (-0.6, -1.0, 0), PH, size=0.3, display='SINGLE_ARROW')

# ================= EXPORT =================
bpy.context.view_layer.update()
for o in PH.all_objects:
    o.hide_render = True
bpy.ops.wm.save_as_mainfile(filepath=OUT_BLEND)
if '--no-export' not in sys.argv:
    export_glb(OUT_GLB, list(bpy.context.scene.objects), image_format='WEBP')


def top_z(name):
    o = bpy.data.objects[name]
    return round(max((o.matrix_world @ v.co).z for v in o.data.vertices), 4)


result = {
    'objects': len(bpy.context.scene.objects),
    'tris': sum(sum(len(p.vertices) - 2 for p in o.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.polygons)
                for o in bpy.context.scene.objects if o.type == 'MESH'),
    'colliders': len([o for o in PH.all_objects if o.name.startswith('COL_')]),
    'parts': len([o for o in PA.objects if o.name.startswith('PART_')]),
    'counter_top_z': top_z('Back_Top_0'), 'island_top_z': top_z('Island_Top'), 'table_top_z': top_z('Table_Top'),
    'props': len([o for o in P.objects if o.get('body') == 'dynamic']),
    'glb_mb': round(os.path.getsize(OUT_GLB) / 1e6, 1) if os.path.exists(OUT_GLB) else None,
}
print('RESULT', result)
