"""Builds the kitchen environment and its physical props, then exports public/assets/kitchen.glb.

Run headless:  Blender -b --factory-startup --python blender/build_kitchen.py

Room: 6 m (X) x 5 m (Y), 2.6 m ceiling, origin at floor centre. The robot spawns at SPAWN_Robot
facing +Y (towards the back counter). Real-world sizes throughout (metres, kilograms).

Physics metadata (exported as glTF extras):
  * Dynamic props: root object has body='dynamic', mass, friction, restitution, kind, label.
    Their collision shapes are child empties named COL_*.
  * Static geometry: COL_* empties anywhere else (world-space boxes/cylinders).
  * COL_* empty props: shape='box' (hx, hy, hz), 'cyl' (hh, r) or 'ball' (r).
    Extents are in glTF (Y-up) terms: hy is the vertical half-extent.
  * ZONE_* empties: task zones (box: hx, hy, hz). SPAWN_Robot: robot start.
"""
import bpy, bmesh, math, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import importlib, common, textures
importlib.reload(common); importlib.reload(textures)
from common import *
from textures import oak_planks, quartz, subway_tiles, kraft, textured

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_GLB = os.path.join(ROOT, 'public', 'assets', 'kitchen.glb')
OUT_BLEND = os.path.join(ROOT, 'blender', 'kitchen.blend')
D = math.radians

reset_scene()
K = collection('Kitchen')
P = collection('Props')
PH = collection('Physics')

# ---------------- materials ----------------
M = dict(
    wall=mat('Wall_Paint', srgb('#EEEBE3'), rough=0.9),
    ceiling=mat('Ceiling_Paint', srgb('#F7F6F2'), rough=0.95),
    floor=textured(mat('Floor_Oak', (1, 1, 1), rough=0.55), oak_planks()),
    oak=textured(mat('Oak_Wood', (1, 1, 1), rough=0.5), oak_planks()),
    quartz=textured(mat('Quartz_Top', (1, 1, 1), rough=0.18), quartz()),
    tiles=textured(mat('Subway_Tile', (1, 1, 1), rough=0.12), subway_tiles()),
    front=mat('Cabinet_Sage', srgb('#7E8F7B'), rough=0.62),
    white_cab=mat('Cabinet_White', srgb('#F2F1EC'), rough=0.55),
    carcass=mat('Carcass_White', srgb('#E8E6E0'), rough=0.7),
    kick=mat('Toe_Kick', srgb('#2E2E2C'), rough=0.8),
    steel=mat('Brushed_Steel', srgb('#C9CBCD'), rough=0.32, metal=1.0),
    chrome=mat('Chrome', srgb('#E8E8E8'), rough=0.08, metal=1.0),
    black_glass=mat('Black_Glass', srgb('#0C0C0E'), rough=0.06, metal=0.1),
    black_steel=mat('Black_Steel', srgb('#1E1E1F'), rough=0.45, metal=0.7),
    black_plastic=mat('Black_Plastic', srgb('#1A1A1A'), rough=0.6),
    frame=mat('Window_Frame', srgb('#F4F4F2'), rough=0.5),
    light=mat('Light_Panel', srgb('#FFFFFF'), rough=0.5, emit=(1.0, 0.96, 0.9), emit_strength=6.0),
    plant=mat('Plant_Leaf', srgb('#3F6B35'), rough=0.6),
    terracotta=mat('Terracotta', srgb('#B8643F'), rough=0.85),
    # props
    mug=mat('Ceramic_Mug', srgb('#3F6F8F'), rough=0.18),
    ceramic=mat('Ceramic_White', srgb('#F5F4F0'), rough=0.14),
    glass=mat('Glass_Clear', srgb('#DDEBF0'), rough=0.04),
    can=mat('Can_Red', srgb('#C7161E'), rough=0.28, metal=0.9),
    can_top=mat('Can_Alu', srgb('#D7D8DA'), rough=0.25, metal=1.0),
    pet=mat('PET_Bottle', srgb('#BFE3F2'), rough=0.08),
    cap=mat('Bottle_Cap', srgb('#1D5FB8'), rough=0.4),
    paper=mat('Paper', srgb('#ECEAE2'), rough=0.95),
    kraft=textured(mat('Kraft_Box', (1, 1, 1), rough=0.9), kraft()),
    banana=mat('Banana_Peel', srgb('#E0BE3C'), rough=0.7),
    banana_dark=mat('Banana_Bruise', srgb('#5A4423'), rough=0.8),
    apple=mat('Apple_Red', srgb('#B3202A'), rough=0.35),
    stem=mat('Apple_Stem', srgb('#4A3520'), rough=0.8),
    sky=mat('Window_View', srgb('#BFD9EA'), rough=1.0, emit=(0.78, 0.88, 0.95), emit_strength=2.5),
)
for name, a in (('glass', 0.22), ('pet', 0.4)):
    M[name].node_tree.nodes['Principled BSDF'].inputs['Alpha'].default_value = a
    M[name].surface_render_method = 'BLENDED'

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


def solid(name, dims, center, material, bevel=0.002, collide=True, uv=None, friction=0.5, col=None, rot_z=0.0):
    o = box(name, dims, center, material, col or K, bevel=bevel, rot=(0, 0, rot_z))
    if uv:
        uv_cube(o, uv)
    if collide:
        col_box(name, center, dims, rot_z=rot_z, friction=friction)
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


# ================= ROOM =================
W, Dp, H = 6.0, 5.0, 2.6
X0, X1, Y0, Y1 = -W / 2, W / 2, -Dp / 2, Dp / 2
solid('Floor', (W, Dp, 0.1), (0, 0, -0.05), M['floor'], bevel=0, uv=2.0, friction=FRICTION['floor'])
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
cyl('Door_Handle', 0.009, 0.14, (-0.8, Y0 - 0.08, 1.0), M['steel'], K, axis='X', verts=16)
# skirting
for nm, dims, c in (('Skirt_L', (0.015, Dp, 0.08), (X0 + 0.0075, 0, 0.04)), ('Skirt_R', (0.015, Dp, 0.08), (X1 - 0.0075, 0, 0.04)),
                    ('Skirt_F', (W, 0.015, 0.08), (0, Y0 + 0.0075, 0.04))):
    solid(nm, dims, c, M['white_cab'], collide=False)
# window
for nm, dims, c in (('Win_Sill', (1.02, 0.18, 0.04), (-0.9, Y1 - 0.03, WZ0 - 0.02)),
                    ('Win_FrameL', (0.05, 0.1, 1.0), (WX0 + 0.025, Y1 + 0.03, 1.6)),
                    ('Win_FrameR', (0.05, 0.1, 1.0), (WX1 - 0.025, Y1 + 0.03, 1.6)),
                    ('Win_FrameT', (0.9, 0.1, 0.05), (-0.9, Y1 + 0.03, WZ1 - 0.025)),
                    ('Win_Mullion', (0.035, 0.08, 0.95), (-0.9, Y1 + 0.03, 1.6))):
    solid(nm, dims, c, M['frame'], collide=False)
box('Win_Glass', (0.85, 0.006, 0.95), (-0.9, Y1 + 0.04, 1.6), M['glass'], K)
box('Win_View', (2.6, 0.01, 1.8), (-0.9, Y1 + 0.9, 1.5), M['sky'], K)
# ceiling lights
for i, (x, y) in enumerate([(-1.5, -1.0), (1.5, -1.0), (-1.5, 1.4), (1.5, 1.4), (0, 0.25)]):
    cyl(f'Ceiling_Light_{i}', 0.09, 0.01, (x, y, H - 0.004), M['light'], K, verts=32)
    cyl(f'Ceiling_Light_Rim_{i}', 0.1, 0.008, (x, y, H - 0.002), M['steel'], K, verts=32)


# ================= CABINET RUNS =================
def base_run(prefix, origin, rot, length, depth=0.6, sink=None, cooktop=None):
    """A run of base cabinets in a local frame: x along the wall (0..length), wall at y=0, front at y=-depth."""
    root_e = empty(f'RUN_{prefix}', origin, K, size=0.1)
    root_e.rotation_euler = (0, 0, rot)
    bpy.context.view_layer.update()
    items = []

    def add(o):
        items.append(o)
        return o

    add(box(f'{prefix}_Carcass', (length, depth - 0.02, 0.76), (length / 2, -depth / 2 + 0.01, 0.48), M['carcass'], K))
    add(box(f'{prefix}_Kick', (length, depth - 0.08, 0.1), (length / 2, -depth / 2 + 0.03, 0.05), M['kick'], K))
    n = max(1, round(length / 0.6))
    dw = length / n
    for i in range(n):
        cx = dw * (i + 0.5)
        is_oven = cooktop is not None and abs(cx - cooktop) < dw / 2
        if is_oven:
            add(box(f'{prefix}_Oven_{i}', (dw - 0.006, 0.02, 0.6), (cx, -depth - 0.01, 0.42), M['steel'], K, bevel=0.002))
            add(box(f'{prefix}_OvenGlass_{i}', (dw - 0.12, 0.004, 0.34), (cx, -depth - 0.021, 0.42), M['black_glass'], K))
            add(cyl(f'{prefix}_OvenHandle_{i}', 0.01, dw - 0.15, (cx, -depth - 0.05, 0.67), M['steel'], K, axis='X', verts=16))
            add(box(f'{prefix}_OvenPanel_{i}', (dw - 0.006, 0.02, 0.12), (cx, -depth - 0.01, 0.79), M['black_steel'], K))
            continue
        add(box(f'{prefix}_Door_{i}', (dw - 0.006, 0.019, 0.5), (cx, -depth - 0.0095, 0.355), M['front'], K, bevel=0.002))
        add(box(f'{prefix}_Drawer_{i}', (dw - 0.006, 0.019, 0.22), (cx, -depth - 0.0095, 0.74), M['front'], K, bevel=0.002))
        add(cyl(f'{prefix}_DrawerPull_{i}', 0.006, 0.16, (cx, -depth - 0.04, 0.78), M['steel'], K, axis='X', verts=12))
        add(cyl(f'{prefix}_DoorPull_{i}', 0.006, 0.16, (cx, -depth - 0.04, 0.56), M['steel'], K, axis='X', verts=12))
    # countertop (split around the sink opening)
    TZ, TT = 0.88, 0.04
    top_d = depth + 0.02
    if sink is None:
        o = add(box(f'{prefix}_Top', (length, top_d, TT), (length / 2, -top_d / 2, TZ), M['quartz'], K, bevel=0.004))
    else:
        sx, sw, sd = sink
        sy = -0.33
        pieces = [((sx - sw / 2), top_d, (sx - sw / 2) / 2, -top_d / 2),
                  (length - (sx + sw / 2), top_d, (sx + sw / 2 + length) / 2, -top_d / 2),
                  (sw, -sy - sd / 2, sx, (sy + sd / 2) / 2),
                  (sw, top_d + sy - sd / 2, sx, (-top_d + sy - sd / 2) / 2)]
        for j, (w_, d_, cx, cy) in enumerate(pieces):
            add(box(f'{prefix}_Top_{j}', (w_, abs(d_), TT), (cx, cy, TZ), M['quartz'], K, bevel=0.003))
        # stainless basin (inner depth 0.2)
        bz0 = TZ - 0.2
        add(box(f'{prefix}_SinkBottom', (sw, sd, 0.01), (sx, sy, bz0), M['steel'], K))
        for j, (dims, c) in enumerate((((0.01, sd, 0.2), (sx - sw / 2, sy, bz0 + 0.1)), ((0.01, sd, 0.2), (sx + sw / 2, sy, bz0 + 0.1)),
                                       ((sw, 0.01, 0.2), (sx, sy - sd / 2, bz0 + 0.1)), ((sw, 0.01, 0.2), (sx, sy + sd / 2, bz0 + 0.1)))):
            add(box(f'{prefix}_SinkWall_{j}', dims, c, M['steel'], K))
        add(cyl(f'{prefix}_Drain', 0.035, 0.004, (sx, sy, bz0 + 0.006), M['chrome'], K, verts=24))
        tap = to_mesh(curve_tube(f'{prefix}_Faucet', [(sx, -0.06, TZ + 0.02), (sx, -0.06, TZ + 0.3), (sx, -0.14, TZ + 0.38),
                                                        (sx, -0.25, TZ + 0.3), (sx, -0.26, TZ + 0.24)], 0.012, M['chrome'], K))
        add(tap)
        add(cyl(f'{prefix}_FaucetBase', 0.025, 0.03, (sx, -0.06, TZ + 0.035), M['chrome'], K, verts=24))
    if cooktop is not None:
        add(box(f'{prefix}_Cooktop', (0.58, 0.5, 0.006), (cooktop, -0.3, TZ + 0.022), M['black_glass'], K, bevel=0.002))
        for j, (dx, dy, r) in enumerate(((-0.14, -0.15, 0.09), (0.14, -0.15, 0.07), (-0.14, -0.42 + 0.27, 0.07), (0.14, -0.42 + 0.27, 0.09))):
            add(cyl(f'{prefix}_Ring_{j}', r, 0.001, (cooktop + dx, -0.3 + dy + 0.1, TZ + 0.0255), M['black_steel'], K, verts=48))
    for o in items:  # items were built in run-local coordinates
        o.parent = root_e
        o.matrix_parent_inverse.identity()
    for o in items:
        if 'Top' in o.name:
            uv_cube(o, 1.0)
    return root_e


def colliders_for_run(prefix, origin, rot, length, depth=0.6, sink=None, cooktop=None):
    """World-space colliders: cabinet block + countertop (with a real basin for the sink)."""
    c, s = math.cos(rot), math.sin(rot)

    def w(lx, ly, lz):
        return (origin[0] + lx * c - ly * s, origin[1] + lx * s + ly * c, lz)

    TZ, top_d = 0.88, depth + 0.02
    if sink is None:
        col_box(f'{prefix}_Block', w(length / 2, -top_d / 2, 0.45), (length, top_d, 0.9), rot_z=rot, friction=FRICTION['quartz'])
        return
    sx, sw, sd = sink
    sy = -0.33
    left_len, right_len = sx - sw / 2, length - (sx + sw / 2)
    col_box(f'{prefix}_BlockA', w(left_len / 2, -top_d / 2, 0.45), (left_len, top_d, 0.9), rot_z=rot, friction=FRICTION['quartz'])
    col_box(f'{prefix}_BlockB', w(sx + sw / 2 + right_len / 2, -top_d / 2, 0.45), (right_len, top_d, 0.9), rot_z=rot, friction=FRICTION['quartz'])
    back_d, front_d = -sy - sd / 2, top_d + sy - sd / 2
    col_box(f'{prefix}_SinkBack', w(sx, -back_d / 2, 0.45), (sw, back_d, 0.9), rot_z=rot)
    col_box(f'{prefix}_SinkFront', w(sx, -top_d + front_d / 2, 0.45), (sw, front_d, 0.9), rot_z=rot)
    col_box(f'{prefix}_SinkFloor', w(sx, sy, (TZ - 0.2) / 2), (sw, sd, TZ - 0.2 + 0.005), rot_z=rot, friction=FRICTION['steel'])
    col_cyl(f'{prefix}_Faucet', w(sx, -0.06, TZ + 0.15), 0.014, 0.3)
    col_box(f'{prefix}_Spout', w(sx, -0.16, TZ + 0.36), (0.03, 0.22, 0.04), rot_z=rot)


BACK_O, BACK_LEN = (X0, Y1, 0), 4.85   # x -3 .. 1.85
SINK = (2.1, 0.56, 0.42)              # local x, width, depth -> world x -0.9
COOK = 3.9                            # world x 0.9
base_run('Back', BACK_O, 0.0, BACK_LEN, sink=SINK, cooktop=COOK)
colliders_for_run('Back', BACK_O, 0.0, BACK_LEN, sink=SINK)
LEFT_O, LEFT_LEN = (X0, -0.3, 0), 2.2  # along +Y from y=-0.3 to 1.9
# left run: local x -> world +Y, front (local -Y) -> world +X. Origin is on the left wall.
base_run('Left', (X0, -0.3, 0), D(90), LEFT_LEN)
colliders_for_run('Left', (X0, -0.3, 0), D(90), LEFT_LEN)
# backsplash tiles
bs = solid('Backsplash', (BACK_LEN, 0.01, 0.55), (X0 + BACK_LEN / 2, Y1 - 0.005, 0.9 + 0.275), M['tiles'], bevel=0, collide=False, uv=0.6)
solid('Backsplash_L', (0.01, 2.2, 0.55), (X0 + 0.005, 0.8, 0.9 + 0.275), M['tiles'], bevel=0, collide=False, uv=0.6)

# wall cabinets
for i, (a, b) in enumerate([(-3.0, -1.45), (-0.35, 0.55), (1.25, 1.85)]):
    n = max(1, round((b - a) / 0.5))
    dw = (b - a) / n
    box(f'WallCab_Body_{i}', (b - a, 0.34, 0.7), ((a + b) / 2, Y1 - 0.17, 1.8), M['carcass'], K, bevel=0.002)
    for j in range(n):
        cx = a + dw * (j + 0.5)
        box(f'WallCab_Door_{i}_{j}', (dw - 0.006, 0.019, 0.7), (cx, Y1 - 0.35, 1.8), M['white_cab'], K, bevel=0.002)
        cyl(f'WallCab_Pull_{i}_{j}', 0.006, 0.12, (cx, Y1 - 0.375, 1.5), M['steel'], K, axis='X', verts=12)
# range hood
box('Hood_Canopy', (0.7, 0.45, 0.08), (0.9, Y1 - 0.225, 1.55), M['steel'], K, bevel=0.004)
box('Hood_Chimney', (0.28, 0.25, 0.97), (0.9, Y1 - 0.125, 2.08), M['steel'], K, bevel=0.003)
col_box('Hood', (0.9, Y1 - 0.225, 1.55), (0.7, 0.45, 0.08))

# fridge (freezer drawer at the bottom)
FX = (1.92, 2.82)
solid('Fridge_Body', (0.9, 0.72, 1.85), ((FX[0] + FX[1]) / 2, Y1 - 0.36, 0.925), M['steel'], bevel=0.008, friction=FRICTION['steel'])
box('Fridge_DoorTop', (0.88, 0.04, 1.1), ((FX[0] + FX[1]) / 2, Y1 - 0.74, 1.29), M['steel'], K, bevel=0.006)
box('Fridge_DoorBottom', (0.88, 0.04, 0.6), ((FX[0] + FX[1]) / 2, Y1 - 0.74, 0.39), M['steel'], K, bevel=0.006)
cyl('Fridge_HandleTop', 0.012, 0.7, (FX[0] + 0.08, Y1 - 0.8, 1.3), M['chrome'], K, verts=16)
cyl('Fridge_HandleBottom', 0.012, 0.5, ((FX[0] + FX[1]) / 2, Y1 - 0.8, 0.62), M['chrome'], K, axis='X', verts=16)
box('Fridge_Gap', (0.9, 0.044, 0.012), ((FX[0] + FX[1]) / 2, Y1 - 0.74, 0.7), M['black_plastic'], K)

# ================= ISLAND =================
IX, IY = (-1.0, 1.0), (-0.2, 0.7)
icx, icy = sum(IX) / 2, sum(IY) / 2
o = box('Island_Body', (2.0, 0.84, 0.78), (icx, icy, 0.49), M['oak'], K, bevel=0.003)
uv_cube(o, 2.0)
box('Island_Kick', (1.92, 0.76, 0.1), (icx, icy, 0.05), M['kick'], K)
o = box('Island_Top', (2.06, 0.92, 0.04), (icx, icy, 0.88), M['quartz'], K, bevel=0.004)
uv_cube(o, 1.0)
# collision matches what you see: the worktop overhangs the oak body by 4 cm and the toe-kick is
# recessed, so the robot's base can get as close as the body face (not stop at the worktop edge)
col_box('Island_Top', (icx, icy, 0.88), (2.06, 0.92, 0.04), friction=FRICTION['quartz'])
col_box('Island_Body', (icx, icy, 0.48), (2.0, 0.84, 0.76), friction=FRICTION['wood'])
col_box('Island_Kick', (icx, icy, 0.05), (1.92, 0.76, 0.1))
# pendants over the island
for i, x in enumerate((-0.5, 0.5)):
    cyl(f'Pendant_Cord_{i}', 0.003, 1.1, (x, icy, H - 0.55), M['black_plastic'], K, verts=8)
    cyl(f'Pendant_Shade_{i}', 0.13, 0.16, (x, icy, 1.95), M['black_steel'], K, verts=40, r2=0.04)
    cyl(f'Pendant_Bulb_{i}', 0.11, 0.004, (x, icy, 1.869), M['light'], K, verts=32)

# ================= DINING TABLE + CHAIRS =================
TX, TY, TZ = 1.75, -1.35, 0.75
o = box('Table_Top', (1.4, 0.85, 0.035), (TX, TY, TZ + 0.0175), M['oak'], K, bevel=0.004)
uv_cube(o, 2.0)
col_box('Table_Top', (TX, TY, TZ + 0.0175), (1.4, 0.85, 0.035), friction=FRICTION['wood'])
for i, (dx, dy) in enumerate(((-0.62, -0.36), (0.62, -0.36), (-0.62, 0.36), (0.62, 0.36))):
    solid(f'Table_Leg_{i}', (0.045, 0.045, TZ), (TX + dx, TY + dy, TZ / 2), M['black_steel'], bevel=0.002)


def chair(i, x, y, facing):
    """A 4.8 kg dining chair. facing = +1 means the seat faces +Y."""
    seat = box(f'CHAIR_{i}', (0.44, 0.44, 0.03), (x, y, 0.455), M['oak'], P, bevel=0.004)
    uv_cube(seat, 2.0)
    seat['body'], seat['mass'], seat['friction'], seat['restitution'] = 'dynamic', 4.8, 0.6, 0.05
    seat['kind'], seat['label'] = 'furniture', 'Chair'
    parts = []
    for j, (dx, dy) in enumerate(((-0.19, -0.19), (0.19, -0.19), (-0.19, 0.19), (0.19, 0.19))):
        parts.append(cyl(f'CHAIR_{i}_Leg{j}', 0.014, 0.44, (x + dx, y + dy, 0.22), M['black_steel'], P, verts=12))
        col_cyl(f'CHAIR_{i}_Leg{j}', (x + dx, y + dy, 0.22), 0.016, 0.44, seat, friction=0.6)
    by = y - facing * 0.2
    parts.append(box(f'CHAIR_{i}_Back', (0.42, 0.025, 0.36), (x, by, 0.72), M['oak'], P, bevel=0.004))
    parts.append(box(f'CHAIR_{i}_PostL', (0.025, 0.025, 0.45), (x - 0.19, by, 0.69), M['black_steel'], P))
    parts.append(box(f'CHAIR_{i}_PostR', (0.025, 0.025, 0.45), (x + 0.19, by, 0.69), M['black_steel'], P))
    col_box(f'CHAIR_{i}_Seat', (x, y, 0.455), (0.44, 0.44, 0.03), seat)
    col_box(f'CHAIR_{i}_Back', (x, by, 0.72), (0.42, 0.03, 0.42), seat)
    for p_ in parts:
        parent(p_, seat)


chair(0, TX - 0.35, TY - 0.62, +1)
chair(1, TX + 0.35, TY - 0.62, +1)
chair(2, TX - 0.35, TY + 0.62, -1)
chair(3, TX + 0.35, TY + 0.62, -1)

# ================= PEDAL BIN (static, open lid) =================
BX, BY, BR, BH = X0 + 0.25, -0.75, 0.16, 0.62
hollow('Bin_Shell', BR, BR, BH, 0.0015, (BX, BY, 0.0), M['steel'], K, verts=48)
cyl('Bin_Base', BR + 0.004, 0.05, (BX, BY, 0.025), M['black_plastic'], K, verts=48)
hollow('Bin_Liner', BR - 0.004, BR - 0.002, BH - 0.03, 0.001, (BX, BY, 0.015), M['black_plastic'], K, verts=40)
box('Bin_Pedal', (0.1, 0.06, 0.012), (BX + BR + 0.02, BY, 0.03), M['black_plastic'], K, bevel=0.003)
lid = cyl('Bin_Lid', BR + 0.006, 0.012, (BX, BY, BH + 0.006), M['steel'], K, verts=48, bevel=0.003)
# hinge at the wall side (-X): rotate the lid up by 100 degrees so the bin is open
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

# ================= DECOR (static) =================
# kettle + toaster on the back counter, plant on the left counter, knife block
cyl('Kettle_Body', 0.075, 0.2, (0.25, Y1 - 0.25, 1.0), M['steel'], K, verts=40, bevel=0.01, r2=0.065)
cyl('Kettle_Base', 0.085, 0.02, (0.25, Y1 - 0.25, 0.91), M['black_plastic'], K, verts=40)
col_cyl('Kettle', (0.25, Y1 - 0.25, 1.0), 0.08, 0.22)
solid('Toaster', (0.28, 0.17, 0.19), (1.5, Y1 - 0.22, 0.995), M['white_cab'], bevel=0.02)
cyl('Plant_Pot', 0.09, 0.16, (X0 + 0.3, 1.6, 0.98), M['terracotta'], K, verts=32, r2=0.075)
for j in range(7):
    a = j / 7 * 2 * math.pi
    sphere(f'Plant_Leaf_{j}', 0.06, (X0 + 0.3 + 0.05 * math.cos(a), 1.6 + 0.05 * math.sin(a), 1.12 + 0.03 * (j % 3)), M['plant'], K, scale=(1, 0.5, 1.4))
col_cyl('Plant', (X0 + 0.3, 1.6, 1.03), 0.1, 0.26)
box('Board_Cutting', (0.4, 0.26, 0.018), (X0 + 0.32, 0.25, 0.909), M['oak'], K, bevel=0.004)
col_box('Board_Cutting', (X0 + 0.32, 0.25, 0.909), (0.4, 0.26, 0.018), friction=0.6)

# ================= DYNAMIC PROPS =================
def dyn(o, mass, friction, restitution, kind, label):
    o['body'], o['mass'], o['friction'], o['restitution'], o['kind'], o['label'] = 'dynamic', mass, friction, restitution, kind, label
    return o


def mug(x, y, z):
    o = hollow('PROP_Mug', 0.041, 0.041, 0.095, 0.004, (x, y, z), M['mug'], P)
    h = torus('PROP_Mug_Handle', 0.026, 0.0055, (x + 0.05, y, z + 0.05), M['mug'], P, rot=(D(90), 0, 0))
    parent(h, o)
    dyn(o, 0.30, 0.55, 0.15, 'dish', 'Mug')
    col_ring('Mug', (x, y, 0), 0.039, 0.09, 0.006, 12, o, z0=z + 0.005)
    col_cyl('Mug_Bottom', (x, y, z + 0.004), 0.041, 0.008, o)
    col_box('Mug_Handle', (x + 0.065, y, z + 0.05), (0.014, 0.012, 0.06), o)
    return o


def glass_(x, y, z):
    o = hollow('PROP_Glass', 0.032, 0.037, 0.12, 0.003, (x, y, z), M['glass'], P)
    dyn(o, 0.25, 0.5, 0.1, 'dish', 'Glass')
    col_ring('Glass', (x, y, 0), 0.034, 0.112, 0.005, 12, o, z0=z + 0.008)
    col_cyl('Glass_Bottom', (x, y, z + 0.004), 0.032, 0.008, o)
    return o


def plate(x, y, z):
    o = cyl('PROP_Plate', 0.135, 0.02, (x, y, z + 0.01), M['ceramic'], P, verts=64, bevel=0.007, segments=4, r2=0.135)
    dyn(o, 0.45, 0.55, 0.12, 'dish', 'Plate')
    col_cyl('Plate', (x, y, z + 0.01), 0.135, 0.02, o)
    return o


def bowl(x, y, z):
    o = hollow('PROP_Bowl', 0.045, 0.08, 0.06, 0.004, (x, y, z), M['ceramic'], P)
    dyn(o, 0.35, 0.55, 0.12, 'dish', 'Bowl')
    col_cyl('Bowl_Bottom', (x, y, z + 0.005), 0.046, 0.01, o)
    col_ring('Bowl', (x, y, 0), 0.066, 0.05, 0.008, 12, o, z0=z + 0.01)
    return o


def can(x, y, z):
    o = cyl('PROP_Can', 0.033, 0.122, (x, y, z + 0.061), M['can'], P, verts=40, bevel=0.004)
    t = cyl('PROP_Can_Top', 0.029, 0.003, (x, y, z + 0.1215), M['can_top'], P, verts=32)
    parent(t, o)
    dyn(o, 0.015, 0.45, 0.2, 'trash', 'Soda can')
    col_cyl('Can', (x, y, z + 0.061), 0.033, 0.122, o)
    return o


def bottle(x, y, z):
    o = cyl('PROP_Bottle', 0.033, 0.16, (x, y, z + 0.08), M['pet'], P, verts=32, bevel=0.01)
    nk = cyl('PROP_Bottle_Neck', 0.033, 0.04, (x, y, z + 0.18), M['pet'], P, verts=32, r2=0.014)
    cp = cyl('PROP_Bottle_Cap', 0.015, 0.018, (x, y, z + 0.209), M['cap'], P, verts=24)
    parent(nk, o); parent(cp, o)
    dyn(o, 0.03, 0.4, 0.3, 'trash', 'Plastic bottle')
    col_cyl('Bottle', (x, y, z + 0.08), 0.033, 0.16, o)
    col_cyl('Bottle_Neck', (x, y, z + 0.19), 0.016, 0.04, o)
    return o


def paper_ball(x, y, z, r=0.035):
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=r, location=(x, y, z + r))
    o = bpy.context.active_object
    rng = np.random.default_rng(11)
    for v in o.data.vertices:  # crumple
        v.co *= 1.0 + rng.uniform(-0.22, 0.12)
    o = common._finish(o, 'PROP_PaperBall', M['paper'], P, smooth=False)
    dyn(o, 0.01, 0.7, 0.05, 'trash', 'Paper ball')
    col_ball('PaperBall', (x, y, z + r), r * 0.95, o)
    return o


def takeaway(x, y, z):
    o = box('PROP_Takeaway', (0.16, 0.11, 0.06), (x, y, z + 0.03), M['kraft'], P, bevel=0.003)
    uv_cube(o, 0.25)
    dyn(o, 0.05, 0.6, 0.05, 'trash', 'Takeaway box')
    col_box('Takeaway', (x, y, z + 0.03), (0.16, 0.11, 0.06), o)
    return o


def banana(x, y, z):
    o = sphere('PROP_BananaPeel', 0.05, (x, y, z + 0.012), M['banana'], P, scale=(1.7, 0.45, 0.25))
    for j, a in enumerate((-30, 30)):
        f = sphere(f'PROP_BananaFlap_{j}', 0.04, (x + 0.06, y + 0.025 * (1 if a > 0 else -1), z + 0.008), M['banana'], P, scale=(1.4, 0.35, 0.18))
        f.rotation_euler = (0, 0, D(a))
        parent(f, o)
    tip = sphere('PROP_BananaTip', 0.012, (x - 0.085, y, z + 0.012), M['banana_dark'], P)
    parent(tip, o)
    dyn(o, 0.03, 0.8, 0.02, 'trash', 'Banana peel')
    col_box('Banana', (x + 0.01, y, z + 0.012), (0.19, 0.07, 0.024), o)
    return o


def apple(x, y, z):
    o = sphere('PROP_Apple', 0.04, (x, y, z + 0.037), M['apple'], P, scale=(1, 1, 0.92))
    st = cyl('PROP_Apple_Stem', 0.003, 0.02, (x, y, z + 0.08), M['stem'], P, verts=8)
    parent(st, o)
    dyn(o, 0.18, 0.6, 0.2, 'item', 'Apple')
    col_ball('Apple', (x, y, z + 0.037), 0.039, o)
    return o


ITOP, TTOP, LTOP = 0.90, TZ + 0.035, 0.90
mug(-0.45, 0.4, ITOP)
glass_(-0.1, 0.05, ITOP)
can(0.35, 0.4, ITOP)
paper_ball(0.65, 0.1, ITOP)
apple(0.05, 0.5, ITOP)
plate(TX - 0.35, TY + 0.15, TTOP)
bowl(TX + 0.25, TY - 0.05, TTOP)
bottle(TX + 0.5, TY + 0.25, TTOP)
takeaway(TX - 0.1, TY - 0.22, TTOP)
banana(X0 + 0.32, 0.75, LTOP)

spawn = empty('SPAWN_Robot', (-0.6, -1.0, 0), PH, size=0.3, display='SINGLE_ARROW')

# ================= EXPORT =================
bpy.context.view_layer.update()
for o in PH.all_objects:
    o.hide_render = True
export_glb(OUT_GLB, list(bpy.context.scene.objects))
bpy.ops.wm.save_as_mainfile(filepath=OUT_BLEND)


def top_z(name):
    o = bpy.data.objects[name]
    return round(max((o.matrix_world @ v.co).z for v in o.data.vertices), 4)


result = {
    'objects': len(bpy.context.scene.objects),
    'tris': sum(sum(len(p.vertices) - 2 for p in o.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.polygons)
                for o in bpy.context.scene.objects if o.type == 'MESH'),
    'colliders': len([o for o in PH.all_objects if o.name.startswith('COL_')]),
    'counter_top_z': top_z('Back_Top_0'), 'island_top_z': top_z('Island_Top'), 'table_top_z': top_z('Table_Top'),
    'bin_height': top_z('Bin_Shell'), 'props': len([o for o in P.objects if o.get('body') == 'dynamic']),
}
print('RESULT', result)
