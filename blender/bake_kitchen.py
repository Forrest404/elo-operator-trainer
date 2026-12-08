"""Bakes the kitchen's lighting with Cycles and re-exports public/assets/kitchen.glb with it.

Run after build_kitchen.py:
  Blender -b blender/kitchen.blend --python blender/bake_kitchen.py -- [--size 2048] [--samples 1024] [--quick]

What it makes:
  * Lighting: daylight (Poly Haven HDRI) through the window, a low sun patch, ceiling downlights,
    the two pendants and the LED strips under the wall cabinets.
  * A second UV map ("Lightmap") on every fixed mesh and every door/drawer mesh, packed into a few
    shared atlases, and Cycles' diffuse light (direct + bounced, without the surface colour) baked
    into them. Doors and drawers are baked shut.
  * public/assets/lightmaps/lm<i>.png: 8-bit sRGB, value = light / scale. The scale per atlas is in the
    glb scene extras ("lightmaps", JSON), each baked object carries extras.lightmap = atlas index.
    three.js: lightMap = the PNG on uv channel 1, lightMapIntensity = scale * pi.
  * public/assets/lightmaps/env.hdr: a 360 degree view of the lit kitchen for reflections and for
    lighting the things that move (robot, items).
  * public/assets/lightmaps/window.jpg: the view out of the window (shown on Win_View).
  * blender/renders/ref_*.png: Cycles reference renders to compare with the browser.
"""
import bpy, bmesh, json, math, os, sys, time
import numpy as np
from mathutils import Matrix, Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import importlib, common
importlib.reload(common)
from common import export_glb

argv = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []
opt = lambda k, d: type(d)(argv[argv.index(k) + 1]) if k in argv else d
QUICK = '--quick' in argv
SIZE = opt('--size', 512 if QUICK else 2048)
SAMPLES = opt('--samples', 64 if QUICK else 1024)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_DIR = os.path.join(ROOT, 'public', 'assets', 'lightmaps')
OUT_GLB = os.path.join(ROOT, 'public', 'assets', 'kitchen.glb')
REF_DIR = os.path.join(ROOT, 'blender', 'renders')
HDRI = os.path.join(ROOT, 'blender', 'assets', 'polyhaven', 'hdri', 'greenwich_park_02.hdr')
os.makedirs(OUT_DIR, exist_ok=True)
os.makedirs(REF_DIR, exist_ok=True)
scene = bpy.context.scene
T0 = time.time()
log = lambda *a: print(f'[bake {time.time() - T0:6.1f}s]', *a, flush=True)

# ---------------- Cycles on the GPU ----------------
scene.render.engine = 'CYCLES'
prefs = bpy.context.preferences.addons['cycles'].preferences
for dev_type in ('METAL', 'OPTIX', 'CUDA', 'HIP'):
    try:
        prefs.compute_device_type = dev_type
        prefs.get_devices()
        if any(d.type == dev_type for d in prefs.devices):
            for d in prefs.devices:
                d.use = True
            scene.cycles.device = 'GPU'
            break
    except TypeError:
        continue
log('device', scene.cycles.device, prefs.compute_device_type)
scene.cycles.samples = SAMPLES
scene.cycles.use_adaptive_sampling = False
scene.cycles.max_bounces = 8
scene.cycles.diffuse_bounces = 6
scene.cycles.glossy_bounces = 2
scene.cycles.transparent_max_bounces = 8
scene.cycles.sample_clamp_indirect = 8.0  # kills fireflies from the small bright lamps
scene.view_settings.view_transform = 'AgX'
scene.view_settings.look = 'None'
scene.view_settings.exposure = 0.0

# ---------------- lights ----------------
LIGHTS = bpy.data.collections.new('BakeLights')
scene.collection.children.link(LIGHTS)


def light(name, kind, loc, energy, color=(1.0, 0.92, 0.82), **kw):
    ld = bpy.data.lights.new(name, kind)
    ld.energy = energy
    ld.color = color
    for k, v in kw.items():
        setattr(ld, k, v)
    o = bpy.data.objects.new(name, ld)
    o.location = loc
    LIGHTS.objects.link(o)
    return o


H = 2.6
for i, (x, y) in enumerate(scene.get('downlights', [])):
    light(f'BK_Down{i}', 'AREA', (x, y, H - 0.012), 32.0, shape='DISK', size=0.08, spread=math.radians(110))
for i, (x, y, z) in enumerate(scene.get('pendants', [])):
    light(f'BK_Pendant{i}', 'POINT', (x, y, z - 0.03), 18.0, color=(1.0, 0.86, 0.7), shadow_soft_size=0.07)
# low afternoon sun through the window (window in the back wall, room towards -Y)
sun_dir = Vector((0.35, -0.8, -0.5)).normalized()
sun = light('BK_Sun', 'SUN', (0, 3, 3), 2.2, color=(1.0, 0.95, 0.86), angle=math.radians(0.8))
sun.rotation_euler = (-sun_dir).to_track_quat('Z', 'Y').to_euler()

# daylight sky
world = scene.world or bpy.data.worlds.new('World')
scene.world = world
world.use_nodes = True
nt = world.node_tree
nt.nodes.clear()
env = nt.nodes.new('ShaderNodeTexEnvironment')
env.image = bpy.data.images.load(HDRI, check_existing=True)
mapping = nt.nodes.new('ShaderNodeMapping')
mapping.inputs['Rotation'].default_value[2] = math.radians(200)  # trees and sky in the window, not the sun disc
coord = nt.nodes.new('ShaderNodeTexCoord')
bg = nt.nodes.new('ShaderNodeBackground')
bg.inputs['Strength'].default_value = 1.0
outn = nt.nodes.new('ShaderNodeOutputWorld')
nt.links.new(coord.outputs['Generated'], mapping.inputs['Vector'])
nt.links.new(mapping.outputs['Vector'], env.inputs['Vector'])
nt.links.new(env.outputs['Color'], bg.inputs['Color'])
nt.links.new(bg.outputs['Background'], outn.inputs['Surface'])

view = bpy.data.objects.get('Win_View')
if view:  # the painted backdrop would block the real sky: the sky lights the room, the backdrop is for three.js
    view.hide_render = True

# ---------------- what gets a lightmap ----------------
SKIP_MATS = {'Glass_Clear', 'Shelf_Glass', 'Light_Panel', 'Window_View', 'PET_Bottle'}
props = bpy.data.collections['Props']
parts = bpy.data.collections['Parts']
kitchen = bpy.data.collections['Kitchen']


def in_coll(o, c):
    return o.name in c.all_objects


def bakeable(o):
    if o.type != 'MESH' or o.hide_render or in_coll(o, props) or o.name == 'Win_View':
        return False
    mats = [s.material for s in o.material_slots if s.material]
    if not mats or all(m.name in SKIP_MATS for m in mats):
        return False
    return len(o.data.polygons) > 0


ROOM = ('Floor', 'Ceiling', 'Wall_', 'Backsplash', 'Skirt_', 'Door', 'Win_')
CABS = ('Back', 'Left', 'WallCab', 'Fridge', 'Hood', 'RUN_')


def atlas_of(o):
    if in_coll(o, parts):
        return 3
    if o.name.startswith(ROOM):
        return 0
    if o.name.startswith(CABS):
        return 1
    return 2


targets = [o for o in scene.objects if bakeable(o)]
ATLASES = [[o for o in targets if atlas_of(o) == i] for i in range(4)]
log('baking', len(targets), 'objects in atlases of', [len(a) for a in ATLASES], 'at', SIZE, 'px,', SAMPLES, 'samples')

# ---------------- lightmap UVs ----------------
for o in targets:
    if o.data.users > 1:
        o.data = o.data.copy()
    uvs = o.data.uv_layers
    while len(uvs) > 1:  # keep the texture UV as TEXCOORD_0, the lightmap becomes TEXCOORD_1
        uvs.remove(uvs[-1])
    if len(uvs) == 0:
        uvs.new(name='UVMap')
    uvs.new(name='Lightmap')
    uvs.active = uvs['Lightmap']
    o['lightmap'] = atlas_of(o)

bpy.ops.object.mode_set(mode='OBJECT') if bpy.context.object and bpy.context.object.mode != 'OBJECT' else None


def select_only(objs):
    for o in bpy.context.view_layer.objects:
        o.select_set(False)
    for o in objs:
        o.hide_set(False)
        o.select_set(True)
    bpy.context.view_layer.objects.active = objs[0]


MARGIN = 6 / SIZE
for i, objs in enumerate(ATLASES):
    select_only(objs)
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.reveal()
    bpy.ops.mesh.select_all(action='SELECT')
    bpy.ops.uv.smart_project(angle_limit=math.radians(60), island_margin=MARGIN, area_weight=0.0, scale_to_bounds=False)
    bpy.ops.uv.select_all(action='SELECT')
    bpy.ops.uv.average_islands_scale()
    bpy.ops.uv.pack_islands(margin=MARGIN, rotate=True, shape_method='CONCAVE')
    bpy.ops.object.mode_set(mode='OBJECT')
    log('unwrapped atlas', i)

# ---------------- bake ----------------
# Doors and drawers open in the app, so the light baked into the cupboards must not be the dark of
# a shut cupboard: the room and cabinets are baked with the doors and drawers left out, and the
# doors and drawers themselves part-open (their backs then face the room, as they will when seen).
PART_ROOTS = [o for o in parts.objects if o.name.startswith('PART_') and 'joint' in o]
PART_OBJS = [o for o in parts.all_objects if o.type == 'MESH']
CLOSED = {}  # kept here, not on the objects, where it would end up in the glTF extras


def pose_parts(opened):
    for e in PART_ROOTS:
        if not opened:
            e.matrix_basis = CLOSED[e.name]
            continue
        CLOSED[e.name] = e.matrix_basis.copy()
        gx, gy, gz = e['axis']
        axis = Vector((gx, -gz, gy))  # glTF axes back to Blender's
        travel = e['range'][1]
        if e['joint'] == 'hinge':
            e.matrix_basis = e.matrix_basis @ Matrix.Rotation(min(travel, math.radians(70)), 4, axis)
        else:
            e.matrix_basis = e.matrix_basis @ Matrix.Translation(axis * travel * 0.8)
    bpy.context.view_layer.update()


images = []
for i, objs in enumerate(ATLASES):
    img = bpy.data.images.new(f'LM{i}', SIZE, SIZE, alpha=True, float_buffer=True)
    img.colorspace_settings.name = 'Non-Color'
    img.generated_color = (0, 0, 0, 0)
    images.append(img)
    mats = {s.material for o in objs for s in o.material_slots if s.material}
    for m in mats:
        nodes = m.node_tree.nodes
        n = nodes.get('LM_BAKE') or nodes.new('ShaderNodeTexImage')
        n.name = 'LM_BAKE'
        n.image = img
        n.select = True
        nodes.active = n
    is_parts = i == 3
    if is_parts:
        pose_parts(True)
    else:
        for o in PART_OBJS:
            o.hide_render = True
    # Cycles bakes object by object, with a fixed cost each: bake one joined copy of the atlas instead
    # (modifiers applied, world space), with the originals hidden so they don't shadow the copy
    dg = bpy.context.evaluated_depsgraph_get()
    copies = []
    for o in objs:
        me = bpy.data.meshes.new_from_object(o.evaluated_get(dg), preserve_all_data_layers=True, depsgraph=dg)
        me.transform(o.matrix_world)
        c = bpy.data.objects.new(f'BK_{o.name}', me)
        LIGHTS.objects.link(c)
        copies.append(c)
    select_only(copies)
    bpy.ops.object.join()
    joined = bpy.context.view_layer.objects.active
    joined.data.uv_layers.active = joined.data.uv_layers['Lightmap']
    for o in objs:
        o.hide_render = True
    t = time.time()
    bpy.ops.object.bake(type='DIFFUSE', pass_filter={'DIRECT', 'INDIRECT'}, margin=max(2, SIZE // 256), margin_type='EXTEND',
                        use_clear=True, target='IMAGE_TEXTURES')
    for o in objs:
        o.hide_render = False
    if is_parts:
        pose_parts(False)
    else:
        for o in PART_OBJS:
            o.hide_render = False
    bpy.data.objects.remove(joined)
    log(f'baked atlas {i} in {time.time() - t:.0f}s')

# tidy the bake nodes away so the export doesn't pick up the float images
for m in bpy.data.materials:
    if m.node_tree and (n := m.node_tree.nodes.get('LM_BAKE')):
        m.node_tree.nodes.remove(n)


def srgb(x):
    x = np.clip(x, 0, 1)
    return np.where(x <= 0.0031308, x * 12.92, 1.055 * np.power(x, 1 / 2.4) - 0.055)


def denoise(rgb, covered, radius=2):
    """A light edge-stopping blur: evens out leftover sampling noise without smearing shadow edges
    (only inside each island: uncovered texels never bleed in)."""
    acc = np.zeros_like(rgb)
    wsum = np.zeros(rgb.shape[:2])
    lum = rgb.mean(-1) + 1e-4
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            sh = np.roll(np.roll(rgb, dy, 0), dx, 1)
            cv = np.roll(np.roll(covered, dy, 0), dx, 1)
            sl = sh.mean(-1) + 1e-4
            w = cv * np.exp(-((np.log(sl / lum)) ** 2) / (2 * 0.25 ** 2)) * np.exp(-(dx * dx + dy * dy) / (2 * radius ** 2))
            acc += sh * w[..., None]
            wsum += w
    return np.where(wsum[..., None] > 0, acc / np.maximum(wsum, 1e-6)[..., None], rgb)


meta = []
for i, img in enumerate(images):
    px = np.empty(SIZE * SIZE * 4, dtype=np.float32)
    img.pixels.foreach_get(px)
    px = px.reshape(SIZE, SIZE, 4)
    rgb, covered = px[..., :3], px[..., 3] > 0.5
    rgb = denoise(rgb, covered) if covered.any() else rgb
    lum = rgb[covered].max(-1) if covered.any() else np.array([1.0])
    # the brightest 0.5% (right under a lamp) may clip; everything else keeps its levels
    scale = float(max(np.percentile(lum, 99.5), 1e-3))
    out = np.ones((SIZE, SIZE, 4), dtype=np.float32)
    out[..., :3] = srgb(rgb / scale)
    o = bpy.data.images.new(f'LM{i}_png', SIZE, SIZE, alpha=False)
    o.colorspace_settings.name = 'sRGB'
    o.pixels.foreach_set(out.ravel())
    o.filepath_raw = os.path.join(OUT_DIR, f'lm{i}.png')
    o.file_format = 'PNG'
    o.save()
    meta.append({'file': f'lm{i}.png', 'scale': round(scale, 5)})
    log(f'atlas {i}: scale {scale:.3f}, coverage {covered.mean() * 100:.0f}%')
scene['lightmaps'] = json.dumps(meta)

# ---------------- window view, 360 environment, reference renders ----------------
cam_d = bpy.data.cameras.new('BK_Cam')
cam = bpy.data.objects.new('BK_Cam', cam_d)
LIGHTS.objects.link(cam)
scene.camera = cam


def render(path, res, fmt='PNG', samples=None):
    scene.render.resolution_x, scene.render.resolution_y = res
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = fmt
    if fmt == 'HDR':
        scene.render.image_settings.color_depth = '32'
    scene.cycles.samples = samples or 256
    scene.cycles.use_denoising = True
    scene.render.filepath = path
    bpy.ops.render.render(write_still=True)


def look(pos, target):
    cam.location = pos
    cam.rotation_euler = (Vector(target) - Vector(pos)).to_track_quat('-Z', 'Y').to_euler()


# the window view: the sky alone, seen from the sink through the window
hidden = [o for o in scene.objects if not o.hide_render and o.type in ('MESH', 'LIGHT') and o != sun]
for o in hidden:
    o.hide_render = True
cam_d.type, cam_d.lens = 'PERSP', 18
look((-0.9, 1.0, 1.55), (-0.9, 3.5, 1.5))
scene.view_settings.view_transform = 'Standard'
render(os.path.join(OUT_DIR, 'window.png'), (1024, 708), samples=16)
for o in hidden:
    o.hide_render = False
scene.view_settings.view_transform = 'AgX'
if view:
    img = bpy.data.images.load(os.path.join(OUT_DIR, 'window.png'))
    m = view.material_slots[0].material
    nodes, links = m.node_tree.nodes, m.node_tree.links
    bsdf = next(n for n in nodes if n.type == 'BSDF_PRINCIPLED')
    tex = nodes.new('ShaderNodeTexImage')
    tex.image = img
    links.new(tex.outputs['Color'], bsdf.inputs['Base Color'])
    links.new(tex.outputs['Color'], bsdf.inputs['Emission Color'])
    bsdf.inputs['Emission Strength'].default_value = 1.0
    # UVs spanning the plane, as seen from inside the room
    me = view.data
    uv = me.uv_layers[0] if me.uv_layers else me.uv_layers.new(name='UVMap')
    xs = [v.co.x for v in me.vertices]
    zs = [v.co.z for v in me.vertices]
    for poly in me.polygons:
        for li in poly.loop_indices:
            co = me.vertices[me.loops[li].vertex_index].co
            uv.data[li].uv = ((co.x - min(xs)) / (max(xs) - min(xs)), (co.z - min(zs)) / (max(zs) - min(zs)))

# 360 degree environment from the middle of the room, robot's eye height
cam_d.type = 'PANO'
cam_d.panorama_type = 'EQUIRECTANGULAR'
cam.location = (0.0, -0.5, 1.3)
cam.rotation_euler = (math.radians(90), 0, math.radians(-90))  # three.js equirect: -Z of three (Blender +Y) at the centre... see main.ts
render(os.path.join(OUT_DIR, 'env.hdr'), (1024, 512) if not QUICK else (512, 256), fmt='HDR', samples=128 if QUICK else 512)

# Cycles reference views (same cameras as the browser comparison)
cam_d.type, cam_d.lens = 'PERSP', 20
REFS = {'spawn': ((-0.6, -1.9, 1.55), (-0.6, 1.0, 0.95)), 'corner': ((2.4, -2.2, 1.7), (-1.2, 1.4, 0.9)),
        'sink': ((-0.2, 0.6, 1.45), (-1.2, 2.5, 0.9))}
for name, (pos, tgt) in REFS.items():
    look(pos, tgt)
    render(os.path.join(REF_DIR, f'ref_{name}.png'), (1280, 720) if not QUICK else (640, 360), samples=64 if QUICK else 512)
scene['ref_views'] = json.dumps({k: [list(p), list(t), 20] for k, (p, t) in REFS.items()})
log('rendered window, environment and references')

# ---------------- export ----------------
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(ROOT, 'blender', 'kitchen_baked.blend'))
export_glb(OUT_GLB, [o for o in scene.objects if o.type not in ('LIGHT', 'CAMERA')], image_format='WEBP')
log('exported', OUT_GLB, round(os.path.getsize(OUT_GLB) / 1e6, 1), 'MB')
print('BAKED', json.dumps({'atlases': meta, 'objects': len(targets)}))
