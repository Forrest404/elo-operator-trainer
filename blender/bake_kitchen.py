"""Bakes the kitchen's lighting with Cycles and re-exports public/assets/kitchen.glb with it.

Run after build_kitchen.py:
  Blender -b blender/kitchen.blend --python blender/bake_kitchen.py -- [--size 2048] [--samples 1024] [--quick]

Each atlas is baked by a Blender of its own (this script again, with --atlas N --dump DIR): on the
Mac's GPU the second or third bake in one Blender ran out of memory, and once Metal fails that
Blender cannot recover. A failed atlas is tried again in a new Blender, three times at most; if it
still fails, nothing is written and the last good bake stays.

What it makes:
  * Lighting: daylight (Poly Haven HDRI) through the window, a low sun patch, ceiling downlights,
    the two pendants and the LED strips under the wall cabinets.
  * A second UV map ("Lightmap") on every fixed mesh and every door/drawer mesh, packed into a few
    shared atlases, and Cycles' diffuse light (direct + bounced, without the surface colour) baked
    into them. Loose things (dishes, trash, chairs) are left out, so their shadows are not burnt
    into the table and floor. Cupboards are baked without their doors, so they are lit when opened;
    doors and drawers get their fronts baked shut and their insides part-open.
  * public/assets/lightmaps/lm<i>.png: 8-bit sRGB, value = light / scale. The scale per atlas is in the
    glb scene extras ("lightmaps", JSON), each baked object carries extras.lightmap = atlas index.
    three.js: lightMap = the PNG on uv channel 1, lightMapIntensity = scale * pi.
  * public/assets/lightmaps/env.hdr: a 360 degree view of the lit kitchen for reflections and for
    lighting the things that move (robot, items).
  * public/assets/lightmaps/window.jpg: the view out of the window (shown on Win_View).
  * blender/renders/ref_*.png: Cycles reference renders to compare with the browser.
"""
import bpy, bmesh, hashlib, json, math, os, shutil, subprocess, sys, tempfile, time, warnings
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
ATLAS = opt('--atlas', -1)  # set: bake only this atlas, save it to DUMP and stop (see the top)
DUMP = opt('--dump', '')

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_DIR = os.path.join(ROOT, 'public', 'assets', 'lightmaps')
OUT_GLB = os.path.join(ROOT, 'public', 'assets', 'kitchen.glb')
REF_DIR = os.path.join(ROOT, 'blender', 'renders')
HDRI = os.path.join(ROOT, 'blender', 'assets', 'polyhaven', 'hdri', 'greenwich_park_02.hdr')
os.makedirs(OUT_DIR, exist_ok=True)
os.makedirs(REF_DIR, exist_ok=True)
scene = bpy.context.scene
T0 = time.time()
log = lambda *a: print(f'[bake {time.time() - T0:6.1f}s]' + (f' atlas {ATLAS}:' if ATLAS >= 0 else ''), *a, flush=True)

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
# in 512 px tiles: a whole 2048 px atlas at once ran the Mac's GPU out of memory (the kitchen grew,
# and other apps share the GPU); tiles take about twice as long
scene.cycles.use_auto_tile = True
scene.cycles.tile_size = 512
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
# Loose things (dishes, trash, chairs) get moved, so their shadows must not be baked into the table
# and floor: they are left out of every bake, and cast live shadows in the app instead.
PROP_OBJS = [o for o in props.all_objects if o.type == 'MESH' and not o.hide_render]
for o in PROP_OBJS:
    o.hide_render = True
# Doors and drawers open in the app, so the light baked into the cupboards must not be the dark of
# a shut cupboard: the room and cabinets are baked with the doors and drawers left out. The doors
# and drawers themselves are baked twice: their fronts and handles shut (how they are nearly always
# seen), everything else (backs, edges, drawer boxes) part-open, facing the room.
PART_ROOTS = [o for o in parts.objects if o.name.startswith('PART_') and 'joint' in o]
PART_OBJS = [o for o in parts.all_objects if o.type == 'MESH']
CLOSED = {}  # kept here, not on the objects, where it would end up in the glTF extras


def part_root_of(o):
    while o and not (o.name.startswith('PART_') and 'joint' in o):
        o = o.parent
    return o


def is_handle(o):
    return '_Bar' in o.name or '_Post' in o.name


def front_planes():
    """How far out of its cabinet each door or drawer's front face lies (along its outward normal,
    handle aside). Call with the parts shut."""
    planes = {}
    for o in PART_OBJS:
        root = part_root_of(o)
        if not root or is_handle(o):
            continue
        out = (root.matrix_world.to_3x3() @ Vector((0, -1, 0))).normalized()
        d = max((o.matrix_world @ v.co).dot(out) for v in o.data.vertices)
        planes[root.name] = max(planes.get(root.name, -1e9), d)
    return planes


def world_copies(objs, flags=None, planes=None):
    """One joined world-space copy of objs (modifiers applied). Cycles bakes object by object with a
    fixed cost each, so one copy per atlas is far faster. With `flags` (a dict filled on the first
    call and reused on the next), every face is marked 1 if it is part of a door or drawer's front:
    its handle, or a face on the front itself, facing out of the cabinet (`planes`: front_planes()).
    A drawer's rear wall also faces out, but from inside the box: that is not its front."""
    dg = bpy.context.evaluated_depsgraph_get()
    copies = []
    for o in objs:
        me = bpy.data.meshes.new_from_object(o.evaluated_get(dg), preserve_all_data_layers=True, depsgraph=dg)
        me.transform(o.matrix_world)
        me.update()
        if flags is not None:
            if o.name not in flags:
                root = part_root_of(o)
                out = (root.matrix_world.to_3x3() @ Vector((0, -1, 0))).normalized() if root else Vector((0, 0, 0))
                plane = planes.get(root.name, 1e9) if root else 1e9
                flags[o.name] = [1 if is_handle(o) or (p.normal.dot(out) > 0.5 and p.center.dot(out) > plane - 0.03) else 0
                                 for p in me.polygons]
            a = me.attributes.new('front', 'INT', 'FACE')
            a.data.foreach_set('value', flags[o.name])
        c = bpy.data.objects.new(f'BK_{o.name}', me)
        LIGHTS.objects.link(c)
        copies.append(c)
    select_only(copies)
    bpy.ops.object.join()
    joined = bpy.context.view_layer.objects.active
    joined.data.uv_layers.active = joined.data.uv_layers['Lightmap']
    return joined


def keep_faces(obj, front):
    """Delete the faces of a world_copies() mesh whose 'front' mark is not `front`."""
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    layer = bm.faces.layers.int['front']
    bmesh.ops.delete(bm, geom=[f for f in bm.faces if f[layer] != front], context='FACES')
    bm.to_mesh(obj.data)
    bm.free()


def bake_into(img, mats, obj, margin):
    for m in mats:
        nodes = m.node_tree.nodes
        n = nodes.get('LM_BAKE') or nodes.new('ShaderNodeTexImage')
        n.name = 'LM_BAKE'
        n.image = img
        n.select = True
        nodes.active = n
    select_only([obj])
    bpy.ops.object.bake(type='DIFFUSE', pass_filter={'DIRECT', 'INDIRECT'}, margin=margin, margin_type='EXTEND',
                        use_clear=True, target='IMAGE_TEXTURES')
    # when the GPU runs short of memory, Cycles prints an error and carries on, leaving the image empty
    if not (pixels(img)[..., 3] > 0.5).any():
        raise SystemExit(f'{img.name}: the bake came back empty (GPU out of memory?)')


def pixels(img):
    px = np.empty(SIZE * SIZE * 4, dtype=np.float32)
    img.pixels.foreach_get(px)
    return px.reshape(SIZE, SIZE, 4)


def dilate(px, n):
    """Grow the baked islands n texels into the empty space round them (what the bake's own margin does)."""
    px = px.copy()
    for _ in range(n):
        cov = px[..., 3] > 0.5
        acc = np.zeros_like(px[..., :3])
        cnt = np.zeros(px.shape[:2])
        for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            c = np.roll(np.roll(cov, dy, 0), dx, 1)
            acc += np.roll(np.roll(px[..., :3], dy, 0), dx, 1) * c[..., None]
            cnt += c
        grow = ~cov & (cnt > 0)
        px[grow, :3] = acc[grow] / cnt[grow][:, None]
        px[grow, 3] = 1.0
    return px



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


def bake_atlas(i, objs, img):
    mats = {s.material for o in objs for s in o.material_slots if s.material}
    t = time.time()
    MARGIN_PX = max(2, SIZE // 256)
    if i != 3:
        # the originals are hidden so they don't shadow their copy; the doors and drawers are left out
        joined = world_copies(objs)
        for o in objs + PART_OBJS:
            o.hide_render = True
        bake_into(img, mats, joined, MARGIN_PX)
        for o in objs + PART_OBJS:
            o.hide_render = False
        bpy.data.objects.remove(joined)
    else:
        flags = {}
        shut = world_copies(objs, flags, front_planes())
        keep_faces(shut, 1)
        pose_parts(True)
        opened = world_copies(objs, flags)
        keep_faces(opened, 0)
        pose_parts(False)
        for o in objs:
            o.hide_render = True
        halves = []
        for mine, other in ((shut, opened), (opened, shut)):
            other.hide_render = True
            mine.hide_render = False
            half = bpy.data.images.new(f'LM{i}_half{len(halves)}', SIZE, SIZE, alpha=True, float_buffer=True)
            half.colorspace_settings.name = 'Non-Color'
            half.generated_color = (0, 0, 0, 0)
            bake_into(half, mats, mine, 0)
            halves.append(pixels(half))
            bpy.data.images.remove(half)
        for o in objs:
            o.hide_render = False
        bpy.data.objects.remove(shut)
        bpy.data.objects.remove(opened)
        a, b = halves
        both = np.where((a[..., 3] > 0.5)[..., None], a, b)
        img.pixels.foreach_set(dilate(both, MARGIN_PX).ravel())
    log(f'baked atlas {i} in {time.time() - t:.0f}s')


def uv_print(objs):
    """A fingerprint of an atlas's lightmap UVs: a Blender of its own must have packed them the same way."""
    h = hashlib.sha1()
    for o in objs:
        layer = o.data.uv_layers['Lightmap'].data
        uv = np.empty(len(layer) * 2, dtype=np.float32)
        layer.foreach_get('uv', uv)
        h.update(o.name.encode())
        h.update(np.round(uv, 5).tobytes())
    return h.hexdigest()


def bake_elsewhere(i, objs, into):
    """Bake atlas i in a new Blender, three tries at most; its pixels."""
    want = uv_print(objs)
    npy, fp = os.path.join(into, f'atlas{i}.npy'), os.path.join(into, f'atlas{i}.uv')
    cmd = [bpy.app.binary_path, '-b', bpy.data.filepath, '--python', os.path.abspath(__file__), '--',
           '--atlas', str(i), '--dump', into, '--size', str(SIZE), '--samples', str(SAMPLES)] + (['--quick'] if QUICK else [])
    for attempt in range(3):
        for f in (npy, fp):
            if os.path.exists(f):
                os.remove(f)
        run = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        for line in run.stdout:  # pass on how it went, not Cycles' chatter
            if 'baked atlas' in line or 'came back empty' in line:
                log('  ' + line.split('] ', 1)[-1].strip())
        run.wait()
        if os.path.exists(npy) and os.path.exists(fp) and open(fp).read() == want:
            return np.load(npy)
        why = 'its lightmap UVs came out different' if os.path.exists(fp) else 'it failed'
        log(f'atlas {i}: {why}' + (f', baking it again ({attempt + 2} of 3)' if attempt < 2 else ''))
    shutil.rmtree(into, ignore_errors=True)
    raise SystemExit(f'atlas {i} could not be baked; nothing written')


images = []
work = tempfile.mkdtemp(prefix='kitchen-bake-') if ATLAS < 0 else None
for i, objs in enumerate(ATLASES):
    img = bpy.data.images.new(f'LM{i}', SIZE, SIZE, alpha=True, float_buffer=True)
    img.colorspace_settings.name = 'Non-Color'
    img.generated_color = (0, 0, 0, 0)
    images.append(img)
    if ATLAS == i:
        bake_atlas(i, objs, img)
        np.save(os.path.join(DUMP, f'atlas{i}.npy'), pixels(img))
        with open(os.path.join(DUMP, f'atlas{i}.uv'), 'w') as f:
            f.write(uv_print(objs))
        sys.exit(0)
    if ATLAS < 0:
        img.pixels.foreach_set(bake_elsewhere(i, objs, work).ravel())
if work:
    shutil.rmtree(work, ignore_errors=True)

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


def despeckle(rgb, covered, passes=2):
    """Cycles leaves the odd far-too-bright texel in dim corners (fireflies). Any texel more than twice
    as bright as the median of its neighbours is pulled down to that median."""
    rgb = rgb.copy()
    for _ in range(passes):
        lum = rgb.mean(-1)
        around = np.where(covered, lum, np.nan)
        stack = np.stack([np.roll(np.roll(around, dy, 0), dx, 1) for dy in (-1, 0, 1) for dx in (-1, 0, 1) if (dy, dx) != (0, 0)])
        with warnings.catch_warnings():
            warnings.simplefilter('ignore')  # texels with no covered neighbour
            med = np.nanmedian(stack, axis=0)
        hot = covered & np.isfinite(med) & (lum > 2 * med + 0.02)
        rgb[hot] *= (med[hot] / lum[hot])[:, None]
    return rgb


# every atlas is checked before any file is written, so a failed bake leaves the last good one in place
for i, img in enumerate(images):
    share = (pixels(img)[..., 3] > 0.5).mean()
    if share < 0.3:
        raise SystemExit(f'atlas {i} is only {share * 100:.0f}% covered (the bake failed); nothing written')

meta = []
for i, img in enumerate(images):
    px = pixels(img)
    rgb, covered = px[..., :3], px[..., 3] > 0.5
    rgb = denoise(despeckle(rgb, covered), covered) if covered.any() else rgb
    lum = rgb[covered].max(-1) if covered.any() else np.array([1.0])
    # the brightest 0.5% (right under a lamp) may clip; everything else keeps its levels
    # (capped: a lamp shade right at its bulb must not cost the table top its 8-bit precision)
    scale = float(min(max(np.percentile(lum, 99.5), 1e-3), 6.0))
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
    # Blender notes the .blend's full path (home folder name included) in every image it saves: leave it out
    scene.render.use_stamp_filename = False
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

for o in PROP_OBJS:
    o.hide_render = False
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
