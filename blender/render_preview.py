"""Render preview images of a .blend for visual review.
Usage: Blender -b <file.blend> --python blender/render_preview.py -- <out_prefix> <target_x,y,z> <dist> <views...>
Each view is "az,el" in degrees (az 0 = looking at the model's front, which faces +Y).
"""
import bpy, math, sys
from mathutils import Vector

argv = sys.argv[sys.argv.index('--') + 1:]
out, target, dist = argv[0], Vector([float(v) for v in argv[1].split(',')]), float(argv[2])
views = argv[3:] or ['25,12']

scene = bpy.context.scene
scene.render.engine = 'BLENDER_EEVEE'
scene.render.resolution_x, scene.render.resolution_y = 900, 1100
scene.render.film_transparent = False
world = scene.world or bpy.data.worlds.new('W')
scene.world = world
world.use_nodes = True
bg = world.node_tree.nodes.get('Background')
bg.inputs['Color'].default_value = (0.55, 0.6, 0.62, 1)
bg.inputs['Strength'].default_value = 0.9

if 'PREVIEW_Key' not in bpy.data.objects:
    for name, rot, energy in (('PREVIEW_Key', (math.radians(50), 0, math.radians(30)), 3.5),
                              ('PREVIEW_Fill', (math.radians(60), 0, math.radians(-120)), 1.2)):
        ld = bpy.data.lights.new(name, 'SUN')
        ld.energy = energy
        lo = bpy.data.objects.new(name, ld)
        lo.rotation_euler = rot
        scene.collection.objects.link(lo)

import os
if os.environ.get('INTERIOR'):
    scene.render.resolution_x, scene.render.resolution_y = 1400, 900
    for i, (x, y) in enumerate([(-1.5, -1.0), (1.5, -1.0), (-1.5, 1.4), (1.5, 1.4), (0, 0.25)]):
        ld = bpy.data.lights.new(f'PREVIEW_Area{i}', 'AREA')
        ld.energy = 260
        ld.size = 0.6
        lo = bpy.data.objects.new(f'PREVIEW_Area{i}', ld)
        lo.location = (x, y, 2.5)
        scene.collection.objects.link(lo)
    bg.inputs['Strength'].default_value = 0.4
cam_d = bpy.data.cameras.new('PREVIEW_Cam')
cam_d.lens = float(os.environ.get('LENS', 50))
cam = bpy.data.objects.new('PREVIEW_Cam', cam_d)
scene.collection.objects.link(cam)
scene.camera = cam

for i, v in enumerate(views):
    az, el = [math.radians(float(x)) for x in v.split(',')]
    pos = target + Vector((math.sin(az) * math.cos(el), math.cos(az) * math.cos(el), math.sin(el))) * dist
    cam.location = pos
    cam.rotation_euler = (target - pos).to_track_quat('-Z', 'Y').to_euler()
    scene.render.filepath = f'{out}_{i}.png'
    bpy.ops.render.render(write_still=True)
print('RENDERED', len(views))
