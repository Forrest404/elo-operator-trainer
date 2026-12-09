"""Draws the robot from the CAD: public/assets/robot.glb.

Run after `node tools/cad/build_visual.mjs` (which picks out the CAD triangles that can be seen):

    /Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup --python blender/build_robot_cad.py

Each link becomes one mesh, simplified to its share of TRIANGLES below, with the CAD's colours as
vertex colours on one shared material. The links hang from empties named after the joints of
src/robot/elo/description.json, so the trainer can pose them:

    ROBOT_Root            the base, on the floor under its centre
    JNT_<joint>           on each joint, holding VIS_<link> (the link that joint moves)
    TCP_L, TCP_R          between the finger pads, under the last arm link
    EYE_Cam               the operator's camera, under the head

Nothing is saved but the .glb (no .blend: Blender writes the home folder's path into those).
Blender is Z-up with the robot facing +Y; the exporter turns that into the trainer's Y-up, -Z ahead.
"""
import bpy
import bmesh
import json
import math
import os
import sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
CAD_DIR = os.environ.get('ELO_CAD_DIR') or os.path.join(os.path.expanduser('~'), 'Documents', 'elo-cad-extract')
OUT = os.path.join(REPO, 'public', 'assets', 'robot.glb')

# Triangles for each link (left and right arm alike). The arms and hands are what the operator
# looks at; the base and wheels are mostly out of view. 150 000 in all is the limit.
TRIANGLES = {
    'base': 9000, 'wheel_front': 4000, 'wheel_right': 4000, 'wheel_left': 4000,
    'lift1': 800, 'lift2': 3000, 'torso': 26000, 'neck': 5000, 'head': 3000,
    'link1': 6500, 'link2': 5500, 'link3': 6000, 'link4': 5500, 'link5': 4500, 'link6': 4500, 'link7': 6500,
    'cam': 700, 'rod_u': 500, 'rod_l': 500, 'outer_u': 400, 'outer_l': 400, 'pad_u': 1000, 'pad_l': 1000,
}
LIMIT = 150000
WELD = 2e-5               # corners of one colour closer than this are one corner (m)
SHARP = math.radians(40)  # edges bent more than this stay crisp


def budget(link):
    key = link[2:] if link[:2] in ('L_', 'R_') else link
    return TRIANGLES[key]


def to_blender(p):
    """Trainer (x right, y up, -z ahead) to Blender (x right, y ahead, z up)."""
    return (p[0], -p[2], p[1])


def linear(c):
    c = c / 255.0
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def simplified(name, co, tris, which, starts, want):
    """
    Collapses one link's triangles to about `want`, all its colours together, so the triangles go
    where the shape needs them (a big round shell keeps more than a screw head). `which` is the
    colour of each triangle; `starts` is where each colour's corners begin in `co`.
    Returns corners, triangles and the colour of each triangle.
    """
    me = bpy.data.meshes.new(name)
    me.from_pydata(co.tolist(), [], tris.tolist())
    me.attributes.new('colour', 'INT', 'FACE').data.foreach_set('value', which)
    # the CAD draws each face of a body on its own: join them up, one colour at a time
    bm = bmesh.new()
    bm.from_mesh(me)
    bm.verts.ensure_lookup_table()
    runs = [bm.verts[a:b] for a, b in zip(starts, starts[1:] + [len(bm.verts)])]
    for run in runs:
        bmesh.ops.remove_doubles(bm, verts=run, dist=WELD)
    bm.to_mesh(me)
    bm.free()
    if len(me.polygons) > want:
        ob = bpy.data.objects.new(name, me)
        bpy.context.scene.collection.objects.link(ob)
        mod = ob.modifiers.new('simplify', 'DECIMATE')
        mod.decimate_type = 'COLLAPSE'
        mod.ratio = want / len(me.polygons)
        mod.use_collapse_triangulate = True
        done = bpy.data.meshes.new_from_object(ob.evaluated_get(bpy.context.evaluated_depsgraph_get()))
        bpy.data.objects.remove(ob)
        bpy.data.meshes.remove(me)
        me = done
    me.calc_loop_triangles()
    n = len(me.loop_triangles)
    v = np.empty(len(me.vertices) * 3, dtype=np.float32)
    me.vertices.foreach_get('co', v)
    t = np.empty(n * 3, dtype=np.int32)
    me.loop_triangles.foreach_get('vertices', t)
    face = np.empty(n, dtype=np.int32)
    me.loop_triangles.foreach_get('polygon_index', face)
    of = np.empty(len(me.polygons), dtype=np.int32)
    me.attributes['colour'].data.foreach_get('value', of)
    bpy.data.meshes.remove(me)
    return v.reshape(-1, 3), t.reshape(-1, 3), of[face]


def main():
    with open(os.path.join(REPO, 'src', 'robot', 'elo', 'description.json')) as f:
        description = json.load(f)
    with open(os.path.join(CAD_DIR, 'visual', 'visual.json')) as f:
        visual = json.load(f)
    blob = np.fromfile(os.path.join(CAD_DIR, 'visual', 'visual.bin'), dtype=np.uint8)

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene

    material = bpy.data.materials.new('ELO')
    if not material.node_tree:
        material.use_nodes = True
    material.use_backface_culling = True
    nodes = material.node_tree.nodes
    bsdf = nodes.get('Principled BSDF')
    bsdf.inputs['Roughness'].default_value = 0.55
    bsdf.inputs['Metallic'].default_value = 0.0
    paint = nodes.new('ShaderNodeVertexColor')
    paint.layer_name = 'Col'
    material.node_tree.links.new(paint.outputs['Color'], bsdf.inputs['Base Color'])

    def empty(name, at, parent):
        ob = bpy.data.objects.new(name, None)
        ob.empty_display_size = 0.02
        ob.location = at
        ob.parent = parent
        scene.collection.objects.link(ob)
        return ob

    # where each link's frame sits in the robot at the zero pose, and the empty that carries it
    origin = {description['links'][0]['name']: (0.0, 0.0, 0.0)}
    for j in description['joints']:
        origin[j['child']] = tuple(j['pos'])
    holder = {description['links'][0]['name']: empty('ROBOT_Root', (0, 0, 0), None)}
    for j in description['joints']:  # parents come before children in the description
        rel = [a - b for a, b in zip(j['pos'], origin[j['parent']])]
        holder[j['child']] = empty('JNT_' + j['name'], to_blender(rel), holder[j['parent']])

    total = 0
    for link in visual['links']:
        name = link['name']
        cos, tris, which, starts, palette = [], [], [], [], []
        at = 0
        for n, g in enumerate(link['groups']):
            p = blob[g['positions']['offset']:g['positions']['offset'] + 4 * g['positions']['count']].view(np.float32).reshape(-1, 3)
            i = blob[g['indices']['offset']:g['indices']['offset'] + 4 * g['indices']['count']].view(np.uint32).reshape(-1, 3)
            cos.append(np.stack([p[:, 0], -p[:, 2], p[:, 1]], axis=1))
            tris.append(i.astype(np.int64) + at)
            which.append(np.full(len(i), n, dtype=np.int32))
            starts.append(at)
            palette.append([linear(c) for c in g['rgb']] + [1.0])
            at += len(p)
        have = sum(len(t) for t in tris)
        co, tri, of = simplified(name, np.concatenate(cos), np.concatenate(tris), np.concatenate(which), starts, budget(name))
        # a loose surface is drawn from both sides
        loose = np.isin(of, [n for n, g in enumerate(link['groups']) if g['twoSided']])
        tri = np.concatenate([tri, tri[loose][:, ::-1]])
        of = np.concatenate([of, of[loose]])

        me = bpy.data.meshes.new('VIS_' + name)
        me.from_pydata(co.tolist(), [], tri.tolist())
        # the clean-up may drop a few flattened triangles: the colour of each goes through it with them
        me.attributes.new('colour', 'INT', 'FACE').data.foreach_set('value', of)
        me.validate()
        of = np.empty(len(me.polygons), dtype=np.int32)
        me.attributes['colour'].data.foreach_get('value', of)
        me.attributes.remove(me.attributes['colour'])
        corners = np.repeat(np.array(palette, dtype=np.float32)[of], 3, axis=0)
        attr = me.color_attributes.new(name='Col', type='FLOAT_COLOR', domain='CORNER')
        attr.data.foreach_set('color', corners.ravel())
        me.color_attributes.active_color = attr
        me.color_attributes.render_color_index = 0
        me.shade_smooth()
        me.set_sharp_from_angle(angle=SHARP)
        me.materials.append(material)
        ob = bpy.data.objects.new('VIS_' + name, me)
        ob.parent = holder[name]
        scene.collection.objects.link(ob)
        total += len(me.polygons)
        print('%-12s %7d -> %6d triangles' % (name, have, len(me.polygons)))

    for side, arm in description['arms'].items():
        rel = [a - b for a, b in zip(arm['tcp'], origin[arm['hand']])]
        empty('TCP_' + side, to_blender(rel), holder[arm['hand']])
    eye = description['eye']
    rel = [a - b for a, b in zip(eye['pos'], origin[eye['link']])]
    empty('EYE_Cam', to_blender(rel), holder[eye['link']])

    print('%d triangles in all' % total)
    if total > LIMIT:
        print('over the limit of %d: lower TRIANGLES' % LIMIT)
        sys.exit(1)

    wanted = dict(
        filepath=OUT, export_format='GLB', use_selection=False, export_apply=True, export_yup=True,
        export_materials='EXPORT', export_vertex_color='MATERIAL', export_normals=True,
        export_texcoords=False, export_cameras=False, export_lights=False, export_extras=False,
        export_animations=False, export_skins=False, export_morph=False,
    )
    known = bpy.ops.export_scene.gltf.get_rna_type().properties.keys()
    for k in [k for k in wanted if k not in known]:
        print('this Blender has no export setting "%s": left out' % k)
        del wanted[k]
    bpy.ops.export_scene.gltf(**wanted)
    print('wrote public/assets/robot.glb, %.1f MB' % (os.path.getsize(OUT) / 1e6))


main()
