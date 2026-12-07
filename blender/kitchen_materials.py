"""Physically based materials for the kitchen, from the CC0 Poly Haven scans in blender/assets/polyhaven
(fetch them first: python3 blender/fetch_assets.py).

Each scanned material uses its colour, normal and roughness maps. Images are resized for the Quest
and packed into the .blend, so the glTF export embeds them. A material only uses nodes the glTF
exporter understands (image -> Principled BSDF, normal map node).
"""
import bpy, os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PH = os.path.join(HERE, 'assets', 'polyhaven')
_cache = {}


def _load(asset, kind, size, colour, tint=None, gain=1.0):
    key = (asset, kind, size, tint, gain)
    if key in _cache:
        return _cache[key]
    path = os.path.join(PH, 'textures', asset, f'{kind}.jpg')
    if not os.path.exists(path):
        raise FileNotFoundError(f'{path} missing: run python3 blender/fetch_assets.py')
    src = bpy.data.images.load(path)
    src.colorspace_settings.name = 'sRGB' if colour else 'Non-Color'
    if src.size[0] != size:
        src.scale(size, size)
    if tint is not None or gain != 1.0:
        px = np.empty(size * size * 4, np.float32)
        src.pixels.foreach_get(px)
        px = px.reshape(-1, 4)
        px[:, :3] *= gain
        if tint is not None:
            px[:, :3] *= np.array(tint, np.float32)
        np.clip(px, 0, 1, out=px)
        src.pixels.foreach_set(px.ravel())
    src.name = f'TX_{asset}_{kind}_{size}'
    src.pack()
    _cache[key] = src
    return src


def scanned(name, asset, size=1024, tint=None, gain=1.0, rough_scale=1.0, normal=1.0, metal=0.0, coat=0.0):
    """A material from a Poly Haven texture set. `tint`/`gain` recolour the colour map (sRGB multipliers)."""
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    b = nt.nodes['Principled BSDF']
    diff = nt.nodes.new('ShaderNodeTexImage')
    diff.image = _load(asset, 'diff', size, True, tint, gain)
    nt.links.new(diff.outputs['Color'], b.inputs['Base Color'])
    rough = nt.nodes.new('ShaderNodeTexImage')
    rough.image = _load(asset, 'rough', min(size, 1024), False)
    if rough_scale == 1.0:
        nt.links.new(rough.outputs['Color'], b.inputs['Roughness'])
    else:  # scale roughness in the image itself so the exporter keeps a plain texture
        px = np.empty(len(rough.image.pixels), np.float32)
        rough.image.pixels.foreach_get(px)
        px = px.reshape(-1, 4)
        px[:, :3] = np.clip(px[:, :3] * rough_scale, 0.02, 1)
        img = rough.image.copy()
        img.name = f'{rough.image.name}_x{rough_scale}'
        img.pixels.foreach_set(px.ravel())
        img.pack()
        rough.image = img
        nt.links.new(rough.outputs['Color'], b.inputs['Roughness'])
    nrm = nt.nodes.new('ShaderNodeTexImage')
    nrm.image = _load(asset, 'nor', min(size, 1024), False)
    nm = nt.nodes.new('ShaderNodeNormalMap')
    nm.inputs['Strength'].default_value = normal
    nt.links.new(nrm.outputs['Color'], nm.inputs['Color'])
    nt.links.new(nm.outputs['Normal'], b.inputs['Normal'])
    b.inputs['Metallic'].default_value = metal
    if coat and 'Coat Weight' in b.inputs:
        b.inputs['Coat Weight'].default_value = coat
    m.diffuse_color = (*np.array(diff.image.pixels[:3]), 1.0)
    return m


def plain(name, color, rough=0.5, metal=0.0, alpha=1.0, transmission=0.0, ior=1.45, coat=0.0, emit=None, emit_strength=0.0):
    """A uniform material (paints, plastics, metals, glass)."""
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value = (*color, 1.0)
    b.inputs['Roughness'].default_value = rough
    b.inputs['Metallic'].default_value = metal
    b.inputs['IOR'].default_value = ior
    if transmission:
        b.inputs['Transmission Weight'].default_value = transmission
    if coat:
        b.inputs['Coat Weight'].default_value = coat
    if emit is not None:
        b.inputs['Emission Color'].default_value = (*emit, 1.0)
        b.inputs['Emission Strength'].default_value = emit_strength
    if alpha < 1.0:
        b.inputs['Alpha'].default_value = alpha
        m.surface_render_method = 'BLENDED'
    m.diffuse_color = (*color, 1.0)
    return m


def image_material(name, img, rough=0.6, emit_strength=0.0):
    """A material showing one image (labels, the window view)."""
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    b = nt.nodes['Principled BSDF']
    t = nt.nodes.new('ShaderNodeTexImage')
    t.image = img
    nt.links.new(t.outputs['Color'], b.inputs['Base Color'])
    b.inputs['Roughness'].default_value = rough
    if emit_strength:
        nt.links.new(t.outputs['Color'], b.inputs['Emission Color'])
        b.inputs['Emission Strength'].default_value = emit_strength
    return m
