"""Procedural image textures generated with numpy, packed into the .blend so the glTF
exporter embeds them as PNGs. Values are sRGB 0..1."""
import bpy
import numpy as np

rng = np.random.default_rng(7)


def _image(name, arr):
    h, w, _ = arr.shape
    img = bpy.data.images.new(name, w, h, alpha=False)
    img.colorspace_settings.name = 'sRGB'
    rgba = np.concatenate([np.clip(arr, 0, 1), np.ones((h, w, 1))], axis=2).astype(np.float32)
    img.pixels.foreach_set(rgba.ravel())
    img.pack()
    return img


def _noise(h, w, scale, octaves=4, seed=0):
    """Smooth value noise via upsampled random grids (tileable)."""
    r = np.random.default_rng(seed)
    out = np.zeros((h, w))
    amp, tot = 1.0, 0.0
    for o in range(octaves):
        n = max(2, int(scale * 2 ** o))
        g = r.random((n, n))
        g = np.pad(g, ((0, 1), (0, 1)), mode='wrap')
        ys = np.linspace(0, n, h, endpoint=False)
        xs = np.linspace(0, n, w, endpoint=False)
        y0, x0 = ys.astype(int), xs.astype(int)
        fy, fx = (ys - y0)[:, None], (xs - x0)[None, :]
        fy, fx = fy * fy * (3 - 2 * fy), fx * fx * (3 - 2 * fx)
        a = g[y0][:, x0]
        b = g[y0][:, x0 + 1]
        c = g[y0 + 1][:, x0]
        d = g[y0 + 1][:, x0 + 1]
        out += amp * (a * (1 - fx) * (1 - fy) + b * fx * (1 - fy) + c * (1 - fx) * fy + d * fx * fy)
        tot += amp
        amp *= 0.5
    return out / tot


def oak_planks(size=1024, tile_m=2.0, plank_w=0.19, plank_l=1.2):
    """Light oak floor boards. Texture covers tile_m x tile_m metres."""
    v, u = np.mgrid[0:size, 0:size] / size * tile_m
    row = np.floor(v / plank_w).astype(int)
    nrows = int(np.ceil(tile_m / plank_w)) + 1
    offs = rng.random(nrows) * plank_l
    col = np.floor((u + offs[row]) / plank_l).astype(int)
    pid = row * 31 + col * 7
    tint = (np.sin(pid * 12.9898) * 43758.5453) % 1.0
    base = np.array([0.80, 0.63, 0.43])
    shade = 0.88 + 0.2 * tint[..., None]
    n = _noise(size, size, 6, seed=1)
    grain = 0.5 + 0.5 * np.sin((v * 140 + n * 9 + tint * 20) * 1.0)
    fine = _noise(size, size, 64, octaves=2, seed=2)
    col_rgb = base * shade * (0.9 + 0.08 * grain[..., None] + 0.06 * fine[..., None])
    # board seams
    fv = (v % plank_w) / plank_w
    fu = ((u + offs[row]) % plank_l) / plank_l
    seam = (fv < 0.012) | (fu < 0.004)
    col_rgb[seam] *= 0.55
    return _image('TX_OakPlanks', col_rgb)


def quartz(size=512):
    n = _noise(size, size, 3, seed=3)
    vein = np.exp(-((np.sin((np.mgrid[0:size, 0:size][1] / size * 6 + n * 4) * 3.0)) ** 2) * 40)
    speck = rng.random((size, size)) > 0.985
    c = np.ones((size, size, 3)) * 0.93
    c -= vein[..., None] * 0.10
    c -= _noise(size, size, 16, seed=4)[..., None] * 0.04
    c[speck] *= 0.75
    c[..., 2] += 0.01
    return _image('TX_Quartz', c)


def subway_tiles(size=512, tile_m=0.6, tw=0.15, th=0.075, grout=0.003):
    v, u = np.mgrid[0:size, 0:size] / size * tile_m
    row = np.floor(v / th).astype(int)
    uu = u + (row % 2) * tw / 2
    g = ((v % th) < grout) | ((uu % tw) < grout)
    c = np.ones((size, size, 3)) * np.array([0.95, 0.95, 0.93])
    c *= 0.97 + 0.03 * _noise(size, size, 8, seed=5)[..., None]
    c[g] = np.array([0.72, 0.72, 0.70])
    return _image('TX_Subway', c)


def kraft(size=256):
    n = _noise(size, size, 20, seed=6)
    c = np.array([0.66, 0.50, 0.33]) * (0.9 + 0.15 * n[..., None])
    return _image('TX_Kraft', c)


def textured(mat_, img):
    nt = mat_.node_tree
    tex = nt.nodes.new('ShaderNodeTexImage')
    tex.image = img
    nt.links.new(tex.outputs['Color'], nt.nodes['Principled BSDF'].inputs['Base Color'])
    return mat_
