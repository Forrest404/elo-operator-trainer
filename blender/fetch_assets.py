"""Download the CC0 Poly Haven assets the kitchen build uses into blender/assets/polyhaven/.

Run with any Python 3:  python3 blender/fetch_assets.py
Files already present are skipped. Everything here is CC0 (https://polyhaven.com/license).
"""
import json, os, sys, urllib.request

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'assets', 'polyhaven')
API = 'https://api.polyhaven.com/files/'
UA = {'User-Agent': 'elo-trainer-kitchen-build'}

# texture sets: (asset, resolution) -> colour, normal (OpenGL), roughness
TEXTURES = [
    ('laminate_floor_02', '2k'),   # floor
    ('oak_veneer_01', '2k'),       # island, table, shelves
    ('long_white_tiles', '2k'),    # splashback
    ('terry_cloth', '1k'),         # tea towels
]
MAPS = {'Diffuse': 'diff', 'nor_gl': 'nor', 'Rough': 'rough'}
HDRI = ('greenwich_park_02', '4k')  # the view out of the window
MODELS = [  # glTF at 1k textures
    'potted_plant_02', 'potted_plant_04', 'wooden_bowl_01', 'wooden_cutting_board', 'food_apple_01',
    'food_lime_01', 'food_pears_asian_01', 'modern_ceiling_lamp_01', 'wine_bottles_01',
    'dining_chair_02', 'wicker_basket_01', 'metal_jug', 'pot_enamel_01', 'all_purpose_cleaner',
]


def get(url, path):
    if os.path.exists(path):
        return 0
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=120) as r, open(path + '.part', 'wb') as f:
        f.write(r.read())
    os.replace(path + '.part', path)
    return os.path.getsize(path)


def files(asset):
    with urllib.request.urlopen(urllib.request.Request(API + asset, headers=UA), timeout=60) as r:
        return json.load(r)


def main():
    total = 0
    for asset, res in TEXTURES:
        f = files(asset)
        for key, short in MAPS.items():
            total += get(f[key][res]['jpg']['url'], os.path.join(ROOT, 'textures', asset, f'{short}.jpg'))
    asset, res = HDRI
    total += get(files(asset)['hdri'][res]['hdr']['url'], os.path.join(ROOT, 'hdri', f'{asset}.hdr'))
    for asset in MODELS:
        g = files(asset)['gltf']['1k']['gltf']
        d = os.path.join(ROOT, 'models', asset)
        total += get(g['url'], os.path.join(d, os.path.basename(g['url'])))
        for rel, inc in g.get('include', {}).items():
            total += get(inc['url'], os.path.join(d, rel))
    print(f'downloaded {total / 1e6:.1f} MB into {ROOT}')


if __name__ == '__main__':
    sys.exit(main())
