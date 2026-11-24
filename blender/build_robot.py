"""Builds the ELO robot (modelled from reference video frames) and exports public/assets/robot.glb.

Run headless:  Blender -b --factory-startup --python blender/build_robot.py
Robot faces +Y in Blender. At rest every joint angle is zero: arms hang straight down,
grippers closed, shaft at its lowest point.
All dimensions are metres. Joint values used by the sim live in src/config.ts and must match.
"""
import bpy, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import importlib, common
importlib.reload(common)
from common import *

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_GLB = os.path.join(ROOT, 'public', 'assets', 'robot.glb')
OUT_BLEND = os.path.join(ROOT, 'blender', 'robot.blend')
D = math.radians

reset_scene()
C = collection('ELO_Robot')

# ---- materials (colours picked from the reference frames) ----
ORANGE = mat('Orange_PLA', srgb('#F0561C'), rough=0.42, coat=0.1)
WHITE = mat('White_PLA', srgb('#F1F1EC'), rough=0.48, coat=0.1)
COLUMN = mat('Column_White', srgb('#E2E2DE'), rough=0.38)
DARK = mat('Servo_Dark', srgb('#2B2B2B'), rough=0.55)
RUBBER = mat('Rubber_Black', srgb('#141414'), rough=0.85)
FAB_OR = mat('Grip_Fabric_Orange', srgb('#FF4A10'), rough=0.95)
FAB_BK = mat('Grip_Fabric_Black', srgb('#1B1B1D'), rough=0.95)
LENS = mat('Lens_Glass', srgb('#060608'), rough=0.08, metal=0.2)
RIM = mat('Lens_Rim', srgb('#55575C'), rough=0.3, metal=0.8)
CABLE_W = mat('Cable_White', srgb('#F4F4F4'), rough=0.6)

# ---- key dimensions ----
BASE_TOP = 0.17
LOWER_COL_TOP = 0.56
HIP = 0.80             # hip pivot height with the shaft fully down
SH_Z = HIP + 0.235     # shoulder height
SH_PITCH_X = 0.198
SH_ABD_X = 0.272
L_UPPER = 0.26         # shoulder -> elbow
L_FORE = 0.23          # elbow -> wrist centre
NECK_Z = HIP + 0.327
DRUM_Z = HIP + 0.494
DRUM_R = 0.095

root = empty('ROBOT_Root', (0, 0, 0), C, size=0.2)

# ---------------- mobile base ----------------
base_parts = [
    cyl('Base_Skirt', 0.262, 0.07, (0, 0, 0.065), WHITE, C, verts=64, bevel=0.008),
    cyl('Base_Shell', 0.278, 0.085, (0, 0, 0.1275), ORANGE, C, verts=72, bevel=0.042, segments=8),
    cyl('Base_Underplate', 0.24, 0.012, (0, 0, 0.034), DARK, C, verts=48),
    box('Base_ColumnSocket', (0.095, 0.095, 0.006), (0, 0, BASE_TOP + 0.002), DARK, C, bevel=0.003),
    box('Column_Lower', (0.07, 0.07, LOWER_COL_TOP - BASE_TOP), (0, 0, (LOWER_COL_TOP + BASE_TOP) / 2), COLUMN, C, bevel=0.004),
    box('Column_Collar', (0.078, 0.078, 0.035), (0, 0, LOWER_COL_TOP - 0.0175), COLUMN, C, bevel=0.004),
]
for i, (x, y) in enumerate([(0.15, 0.15), (-0.15, 0.15), (0.15, -0.15), (-0.15, -0.15)]):
    w = cyl(f'Wheel_{i}', 0.045, 0.032, (x, y, 0.045), RUBBER, C, axis='X', verts=32, bevel=0.006)
    hub = cyl(f'WheelHub_{i}', 0.022, 0.034, (x, y, 0.045), DARK, C, axis='X', verts=24)
    parent(hub, w)
    wj = empty(f'JNT_Wheel_{i}', (x, y, 0.045), C)
    parent(w, wj)
    base_parts.append(wj)
# white cable loop on the base top (as in the photos)
cable = to_mesh(curve_tube('Base_CableLoop', [(0.02, 0.03, 0.26), (0.0, 0.05, BASE_TOP + 0.01), (-0.09, 0.09, BASE_TOP + 0.008),
                                              (-0.11, 0.17, BASE_TOP + 0.008), (-0.04, 0.2, BASE_TOP + 0.008),
                                              (0.01, 0.14, BASE_TOP + 0.01)], 0.0055, CABLE_W, C))
base_parts.append(cable)
for p in base_parts:
    parent(p, root)

# ---------------- telescoping shaft ----------------
j_shaft = parent(empty('JNT_Shaft', (0, 0, LOWER_COL_TOP), C, size=0.08), root)
for p in [
    box('Column_Upper', (0.056, 0.056, 0.53), (0, 0, HIP - 0.09 - 0.265), COLUMN, C, bevel=0.003),
    box('Column_Clip', (0.062, 0.062, 0.018), (0, 0, HIP - 0.2), COLUMN, C, bevel=0.003),
    box('Hip_MountPlate', (0.10, 0.10, 0.014), (0, 0, HIP - 0.092), DARK, C, bevel=0.002),
]:
    parent(p, j_shaft)

# ---------------- hip + torso ----------------
j_hip = parent(empty('JNT_Hip', (0, 0, HIP), C, size=0.08), j_shaft)
torso_parts = [
    sphere('Hip_Ball', 0.104, (0, 0, HIP), ORANGE, C),
    cyl('Hip_Seam', 0.1055, 0.004, (0, 0, HIP), DARK, C, axis='X', verts=48),
    box('Torso_Shell', (0.32, 0.21, 0.245), (0, 0, HIP + 0.205), WHITE, C, bevel=0.06, segments=8),
    box('Torso_BottomPlate', (0.16, 0.12, 0.02), (0, 0, HIP + 0.085), DARK, C, bevel=0.005),
]
# logo
txt_cu = bpy.data.curves.new('ELO_Logo', 'FONT')
txt_cu.body = 'ELO'
txt_cu.size = 0.058
txt_cu.extrude = 0.0008
txt_cu.align_x = 'CENTER'
txt = bpy.data.objects.new('ELO_Logo', txt_cu)
C.objects.link(txt)
txt.data.materials.append(ORANGE)
txt.location = (-0.03, 0.1053, HIP + 0.15)
txt.rotation_euler = (D(90), 0, D(180))
torso_parts.append(to_mesh(txt))
for p in torso_parts:
    parent(p, j_hip)

# ---------------- head ----------------
j_pan = parent(empty('JNT_HeadPan', (0, 0, NECK_Z), C, size=0.05), j_hip)
yoke = [
    cyl('Neck', 0.024, 0.05, (0, 0, NECK_Z + 0.022), ORANGE, C, verts=32, bevel=0.004),
    box('Yoke_Bar', (0.25, 0.085, 0.026), (0, 0, NECK_Z + 0.055), ORANGE, C, bevel=0.012, segments=4),
]
DRUM_HALF = 0.088
for s in (1, -1):
    n = 'R' if s > 0 else 'L'
    sx = s * (DRUM_HALF + 0.018)
    yoke += [
        # side plate: a thick disc covering the drum end, joined to the bar below and the ear above
        cyl(f'Yoke_Plate_{n}', DRUM_R + 0.004, 0.03, (sx, 0, DRUM_Z), ORANGE, C, axis='X', verts=64, bevel=0.01, segments=4),
        box(f'Yoke_Arm_{n}', (0.03, 0.085, DRUM_Z - NECK_Z - 0.05), (sx, 0, (DRUM_Z + NECK_Z + 0.05) / 2), ORANGE, C,
            bevel=0.012, segments=4),
        box(f'Ear_{n}', (0.03, 0.085, 0.2), (sx + s * 0.014, 0, DRUM_Z + 0.09), ORANGE, C,
            bevel=0.04, segments=10, rot=(0, D(9 * s), 0)),
        cyl(f'Yoke_Screw_{n}', 0.006, 0.032, (sx, 0.05, DRUM_Z + 0.03), DARK, C, axis='X', verts=12),
    ]
for p in yoke:
    parent(p, j_pan)
j_tilt = parent(empty('JNT_HeadTilt', (0, 0, DRUM_Z), C, size=0.05), j_pan)
drum = [
    cyl('Head_Drum', DRUM_R, 2 * DRUM_HALF - 0.02, (0, 0, DRUM_Z), WHITE, C, axis='X', verts=72, bevel=0.003),
    cyl('Head_Rim_R', DRUM_R + 0.002, 0.012, (DRUM_HALF - 0.006, 0, DRUM_Z), ORANGE, C, axis='X', verts=72, bevel=0.003),
    cyl('Head_Rim_L', DRUM_R + 0.002, 0.012, (-DRUM_HALF + 0.006, 0, DRUM_Z), ORANGE, C, axis='X', verts=72, bevel=0.003),
]
eye_a = D(22)  # eyes sit below the drum's equator
ey, ez = DRUM_R * math.cos(eye_a), DRUM_Z - DRUM_R * math.sin(eye_a)
for s, n in ((1, 'R'), (-1, 'L')):
    drum.append(cyl(f'Eye_Rim_{n}', 0.018, 0.008, (s * 0.038, ey - 0.001, ez), RIM, C, verts=32))
    drum[-1].rotation_euler = (D(-90 - 22 + 180), 0, 0)
    drum.append(cyl(f'Eye_Lens_{n}', 0.0135, 0.010, (s * 0.038, ey + 0.001, ez), LENS, C, verts=32))
    drum[-1].rotation_euler = (D(-90 - 22 + 180), 0, 0)
for p in drum:
    parent(p, j_tilt)
parent(empty('EYE_Cam', (0, ey + 0.004, ez), C, size=0.03), j_tilt)


# ---------------- arms ----------------
def build_arm(side):
    s = 1 if side == 'R' else -1
    jp = parent(empty(f'JNT_ShoulderPitch_{side}', (s * SH_PITCH_X, 0, SH_Z), C, size=0.05), j_hip)
    for p in [
        cyl(f'Shoulder_Disc_{side}', 0.098, 0.078, (s * SH_PITCH_X, 0, SH_Z), ORANGE, C, axis='X', verts=64, bevel=0.012, segments=4),
        cyl(f'Shoulder_DiscInner_{side}', 0.07, 0.08, (s * SH_PITCH_X, 0, SH_Z), ORANGE, C, axis='X', verts=48, bevel=0.004),
    ]:
        parent(p, jp)
    ja = parent(empty(f'JNT_ShoulderAbd_{side}', (s * SH_ABD_X, 0, SH_Z), C, size=0.05), jp)
    ez = SH_Z - L_UPPER
    for p in [
        sphere(f'Shoulder_Cap_{side}', 0.062, (s * SH_ABD_X, 0, SH_Z), ORANGE, C, scale=(0.8, 1, 1)),
        cyl(f'UpperArm_{side}', 0.05, 0.16, (s * SH_ABD_X, 0, SH_Z - 0.10), WHITE, C, verts=48, bevel=0.01),
        cyl(f'UpperArm_ElbowHousing_{side}', 0.051, 0.085, (s * SH_ABD_X, 0, ez + 0.035), ORANGE, C, verts=48, bevel=0.01),
        cyl(f'Elbow_Knuckle_{side}', 0.052, 0.1, (s * SH_ABD_X, 0, ez), ORANGE, C, axis='X', verts=48, bevel=0.01),
    ]:
        parent(p, ja)
    je = parent(empty(f'JNT_Elbow_{side}', (s * SH_ABD_X, 0, ez), C, size=0.05), ja)
    wz = ez - L_FORE
    for p in [
        cyl(f'Forearm_{side}', 0.045, 0.17, (s * SH_ABD_X, 0, ez - 0.105), WHITE, C, verts=48, bevel=0.008, r2=0.036),
        cyl(f'Forearm_Cap_{side}', 0.047, 0.05, (s * SH_ABD_X, 0, ez - 0.01), WHITE, C, axis='X', verts=40, bevel=0.01),
    ]:
        parent(p, je)
    x = s * SH_ABD_X
    jr = parent(empty(f'JNT_WristRoll_{side}', (x, 0, wz), C, size=0.04), je)
    for p in [
        cyl(f'WristRoll_Servo_{side}', 0.026, 0.03, (x, 0, wz + 0.03), DARK, C, verts=32, bevel=0.003),
        box(f'Wrist_BracketA_{side}', (0.006, 0.05, 0.05), (x + 0.03, 0, wz + 0.005), WHITE, C, bevel=0.002),
        box(f'Wrist_BracketB_{side}', (0.006, 0.05, 0.05), (x - 0.03, 0, wz + 0.005), WHITE, C, bevel=0.002),
        box(f'Wrist_BracketTop_{side}', (0.066, 0.05, 0.008), (x, 0, wz + 0.016), WHITE, C, bevel=0.002),
    ]:
        parent(p, jr)
    jpi = parent(empty(f'JNT_WristPitch_{side}', (x, 0, wz), C, size=0.04), jr)
    for p in [
        box(f'WristPitch_Servo_{side}', (0.048, 0.024, 0.04), (x, 0, wz - 0.008), DARK, C, bevel=0.003),
        cyl(f'WristPitch_Horn_{side}', 0.012, 0.056, (x, 0, wz), WHITE, C, axis='X', verts=24),
    ]:
        parent(p, jpi)
    jy = parent(empty(f'JNT_WristYaw_{side}', (x, 0, wz), C, size=0.04), jpi)
    palm_z = wz - 0.06
    for p in [
        box(f'Palm_{side}', (0.058, 0.056, 0.064), (x, 0, palm_z), WHITE, C, bevel=0.004),
        box(f'Palm_Servo_{side}', (0.042, 0.022, 0.03), (x, -0.032, palm_z + 0.01), DARK, C, bevel=0.003),
        box(f'Cam_Mount_{side}', (0.012, 0.03, 0.05), (x, 0.035, palm_z + 0.005), WHITE, C, bevel=0.002),
        box(f'Cam_Body_{side}', (0.048, 0.04, 0.056), (x, 0.062, palm_z + 0.005), WHITE, C, bevel=0.004),
        box(f'Cam_Lens_{side}', (0.03, 0.004, 0.03), (x, 0.0835, palm_z + 0.005), LENS, C, bevel=0.002),
        box(f'Palm_Hinge_{side}', (0.04, 0.05, 0.012), (x, 0, palm_z - 0.035), WHITE, C, bevel=0.003),
    ]:
        parent(p, jy)
    tip_z = palm_z - 0.04
    for f, fs in (('A', 1), ('B', -1)):
        jf = parent(empty(f'JNT_Finger{f}_{side}', (x, fs * 0.012, tip_z), C, size=0.02), jy)
        fy = fs * 0.012
        for p in [
            box(f'Finger{f}_Fabric_{side}', (0.042, 0.026, 0.085), (x, fy + fs * 0.013, tip_z - 0.042), FAB_OR, C, bevel=0.011, segments=4),
            box(f'Finger{f}_Pad_{side}', (0.044, 0.008, 0.09), (x, fy + fs * 0.002, tip_z - 0.047), FAB_BK, C, bevel=0.003),
            box(f'Finger{f}_Tip_{side}', (0.044, 0.03, 0.03), (x, fy + fs * 0.013, tip_z - 0.088), FAB_BK, C, bevel=0.013, segments=4),
            box(f'Finger{f}_Base_{side}', (0.03, 0.016, 0.014), (x, fy + fs * 0.012, tip_z + 0.004), WHITE, C, bevel=0.002),
        ]:
            parent(p, jf)
    parent(empty(f'TCP_{side}', (x, 0, tip_z - 0.05), C, size=0.02), jy)


build_arm('R')
build_arm('L')

bpy.context.view_layer.update()
os.makedirs(os.path.dirname(OUT_GLB), exist_ok=True)
export_glb(OUT_GLB, list(C.all_objects))
bpy.ops.wm.save_as_mainfile(filepath=OUT_BLEND)

# report key measurements for verification
def wz_of(n):
    return round(bpy.data.objects[n].matrix_world.translation.z, 4)

result = {
    'objects': len(C.all_objects),
    'tris': sum(len(o.data.polygons) for o in C.all_objects if o.type == 'MESH'),
    'hip_z': wz_of('JNT_Hip'), 'shoulder_z': wz_of('JNT_ShoulderAbd_R'), 'eye_z': wz_of('EYE_Cam'),
    'ear_top_z': round(max((o.matrix_world @ v.co).z for o in [bpy.data.objects['Ear_R']] for v in o.data.vertices), 4),
    'tcp_z': wz_of('TCP_R'),
    'glb': OUT_GLB,
}
print('RESULT', result)
