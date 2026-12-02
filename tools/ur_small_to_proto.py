#!/usr/bin/env python3
"""Universal Robots UR3e / UR7e: official STEP -> per-segment OBJ meshes + Webots PROTO (UR3eCad / UR7eCad).

    uv run --no-project --python 3.12 --with cadquery-ocp --with numpy python -I tools/ur_small_to_proto.py \
        ur3e ~/CAD/ur/UR3e.step/UR3e.step
    uv run --no-project --python 3.12 --with cadquery-ocp --with numpy python -I tools/ur_small_to_proto.py \
        ur7e ~/CAD/ur/UR5eUR7e.step/UR7e.step

Writes protos/meshes/<arm>/ (OBJ + <arm>.json + a copy of the UR terms found next to the STEP) and
protos/<Arm>Cad.proto (paths relative to the repository root, whatever the current directory).

(c) 2023 Universal Robots A/S. Use hereof is subject to Universal Robots A/S' Terms and Conditions for Use of
Graphical Documentation. The meshes are a format conversion of the official UR STEP (re-tessellation, change of
frame, split per moving segment); the shape, logos and markings are not modified.

CAD facts (measured, both arms): the STEP is drawn in the UR "upright" pose q = (0, -pi/2, 0, -pi/2, 0, 0)
(upper arm, forearm and wrist 2 vertical, flange horizontal), y up, base centred on the origin, every joint axis
lying exactly on the official UR DH model (cylindrical bearing / cover faces, deviation < 0.01 mm, see the JSON):
  UR3e: DH base (x, y, z) = (-x_s, z_s, y_s)    UR7e: DH base (x, y, z) = (x_s, -z_s, y_s)     (mm -> m)
The joint-1 zero (orientation of the base about its axis) is not visible on the arm itself: assumed q1 = 0 in
the STEP (the base cable then leaves the base towards DH +y). The joint-6 zero is checked on the tool connector
(M8 socket on the wrist 3 housing): it points along -y6 like the Webots / ROS UR meshes.

Frames written: segment k (1..6) meshes are expressed in the DH frame k (Craig/UR "standard DH", frame k moves
with link k); the base meshes in the Webots robot frame, which is the DH base frame turned by pi about z (same
convention as the Webots UR3e/UR5e/UR10e PROTOs and ROS base_link: at q = 0 the arm is stretched along +x).
Deterministic: same input -> byte-identical output.
"""
import argparse
import json
import math
import os
import shutil
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # python -I drops the script directory

import numpy as np   # noqa: E402
from haas_to_meshes import bbox_mm, collect_items, faces_of, num, read_step, rnd, tessellate   # noqa: E402
from OCP.BRepAdaptor import BRepAdaptor_Surface   # noqa: E402
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane   # noqa: E402
from ur_palette import PALETTE, classify_faces, look   # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DIGITS = 6
SHADOW_MAX_TRIANGLES = 21845
NOTICE = ("(c) 2023 Universal Robots A/S. Use hereof is subject to Universal Robots A/S' Terms and Conditions "
          "for Use of Graphical Documentation.")
TERMS_URL = ("https://www.universal-robots.com/legal/terms-and-conditions/"
             "terms_and_conditions_for_use_of_graphical_documentation.txt")
JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
          "wrist_3_joint"]
LINKS = ["base_link", "shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link",
         "wrist_3_link"]
ALPHA = [math.pi / 2, 0.0, 0.0, math.pi / 2, -math.pi / 2, 0.0]
Q_STEP = [0.0, -math.pi / 2, 0.0, -math.pi / 2, 0.0, 0.0]
DEG = math.pi / 180.0
SRC_DH = ("https://www.universal-robots.com/articles/ur/application-installation/"
          "dh-parameters-for-calculations-of-kinematics-and-dynamics/")
SRC_TORQUE = ("https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/blob/rolling/config/"
              "%s/joint_limits.yaml (max_effort; UR does not publish joint torques in the data sheet)")

# Colours: the STEP carries a single colour (UR blue) on every solid. Each solid is split per face into the zones of
# the real arm (see face_materials), coloured with the palette shared by all UR converters (tools/ur_palette.py).
COLOURS = PALETTE
ARMS = {
    "ur3e": dict(
        name="UR3e", proto="UR3eCad", prefix="ur3e_",
        d=[0.15185, 0, 0, 0.13105, 0.08535, 0.0921], a=[0, -0.24355, -0.2132, 0, 0, 0],
        # STEP (mm) -> DH base (m): rows of the rotation
        to_dh=((-1, 0, 0), (0, 0, 1), (0, 1, 0)),
        # segment of each solid, from the solid names (UR part names)
        seg_rules=[("Base_UR3", 0), ("Link1_UR3", 1), ("Link2_UR3", 2), ("Link3_UR3", 3), ("Link4_UR3", 4),
                   ("Link5_UR3", 5), ("C-2007033", 6)],
        deflection=1.5, angle=1.2,
        # collision cylinders, STEP mm: (segment, point, direction, radius, extent along the axis or None = auto)
        collision=[(0, (0, 0, 0), (0, 1, 0), 64.0, None),
                   (1, (0, 0, 0), (0, 1, 0), 45.0, None), (1, (0, 151.85, 0), (0, 0, 1), 45.0, None),
                   (2, (0, 151.85, 0), (0, 0, 1), 45.0, None), (2, (0, 0, -119.85), (0, 1, 0), 33.0, (151.85, 395.4)),
                   (2, (0, 395.4, 0), (0, 0, 1), 37.5, None),
                   (3, (0, 395.4, 0), (0, 0, 1), 37.5, None), (3, (0, 0, -27.0), (0, 1, 0), 27.0, (395.4, 608.6)),
                   (3, (0, 608.6, 0), (0, 0, 1), 31.5, None),
                   (4, (0, 608.6, 0), (0, 0, 1), 31.5, None), (4, (0, 0, -131.05), (0, 1, 0), 31.5, None),
                   (5, (0, 0, -131.05), (0, 1, 0), 31.5, None), (5, (0, 693.95, 0), (0, 0, 1), 31.5, None),
                   (6, (0, 693.95, 0), (0, 0, 1), 31.5, None)],
        # UR3e-540 technical data sheet (Generation 7, e-Series, updated November 2026):
        # https://www.universal-robots.com/manuals/EN/DataSheets/UR3e-540_techsheet_pdf_online/UR3e-540_techsheet_en.pdf
        limits=[360 * DEG, 360 * DEG, 160 * DEG, 360 * DEG, 360 * DEG, None],     # None = infinite (wrist 3)
        speeds=[180 * DEG, 180 * DEG, 180 * DEG, 360 * DEG, 360 * DEG, 360 * DEG],
        torques=[54.0, 54.0, 28.0, 9.0, 9.0, 9.0],
        # DH page (UR), dynamics: mass kg, centre of mass in DH frame k (m)
        masses=[1.98, 3.4445, 1.437, 0.871, 0.805, 0.261],
        coms=[(0, -0.02, 0), (0.13, 0, 0.1157), (0.05, 0, 0.0238), (0, 0, 0.01), (0, 0, 0.01), (0, 0, -0.02)],
        weight=11.2, reach=0.540, footprint=0.128, payload=3.0,
        datasheet="https://www.universal-robots.com/manuals/EN/DataSheets/UR3e-540_techsheet_pdf_online/"
                  "UR3e-540_techsheet_en.pdf",
    ),
    "ur7e": dict(
        name="UR7e", proto="UR7eCad", prefix="ur7e_",
        d=[0.1625, 0, 0, 0.1333, 0.0997, 0.0996], a=[0, -0.425, -0.3922, 0, 0, 0],
        to_dh=((1, 0, 0), (0, 0, -1), (0, 1, 0)),
        seg_rules=[("C-1000257", 0), ("C-1000248", 1), ("C-1000249", 2), ("C-1000250", 3), ("C-1000251", 4),
                   ("C-2007861", 5), ("C-2007038", 6)],
        deflection=1.5, angle=1.2,
        collision=[(0, (0, 0, 0), (0, 1, 0), 75.5, None),
                   (1, (0, 0, 0), (0, 1, 0), 58.0, None), (1, (0, 162.5, 0), (0, 0, 1), 58.0, None),
                   (2, (0, 162.5, 0), (0, 0, 1), 58.0, None), (2, (0, 0, 137.8), (0, 1, 0), 42.5, (162.5, 587.5)),
                   (2, (0, 587.5, 0), (0, 0, 1), 58.0, None),
                   (3, (0, 587.5, 0), (0, 0, 1), 48.0, None), (3, (0, 0, 6.6), (0, 1, 0), 37.5, (587.5, 979.7)),
                   (3, (0, 979.7, 0), (0, 0, 1), 37.5, None),
                   (4, (0, 979.7, 0), (0, 0, 1), 37.5, None), (4, (0, 0, 133.3), (0, 1, 0), 37.5, None),
                   (5, (0, 0, 133.3), (0, 1, 0), 37.5, None), (5, (0, 1079.4, 0), (0, 0, 1), 37.5, None),
                   (6, (0, 1079.4, 0), (0, 0, 1), 37.5, None)],
        # UR7e-920 technical data sheet (Generation 7, e-Series, updated November 2026):
        # https://www.universal-robots.com/manuals/latest/en/datasheets/ur7e-920/
        limits=[360 * DEG] * 6,
        speeds=[180 * DEG] * 6,
        torques=[150.0, 150.0, 150.0, 28.0, 28.0, 28.0],
        masses=[3.761, 8.058, 2.846, 1.37, 1.3, 0.365],
        coms=[(0, -0.02561, 0.00193), (0.2125, 0, 0.11336), (0.15, 0, 0.0265), (0, -0.0018, 0.01634),
              (0, 0.0018, 0.01634), (0, 0, -0.001159)],
        weight=20.6, reach=0.920, footprint=0.151, payload=7.5,
        datasheet="https://www.universal-robots.com/manuals/latest/en/datasheets/ur7e-920/",
    ),
}


# ----------------------------------------------------------------------------------------------- small linear algebra
def mmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def minv(T):
    R = [[T[j][i] for j in range(3)] for i in range(3)]
    p = [-sum(R[i][k] * T[k][3] for k in range(3)) for i in range(3)]
    return [R[0] + [p[0]], R[1] + [p[1]], R[2] + [p[2]], [0, 0, 0, 1]]


def apply(T, p):
    return tuple(T[i][0] * p[0] + T[i][1] * p[1] + T[i][2] * p[2] + T[i][3] for i in range(3))


def rotv(T, v):
    return tuple(T[i][0] * v[0] + T[i][1] * v[1] + T[i][2] * v[2] for i in range(3))


def dh_frames(arm, q):
    """DH frames 0..6 (4x4, DH base frame) for joint values q."""
    T = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    out = [T]
    for i in range(6):
        c, s = math.cos(q[i]), math.sin(q[i])
        ca, sa = math.cos(ALPHA[i]), math.sin(ALPHA[i])
        a, d = arm["a"][i], arm["d"][i]
        A = [[c, -s * ca, s * sa, a * c], [s, c * ca, -c * sa, a * s], [0, sa, ca, d], [0, 0, 0, 1]]
        T = mmul(T, A)
        out.append(T)
    return out


RZ_PI = [[-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]      # Webots robot frame = Rz(pi) * DH base


def axis_angle(R):
    """3x3 rotation -> (x, y, z, angle), deterministic and rounded."""
    tr = R[0][0] + R[1][1] + R[2][2]
    ang = math.acos(max(-1.0, min(1.0, (tr - 1) / 2)))
    if ang < 1e-9:
        return (0.0, 0.0, 1.0, 0.0)
    if abs(ang - math.pi) < 1e-6:
        d = [math.sqrt(max(0.0, (R[i][i] + 1) / 2)) for i in range(3)]
        k = max(range(3), key=lambda i: d[i])
        v = [R[k][i] / (2 * d[k]) if i != k else d[k] for i in range(3)]
    else:
        v = [R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]]
    n = math.sqrt(sum(x * x for x in v))
    return tuple(round(x / n, 9) + 0.0 for x in v) + (round(ang, 9),)


def rot_between(u, v):
    """3x3 rotation turning unit vector u onto unit vector v."""
    c = sum(a * b for a, b in zip(u, v))
    w = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
    s = math.sqrt(sum(x * x for x in w))
    if s < 1e-12:
        if c > 0:
            return [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
        a = (1, 0, 0) if abs(u[0]) < 0.9 else (0, 1, 0)       # 180 deg about any perpendicular axis
        w = (u[1] * a[2] - u[2] * a[1], u[2] * a[0] - u[0] * a[2], u[0] * a[1] - u[1] * a[0])
        s = math.sqrt(sum(x * x for x in w))
        k = [x / s for x in w]
        return [[2 * k[i] * k[j] - (1 if i == j else 0) for j in range(3)] for i in range(3)]
    k = [x / s for x in w]
    K = [[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]]
    K2 = [[sum(K[i][m] * K[m][j] for m in range(3)) for j in range(3)] for i in range(3)]
    return [[(1 if i == j else 0) + s * K[i][j] + (1 - c) * K2[i][j] for j in range(3)] for i in range(3)]


# ----------------------------------------------------------------------------------------------- conversion
def segment_of(arm, path):
    for key, seg in arm["seg_rules"]:
        if key in path:
            return seg
    raise ValueError("unassigned solid: " + path)


def material_of(it, seg, base_radius_mm):
    """Rule-based palette (the STEP has one colour only)."""
    lo, hi = bbox_mm(it["shape"])
    ext = sorted(hi[i] - lo[i] for i in range(3))
    if seg == 0:                                         # (OCP boxes of B-spline solids are loose: use the mesh)
        r = max(math.hypot(p[0], p[2]) * 1000 for T, _ in tessellate(it["shape"], 1.5, 1.2) for t in T for p in t)
        if r > base_radius_mm + 1.0:                      # outside the base housing: base cable + connector
            return "cable"
    if len(it["face_colours"]) <= 20 and ext[0] < 4.0:
        # thin discs (3 mm, radius = housing + 0.7 mm) between two rotating housings: the dark joint seal ring;
        # the one inside the base (20 x 20 x 1 mm, hidden) keeps its former material (file name kept)
        return "seal" if seg else "cap"
    if seg == 6:
        return "flange"
    return "body"


def joint_lines_step(arm):
    """Joint axes at the STEP pose, STEP mm: [(point, unit direction)] for joints 1..6."""
    Sinv = minv(step_to_dh_matrix(arm))
    F = dh_frames(arm, Q_STEP)
    return [(np.array(apply(Sinv, (F[j][0][3], F[j][1][3], F[j][2][3]))) * 1000.0,
             np.array(rotv(Sinv, (F[j][0][2], F[j][1][2], F[j][2][2])))) for j in range(6)]


def face_materials(arm, items, segs, part_mats, nodes):
    """Zone of every face (tools/ur_palette.classify_faces): segment k turns about joint k (base: joint 1) and carries
    the housing of joint k + 1; link tubes on the upper arm and forearm; no lid on the base."""
    lines = joint_lines_step(arm)
    seg_axes = {k: [lines[j] for j in ([0] if k == 0 else [5] if k == 6 else [k - 1, k])] for k in range(7)}
    return classify_faces([it["shape"] for it in items], segs, part_mats, nodes, seg_axes, tube_segs=(2, 3),
                          no_cap_segs=(0,))


def step_to_dh_matrix(arm):
    """4x4 taking STEP metres to the DH base frame."""
    M = arm["to_dh"]
    return [list(M[0]) + [0], list(M[1]) + [0], list(M[2]) + [0], [0, 0, 0, 1]]


def segment_transforms(arm):
    """4x4 per segment: STEP metres -> segment frame (base: Webots robot frame; k >= 1: DH frame k)."""
    S = step_to_dh_matrix(arm)
    F = dh_frames(arm, Q_STEP)
    out = [mmul(RZ_PI, S)]
    for k in range(1, 7):
        out.append(mmul(minv(F[k]), S))
    return out


def axis_check(arm, items, segs):
    """Distance / angle between the DH joint axes (STEP pose) and the coaxial cylindrical faces of the CAD."""
    S = step_to_dh_matrix(arm)
    Sinv = minv(S)
    F = dh_frames(arm, Q_STEP)
    res = []
    for j in range(6):
        p = [x * 1000 for x in apply(Sinv, (F[j][0][3], F[j][1][3], F[j][2][3]))]
        u = rotv(Sinv, (F[j][0][2], F[j][1][2], F[j][2][2]))
        best = []
        for it, sg in zip(items, segs):
            if sg not in (j, j + 1):                     # only the two segments linked by this joint
                continue
            for f in faces_of(it["shape"]):
                ad = BRepAdaptor_Surface(f)
                if ad.GetType() != GeomAbs_Cylinder or ad.Cylinder().Radius() < 20.0:
                    continue
                ax = ad.Cylinder().Axis()
                d = (ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z())
                dot = abs(sum(a * b for a, b in zip(d, u)))
                if dot < 0.999:
                    continue
                c = (ax.Location().X() - p[0], ax.Location().Y() - p[1], ax.Location().Z() - p[2])
                t = sum(a * b for a, b in zip(c, u))
                dist = math.sqrt(max(0.0, sum(x * x for x in c) - t * t))
                if dist < 5.0:
                    best.append((dist, math.degrees(math.acos(min(1.0, dot))), ad.Cylinder().Radius()))
        best.sort()
        res.append(dict(joint=JOINTS[j], cylinders=len(best),
                        max_distance_mm=round(max(b[0] for b in best), 4) if best else None,
                        max_angle_deg=round(max(b[1] for b in best), 4) if best else None,
                        radii_mm=sorted({round(b[2], 2) for b in best})))
    return res


def flange_check(arm, items, segs):
    """Outermost plane normal to the flange axis on the wrist 3 solid vs d6 (frame 6 origin)."""
    S = step_to_dh_matrix(arm)
    F6 = dh_frames(arm, Q_STEP)[6]
    T = mmul(minv(F6), S)
    best = None
    for it, sg in zip(items, segs):
        if sg != 6:
            continue
        for f in faces_of(it["shape"]):
            ad = BRepAdaptor_Surface(f)
            if ad.GetType() != GeomAbs_Plane:
                continue
            n = rotv(T, (ad.Plane().Axis().Direction().X(), ad.Plane().Axis().Direction().Y(),
                         ad.Plane().Axis().Direction().Z()))
            if abs(n[2]) < 0.9999:
                continue
            loc = ad.Plane().Location()
            z = apply(T, (loc.X() / 1000, loc.Y() / 1000, loc.Z() / 1000))[2]
            best = z if best is None else max(best, z)
    return round(best * 1000, 4)


def collision_shapes(arm, tris_by_seg, T_seg):
    """Cylinders per segment (segment frame): centre, rotation (z -> axis), height, radius."""
    out = {k: [] for k in range(7)}
    for seg, p, d, r, ext in arm["collision"]:
        T = T_seg[seg]
        pm = apply(T, tuple(x / 1000 for x in p))
        dm = rotv(T, d)
        rm = r / 1000.0
        if ext is None:
            ts = []
            for v in tris_by_seg[seg]:
                c = (v[0] - pm[0], v[1] - pm[1], v[2] - pm[2])
                t = sum(a * b for a, b in zip(c, dm))
                if sum(x * x for x in c) - t * t <= (rm + 0.001) ** 2:
                    ts.append(t)
            t0, t1 = min(ts), max(ts)
        else:                                        # explicit extent along the axis, STEP mm (point offset)
            p0 = sum(a * b for a, b in zip(p, d))
            t0, t1 = (ext[0] - p0) / 1000.0, (ext[1] - p0) / 1000.0
        ctr = tuple(pm[i] + dm[i] * (t0 + t1) / 2 for i in range(3))
        out[seg].append(dict(centre=rnd(ctr, 5), rotation=axis_angle(rot_between((0, 0, 1), dm)),
                             height=round(t1 - t0, 5), radius=round(rm, 5)))
    return out


def write_obj(path, header, tris, T):
    vid, V, NV, F = {}, [], [], []
    for t, nn in tris:
        idx = []
        for p, n in zip(t, nn):
            v = tuple(round(c, DIGITS) + 0.0 for c in apply(T, p))
            nr = tuple(round(c, 3) + 0.0 for c in rotv(T, n))
            if (v, nr) not in vid:
                vid[(v, nr)] = len(V)
                V.append(v)
                NV.append(nr)
            idx.append(vid[(v, nr)])
        if len({V[k] for k in idx}) == 3:
            F.append(idx)
    with open(path, "w") as fh:
        fh.write(header)
        for v in V:
            fh.write("v %s %s %s\n" % tuple(num(x, DIGITS) for x in v))
        for n in NV:
            fh.write("vn %s %s %s\n" % tuple(num(x, 3) for x in n))
        for f in F:
            fh.write("f %d//%d %d//%d %d//%d\n" % (f[0] + 1, f[0] + 1, f[1] + 1, f[1] + 1, f[2] + 1, f[2] + 1))
    lo = [min(v[i] for v in V) for i in range(3)]
    hi = [max(v[i] for v in V) for i in range(3)]
    return len(F), len(V), lo, hi, [v for v in V]


def convert(key, step, out_dir):
    arm = ARMS[key]
    items = collect_items(read_step(step))
    segs = [segment_of(arm, it["path"]) for it in items]
    base_r = arm["collision"][0][3]
    mats = [material_of(it, sg, base_r) for it, sg in zip(items, segs)]
    # hidden parts: contacts of the base cable plug, entirely inside the plug body
    boxes = [bbox_mm(it["shape"]) for it in items]
    removed = []
    for i, (it, mt) in enumerate(zip(items, mats)):
        if mt != "cable":
            continue
        for j, mj in enumerate(mats):
            if j != i and mj == "cable" and all(boxes[j][0][k] - 0.5 <= boxes[i][0][k] and
                                                boxes[i][1][k] <= boxes[j][1][k] + 0.5 for k in range(3)):
                removed.append(i)
                break
    removed_parts = [dict(path=items[i]["path"], bbox_step_mm=[rnd(b, 1) for b in boxes[i]],
                          reason="inside the base cable plug body (connector contact, hidden)") for i in removed]
    items = [it for i, it in enumerate(items) if i not in removed]
    segs = [sg for i, sg in enumerate(segs) if i not in removed]
    mats = [mt for i, mt in enumerate(mats) if i not in removed]
    T_seg = segment_transforms(arm)
    # tessellate first, in the original order (solids sharing edges: the meshing order changes the triangles), the
    # face index standing for the face colour; the zones are then read on these very triangles
    tess = [tessellate(it["shape"], arm["deflection"], arm["angle"], normals=True,
                       face_colours=list(range(sum(1 for _ in faces_of(it["shape"]))))) for it in items]
    nodes = []
    for it, ts in zip(items, tess):
        P = [np.zeros((0, 3))] * sum(1 for _ in faces_of(it["shape"]))
        for T, k in ts:
            P[k] = np.array([p for t, _ in T for p in t]) * 1000.0 if T else np.zeros((0, 3))
        nodes.append(P)
    fmats = face_materials(arm, items, segs, mats, nodes)
    groups = {}                                  # (segment, material) -> triangles
    for ts, sg, fm in zip(tess, segs, fmats):
        for T, k in ts:
            groups.setdefault((sg, fm[k]), []).extend(T)
    mats = ["+".join(sorted(set(fm))) if fm else mt for fm, mt in zip(fmats, mats)]
    files, verts_by_seg = {}, {k: [] for k in range(7)}
    seg_files = {k: [] for k in range(7)}
    for (sg, mt) in sorted(groups):
        tris = groups[(sg, mt)]
        chunks = [tris[i:i + SHADOW_MAX_TRIANGLES] for i in range(0, len(tris), SHADOW_MAX_TRIANGLES)]
        for ci, ch in enumerate(chunks):
            name = "%s%s_%s%s.obj" % (arm["prefix"], LINKS[sg].replace("_link", ""), mt,
                                      "_%d" % (ci + 1) if len(chunks) > 1 else "")
            frame = "Webots robot frame (DH base turned by pi about z)" if sg == 0 else "DH frame %d" % sg
            header = ("# Universal Robots %s - %s (%s); metres, %s\n# %s\n# Terms: %s\n"
                      % (arm["name"], LINKS[sg], mt, frame, NOTICE, TERMS_URL))
            path = os.path.join(out_dir, name)
            nt, nv, lo, hi, V = write_obj(path, header, ch, T_seg[sg])
            verts_by_seg[sg].extend(V)
            files[name] = dict(segment=LINKS[sg], material=mt, appearance=look(sg == 0, mt),
                               triangles=nt, vertices=nv, bbox=[rnd(lo), rnd(hi)],
                               cast_shadows=nt <= SHADOW_MAX_TRIANGLES, bytes=os.path.getsize(path))
            seg_files[sg].append(dict(file=name, material=mt))
    coll = collision_shapes(arm, verts_by_seg, T_seg)
    F0 = dh_frames(arm, [0.0] * 6)
    flange0 = apply(RZ_PI, (F0[6][0][3], F0[6][1][3], F0[6][2][3]))
    allv = [v for k in range(7) for v in verts_by_seg[k]]
    seg_bbox = {}
    for k in range(7):
        V = verts_by_seg[k]
        seg_bbox[LINKS[k]] = [rnd([min(v[i] for v in V) for i in range(3)]),
                              rnd([max(v[i] for v in V) for i in range(3)])]
    base_v = verts_by_seg[0]
    base_body = [v for v in base_v if v[2] > 0.002]
    meta = dict(
        arm=arm["name"], proto=arm["proto"] + ".proto", source=os.path.basename(step), notice=NOTICE,
        terms=TERMS_URL,
        frames=dict(
            step_to_dh_base=[list(r) for r in arm["to_dh"]],
            step_pose_q=[round(x, 6) for x in Q_STEP],
            robot_frame="Webots robot frame = DH base turned by pi about z (Webots / ROS base_link convention)",
            segment_frames="segment k = DH frame k (standard DH); base meshes in the robot frame",
            tool_slot="toolSlot = DH frame 6 turned by +pi/2 about x6: origin = flange face centre, +y = flange "
                      "normal (outwards), like the Webots UR10e/UR5e/UR3e toolSlot; at q = 0 the connector "
                      "side of the flange is -y6 = +z(toolSlot)",
            assumptions=["q1 = 0 in the STEP (joint-1 zero not observable on the arm; base cable towards DH +y)"]),
        dh=dict(source=SRC_DH, d=arm["d"], a=arm["a"], alpha=[round(x, 9) for x in ALPHA]),
        axis_check=axis_check(arm, items, segs),
        flange_face_in_frame6_z_mm=flange_check(arm, items, segs),
        joints=[dict(name=JOINTS[j], limit_rad=(round(arm["limits"][j], 6) if arm["limits"][j] else None),
                     max_velocity=round(arm["speeds"][j], 6), max_torque=arm["torques"][j]) for j in range(6)],
        joint_sources=dict(limits_and_speeds=arm["datasheet"], torques=SRC_TORQUE % key),
        dynamics=dict(source=SRC_DH, masses=arm["masses"], centres_of_mass_dh_frames=arm["coms"],
                      base_mass_estimated=round(arm["weight"] - sum(arm["masses"]), 3),
                      note="base mass = data-sheet weight (incl. cable) - sum of the link masses (estimate); "
                           "inertia: UR gives none for this size ('negligible'); Webots derives it from the "
                           "boundingObject scaled to the mass"),
        datasheet=dict(url=arm["datasheet"], reach=arm["reach"], footprint=arm["footprint"], weight=arm["weight"],
                       payload=arm["payload"]),
        key_positions=dict(
            flange_at_zero_robot_frame=rnd(flange0, 5),
            dh_reach_wrist_centre=round(-arm["a"][1] - arm["a"][2], 5),
            measured_base_diameter=round(2 * max(math.hypot(v[0], v[1]) for v in base_body
                                                 if v[2] < 0.08 and math.hypot(v[0], v[1]) < 0.1), 4),
            overall_bbox_at_step_pose=None),
        segments={LINKS[k]: dict(files=[f["file"] for f in seg_files[k]], bbox=seg_bbox[LINKS[k]],
                                 cad_parts=sorted({it["path"] for it, sg in zip(items, segs) if sg == k}),
                                 solids=sum(1 for sg in segs if sg == k), collision=coll[k])
                  for k in range(7)},
        parts=[dict(path=it["path"], segment=LINKS[sg], material=mt, bbox_step_mm=[rnd(b, 1) for b in bbox_mm(it["shape"])])
               for it, sg, mt in zip(items, segs, mats)],
        tessellation=dict(deflection_mm=arm["deflection"], angle_rad=arm["angle"]),
        files=files, total_triangles=sum(f["triangles"] for f in files.values()),
        removed_parts=removed_parts)
    del meta["key_positions"]["overall_bbox_at_step_pose"]
    return meta


# ----------------------------------------------------------------------------------------------- PROTO
def f5(x):
    return num(x, 6)


def vec(v):
    return " ".join(f5(x) for x in v)


def rot_str(r):
    return "%s %s %s %s" % (num(r[0], 9), num(r[1], 9), num(r[2], 9), num(r[3], 9))


def shapes_txt(meta, seg, indent, key):
    out = []
    for fn in meta["segments"][LINKS[seg]]["files"]:
        mt = meta["files"][fn]["appearance"]
        out.append("%sShape { appearance USE UR_%s geometry Mesh { url \"meshes/%s/%s\" } castShadows %s }"
                   % (indent, mt.upper(), key, fn, "TRUE" if meta["files"][fn]["cast_shadows"] else "FALSE"))
    return "\n".join(out)


def bounding_txt(meta, seg, indent):
    cs = meta["segments"][LINKS[seg]]["collision"]
    parts = ["%sPose { translation %s rotation %s children [ Cylinder { height %s radius %s } ] }"
             % (indent + "  ", vec(c["centre"]), rot_str(c["rotation"]), f5(c["height"]), f5(c["radius"])) for c in cs]
    return "%sboundingObject Group {\n%s  children [\n%s\n%s  ]\n%s}" % (indent, indent, "\n".join(parts), indent, indent)


def write_proto(key, meta, path):
    arm = ARMS[key]
    used = sorted({f["appearance"] for f in meta["files"].values()})
    apps = []
    for m in used:
        c = COLOURS[m]
        apps.append("DEF UR_%s PBRAppearance { baseColor %s roughness %s metalness %s }"
                    % (m.upper(), " ".join("%g" % x for x in c["rgb"]), c["roughness"], c["metalness"]))
    F0 = dh_frames(arm, [0.0] * 6)
    # pose of DH frame 1 in the robot frame at q = 0, then DH frame k in frame k-1
    T1 = mmul(RZ_PI, F0[1])
    poses = [(tuple(T1[i][3] for i in range(3)), axis_angle([r[:3] for r in T1[:3]]))]
    for k in range(2, 7):
        A = mmul(minv(F0[k - 1]), F0[k])
        poses.append((tuple(A[i][3] for i in range(3)), axis_angle([r[:3] for r in A[:3]])))
    lines = []
    ind = "      "
    closers = []
    for j in range(6):
        lim = arm["limits"][j]
        tr, rt = poses[j]
        lines.append("%sHingeJoint {" % ind)
        lines.append("%s  jointParameters HingeJointParameters { axis 0 0 1 anchor 0 0 0 }" % ind)
        lines.append("%s  device [" % ind)
        lines.append("%s    RotationalMotor {" % ind)
        lines.append("%s      name \"%s\"" % (ind, JOINTS[j]))
        lines.append("%s      maxVelocity %s" % (ind, f5(arm["speeds"][j])))
        if lim is not None:
            lines.append("%s      minPosition %s" % (ind, f5(-lim)))
            lines.append("%s      maxPosition %s" % (ind, f5(lim)))
        lines.append("%s      maxTorque %s" % (ind, num(arm["torques"][j], 3)))
        lines.append("%s    }" % ind)
        lines.append("%s    PositionSensor { name \"%s_sensor\" }" % (ind, JOINTS[j]))
        lines.append("%s  ]" % ind)
        lines.append("%s  endPoint Solid {" % ind)
        lines.append("%s    translation %s" % (ind, vec(tr)))
        if rt[3] != 0:
            lines.append("%s    rotation %s" % (ind, rot_str(rt)))
        lines.append("%s    children [" % ind)
        lines.append(shapes_txt(meta, j + 1, ind + "      ", key))
        if j == 5:
            lines.append("%s      Pose {" % ind)
            lines.append("%s        rotation 1 0 0 1.570796327" % ind)
            lines.append("%s        children IS toolSlot" % ind)
            lines.append("%s      }" % ind)
        closers.append(ind)
        ind += "        "
    body = "\n".join(lines)
    tail = []
    for j in reversed(range(6)):
        ci = closers[j]
        seg = j + 1
        com = arm["coms"][j]
        tail.append("%s    ]" % ci)
        tail.append("%s    name \"%s\"" % (ci, LINKS[seg]))
        tail.append(bounding_txt(meta, seg, ci + "    "))
        tail.append("%s    physics Physics { density -1 mass %s centerOfMass [ %s ] }"
                    % (ci, num(arm["masses"][j], 4), vec(com)))
        tail.append("%s  }" % ci)
        tail.append("%s}" % ci)
    js = [dict(name=JOINTS[j], limit=arm["limits"][j], v=arm["speeds"][j], t=arm["torques"][j]) for j in range(6)]
    jl = "; ".join("%s %s, %.4g rad/s, %g N.m" % (x["name"], ("+-%.4g rad" % x["limit"]) if x["limit"] else "unlimited",
                                                    x["v"], x["t"]) for x in js)
    kp = meta["key_positions"]
    txt = """#VRML_SIM R2025a utf8
# template language: javascript
# license: %(notice)s
# license url: %(terms)s
# (terms copied in protos/meshes/%(key)s/; keep that file with the meshes)
# keywords: robot/arm
# Generated by tools/ur_small_to_proto.py from the official Universal Robots STEP (%(source)s); do not edit by hand.
# Universal Robots %(name)s (e-Series) with the CAD meshes, same interface as the Webots UR10e PROTO:
#   motors %(joints)s, position sensors "<motor>_sensor", toolSlot at the tool flange, staticBase.
# Kinematics: official UR DH parameters (%(dh_src)s): d = %(d)s, a = %(a)s, alpha = pi/2 0 0 pi/2 -pi/2 0.
#   Each Solid frame = DH frame k; joint k turns about z of frame k-1 (HingeJoint axis 0 0 1, anchor 0 0 0).
#   Robot frame = DH base turned by pi about z (Webots/ROS convention): at q = 0 the arm is stretched along +x,
#   flange at (%(flange0)s) m.
# toolSlot (like the Webots UR10e): origin at the centre of the flange face, +y = outward flange normal.
# Joints: %(jl)s. Limits and speeds: %(datasheet)s; torques: UR ROS 2 description (joint_limits.yaml),
#   UR publishes no joint torque in the data sheet.
# Masses / centres of mass: UR DH page (dynamics); inertia from the boundingObject (UR: negligible). Base mass
#   (staticBase FALSE only) estimated: data-sheet weight - link masses = %(base_mass)s kg.

PROTO %(proto)s [
  field SFVec3f    translation     0 0 0
  field SFRotation rotation        0 0 1 0
  field SFString   name            "%(name)s"
  field SFString   controller      "<none>"
  field MFString   controllerArgs  []
  field SFString   window          "<generic>"
  field SFString   customData      ""
  field SFBool     supervisor      FALSE
  field SFBool     synchronization TRUE
  field SFBool     selfCollision   FALSE
  field MFNode     toolSlot        []      # nodes fixed on the tool flange (+y = outward flange normal)
  field SFBool     staticBase      TRUE    # pins the base to the static environment
]
{
  Robot {
    translation IS translation
    rotation IS rotation
    name IS name
    model "Universal Robots %(name)s"
    controller IS controller
    controllerArgs IS controllerArgs
    window IS window
    customData IS customData
    supervisor IS supervisor
    synchronization IS synchronization
    selfCollision IS selfCollision
    children [
%(base)s
%(body)s
%(tail)s
    ]
%(base_bo)s
    %%< if (!fields.staticBase.value) { >%%
    physics Physics { density -1 mass %(base_mass)s centerOfMass [ 0 0 0.04 ] }
    %%< } >%%
  }
}
""" % dict(notice=NOTICE, terms=TERMS_URL, key=key, source=meta["source"], name=arm["name"], proto=arm["proto"],
           joints=", ".join('"%s"' % j for j in JOINTS), dh_src=SRC_DH, d=" ".join("%g" % x for x in arm["d"]),
           a=" ".join("%g" % x for x in arm["a"]), flange0=vec(kp["flange_at_zero_robot_frame"]), jl=jl,
           datasheet=arm["datasheet"], base_mass=num(meta["dynamics"]["base_mass_estimated"], 3),
           base=shapes_txt(meta, 0, "      ", key), body=body, tail="\n".join(tail),
           base_bo=bounding_txt(meta, 0, "    "))
    # appearances: DEF on the first use of each material, USE afterwards
    seen = set()
    defs = {m: a for m, a in zip(used, apps)}

    def sub(line):
        for m in used:
            tag = "USE UR_%s" % m.upper()
            if tag in line and m not in seen:
                seen.add(m)
                line = line.replace(tag, defs[m], 1)
        return line
    txt = "\n".join(sub(ln) for ln in txt.split("\n"))
    with open(path, "w") as fh:
        fh.write(txt)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("arm", choices=sorted(ARMS))
    ap.add_argument("step")
    args = ap.parse_args()
    out_dir = os.path.join(ROOT, "protos", "meshes", args.arm)
    os.makedirs(out_dir, exist_ok=True)
    for fn in sorted(os.listdir(out_dir)):           # own outputs only (prefix), stale chunks included
        if fn.startswith(ARMS[args.arm]["prefix"]) and fn.endswith(".obj"):
            os.remove(os.path.join(out_dir, fn))
    meta = convert(args.arm, args.step, out_dir)
    terms = [f for f in sorted(os.listdir(os.path.dirname(os.path.abspath(args.step)))) if f.endswith(".txt")]
    for t in terms:
        shutil.copyfile(os.path.join(os.path.dirname(os.path.abspath(args.step)), t), os.path.join(out_dir, t))
    meta["terms_files"] = terms
    with open(os.path.join(out_dir, args.arm + ".json"), "w") as fh:
        json.dump(meta, fh, indent=1, sort_keys=True)
    write_proto(args.arm, meta, os.path.join(ROOT, "protos", ARMS[args.arm]["proto"] + ".proto"))
    print("%s: %d triangles in %d files" % (meta["arm"], meta["total_triangles"], len(meta["files"])))
    for fn, f in sorted(meta["files"].items()):
        print("  %-36s %6d tri %8.1f kB" % (fn, f["triangles"], f["bytes"] / 1024))
    for c in meta["axis_check"]:
        print("  axis %-20s %3d cyl  dist %s mm  angle %s deg  radii %s"
              % (c["joint"], c["cylinders"], c["max_distance_mm"], c["max_angle_deg"], c["radii_mm"]))
    print("  flange face z in frame 6: %s mm (DH: 0)" % meta["flange_face_in_frame6_z_mm"])
    print("  base diameter measured %.1f mm (data sheet %.0f)" % (meta["key_positions"]["measured_base_diameter"] * 1000,
                                                                 meta["datasheet"]["footprint"] * 1000))


if __name__ == "__main__":
    sys.exit(main())
