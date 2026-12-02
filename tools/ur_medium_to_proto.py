#!/usr/bin/env python3
"""Universal Robots UR12e / UR16e (e-Series "medium" arms): official STEP -> segment OBJ meshes + JSON + Webots PROTO.

    uv run --no-project --python 3.12 --with cadquery-ocp --with numpy python -I \
        tools/ur_medium_to_proto.py ur12e <UR12e.step>      (writes protos/meshes/ur12e/ and protos/UR12eCad.proto)
    uv run ... tools/ur_medium_to_proto.py ur16e <UR16e.step>

© 2023 Universal Robots A/S. Use hereof is subject to Universal Robots A/S' Terms and Conditions for Use of Graphical
Documentation. The terms (.txt next to the STEP) are copied into the mesh folder; the meshes are a format conversion
only (re-tessellation, change of frame, no change of shape, logos kept).

STEP (read with OCP, mm, SolidWorks export, no colours): y up, base on y = 0, joint 1 axis = STEP y axis. Both STEPs
are drawn in the UR "upright" pose q = (0, -90, 0, -90, 0, 0) deg: upper arm and forearm vertical, wrist 2 axis
vertical, shoulder / wrist offsets along +z_s, tool flange facing +z_s, base cable leaving along -z_s.
Webots base frame (= UR "Base" frame seen by Webots: the DH base_link rotated by pi about z, like the Webots R2025a
UR10e PROTO: arm stretched along +x at q = 0, shoulder offset along +y): x_w = -x_s, y_w = z_s, z_w = y_s (metres,
proper rotation). q1 = 0 and q6 = 0 in the STEP are assumptions (axisymmetric base apart from the cable, which then
leaves along -y; flange dowel-pin hole direction reported in the JSON).
The joint axes are measured on the CAD (cylindrical bearing housings of each part) and compared with the official DH
model at the STEP pose: the deviations are written to the JSON (they are ~0 for both arms).

Kinematic chain = the one of the Webots R2025a UR10e PROTO (same Solid rotations, joint axes and toolSlot frame: +y out
of the flange), with the official UR DH lengths (all lateral offsets d4 in the wrist_2 translation, as in
tools/ur_large_to_proto.py). Joint signs and zero = UR convention. Deterministic: same input -> byte-identical output.
"""
import argparse
import json
import math
import os
import re
import shutil
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # python -I drops the script directory

from haas_to_meshes import bbox_mm, collect_items, face_area, faces_of, num, read_step, rnd, tessellate  # noqa: E402
from OCP.BRepAdaptor import BRepAdaptor_Surface                                                         # noqa: E402
from OCP.BRepMesh import BRepMesh_IncrementalMesh                                                       # noqa: E402
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane                                                  # noqa: E402
from OCP.GProp import GProp_GProps                                                                       # noqa: E402
from OCP.BRepGProp import BRepGProp                                                                      # noqa: E402
from ur_palette import PALETTE as UR_PALETTE, classify_faces, look   # noqa: E402

DIGITS = 6
SHADOW_MAX_TRIANGLES = 21845
NOTICE = ("© 2023 Universal Robots A/S. Use hereof is subject to Universal Robots A/S' Terms and Conditions for Use "
          "of Graphical Documentation.")
TERMS_TXT = "universal-robots.com_legal_terms_and_conditions_for_use_of_graphical_documentation.txt"
SEGMENTS = ["base", "shoulder", "upper_arm", "forearm", "wrist_1", "wrist_2", "wrist_3"]
JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
          "wrist_3_joint"]
DEG = math.pi / 180.0
# Sources:
#  DH and dynamic model (masses, centres of mass in the DH link frames, inertia tensors at the centre of mass in the
#      DH link frame axes): universal-robots.com "DH parameters for calculations of kinematics and dynamics"
#      (UR10e/UR12e share one table; UR16e); tensors with 5 decimals from Universal_Robots_ROS2_Description
#      config/<arm>/physical_parameters.yaml (same values, its `rotation` maps the ROS link frame to the DH frame).
#  Joint ranges and max speeds: UR12e / UR16e technical datasheets (universal-robots.com, "Updated November 2026"):
#      all joints +-360 deg; base, shoulder 120 deg/s; elbow, wrists 180 deg/s.
#  Max torques: Universal_Robots_ROS2_Description config/<arm>/joint_limits.yaml (max_effort, N.m; not in the
#      datasheets): 330 / 330 / 150 / 54 / 54 / 54 for both arms.
#  Base mass 4 kg: ROS2 description ("might be incorrect"), only used when staticBase is FALSE.
LIMITS = dict(position=2 * math.pi,
              velocity=[120 * DEG, 120 * DEG, 180 * DEG, 180 * DEG, 180 * DEG, 180 * DEG],
              torque=[330.0, 330.0, 150.0, 54.0, 54.0, 54.0])
STEP_POSE = [0.0, -math.pi / 2, 0.0, -math.pi / 2, 0.0, 0.0]
COMMON_PARTS = {"C-1000487": "base", "C-1000488": "shoulder", "C-1000491": "wrist_1", "C-1000492": "wrist_2",
                "C-2007000": "wrist_3"}
ARMS = {
    "ur12e": dict(
        name="UR12e", proto="UR12eCad",
        dh=dict(d1=0.1807, a2=-0.6127, a3=-0.57155, d4=0.17415, d5=0.11985, d6=0.11655),
        datasheet=dict(reach=1.300, footprint=0.190, weight=33.5, payload=12.5),
        parts=dict(COMMON_PARTS, **{"C-1000489": "upper_arm", "C-1000490": "forearm"}),
        mass=dict(base=4.0, shoulder=7.369, upper_arm=13.051, forearm=3.989, wrist_1=2.1, wrist_2=1.98,
                  wrist_3=0.615),
        com_dh=dict(shoulder=(0.021, 0.0, 0.027), upper_arm=(0.38, 0.0, 0.158), forearm=(0.24, 0.0, 0.068),
                    wrist_1=(0.0, 0.007, 0.018), wrist_2=(0.0, 0.007, 0.018), wrist_3=(0.0, 0.0, -0.026)),
        # ixx, ixy, ixz, iyy, iyz, izz
        inertia_dh=dict(shoulder=(0.03408, 0.00002, -0.00425, 0.03529, 0.00008, 0.02156),
                        upper_arm=(0.02814, 0.00005, -0.01561, 0.77068, 0.00002, 0.76943),
                        forearm=(0.01014, 0.00008, 0.00916, 0.30928, 0.0, 0.30646),
                        wrist_1=(0.00296, -0.00001, 0.0, 0.00222, -0.00024, 0.00258),
                        wrist_2=(0.00296, -0.00001, 0.0, 0.00222, -0.00024, 0.00258),
                        wrist_3=(0.00040, 0.0, 0.0, 0.00041, 0.0, 0.00034))),
    "ur16e": dict(
        name="UR16e", proto="UR16eCad",
        dh=dict(d1=0.1807, a2=-0.4784, a3=-0.36, d4=0.17415, d5=0.11985, d6=0.11655),
        datasheet=dict(reach=0.900, footprint=0.190, weight=33.1, payload=16.0),
        parts=dict(COMMON_PARTS, **{"C-2007892": "upper_arm", "C-2007891": "forearm"}),
        mass=dict(base=4.0, shoulder=7.369, upper_arm=10.450, forearm=4.321, wrist_1=2.180, wrist_2=2.033,
                  wrist_3=0.907),
        com_dh=dict(shoulder=(0.0, -0.016, 0.030), upper_arm=(0.302, 0.0, 0.160), forearm=(0.194, 0.0, 0.065),
                    wrist_1=(0.0, -0.009, 0.011), wrist_2=(0.0, 0.018, 0.012), wrist_3=(0.0, 0.0, -0.044)),
        inertia_dh=dict(shoulder=(0.03351, 0.00002, -0.00001, 0.03374, 0.00374, 0.02100),
                        upper_arm=(0.02796, -0.00010, -0.00720, 0.47558, 0.00003, 0.47635),
                        forearm=(0.01091, 0.00006, 0.01012, 0.12060, 0.00001, 0.11714),
                        wrist_1=(0.00609, -0.00001, 0.0, 0.00245, 0.00083, 0.00579),
                        wrist_2=(0.00389, -0.00001, 0.0, 0.00219, -0.00045, 0.00363),
                        wrist_3=(0.00117, 0.0, 0.0, 0.00118, 0.0, 0.00084))),
}
# Bearing housing radii (mm) of the e-Series joints: size 4 (J1, J2), size 3 (J3), size 2 (J4..J6); base flange 95.
HOUSING_R = (95.0, 75.0, 58.0, 45.0)
TESS = dict(deflection=1.2, angle=0.8, min_area=4.0)     # mm, rad, mm^2 (smaller faces dropped: tiny chamfers)
TESS_CABLE = dict(deflection=2.5, angle=1.0)             # base cable + plug: coarse
CABLE_MIN_Z_MM = -80.0                                   # small base solids reaching out of the base along -z_s
# Colours: the STEP has none; zones per face (tools/ur_palette.classify_faces), palette shared by all UR converters
PALETTE = {k: dict(color=v["rgb"], roughness=v["roughness"], metalness=v["metalness"]) for k, v in UR_PALETTE.items()}


# ----------------------------------------------------------------------------------------------- frames / kinematics
def T(x=0.0, y=0.0, z=0.0):
    m = np.eye(4)
    m[:3, 3] = (x, y, z)
    return m


def R(axis, a):
    c, s = math.cos(a), math.sin(a)
    m = np.eye(4)
    if axis == "x":
        m[1:3, 1:3] = [[c, -s], [s, c]]
    elif axis == "y":
        m[0, 0], m[0, 2], m[2, 0], m[2, 2] = c, s, -s, c
    else:
        m[:2, :2] = [[c, -s], [s, c]]
    return m


def chain(dh):
    """Webots chain (UR10e PROTO layout): per joint (axis letter, translation of the child Solid in the parent Solid,
    extra rotation of the child Solid about y)."""
    L2, L3 = -dh["a2"], -dh["a3"]
    return [("z", (0, 0, dh["d1"]), 0.0),
            ("y", (0, 0, 0), math.pi / 2),
            ("y", (0, 0, L2), 0.0),
            ("y", (0, 0, L3), math.pi / 2),
            ("z", (0, dh["d4"], 0), 0.0),
            ("y", (0, 0, dh["d5"]), 0.0)]


def fk_webots(dh, q):
    """Frames (4x4, Webots base frame) of the 6 moving Solids and of the toolSlot."""
    frames, m = [], np.eye(4)
    for (ax, tr, rot), qi in zip(chain(dh), q):
        m = m @ T(*tr) @ R(ax, qi) @ R("y", rot)
        frames.append(m)
    return frames, m @ T(0, dh["d6"], 0)


def fk_dh(dh, q):
    """Official UR DH model -> frames 1..6 (frame 6 = tool flange) in the DH base (base_link) frame."""
    a = [0, dh["a2"], dh["a3"], 0, 0, 0]
    d = [dh["d1"], 0, 0, dh["d4"], dh["d5"], dh["d6"]]
    al = [math.pi / 2, 0, 0, math.pi / 2, -math.pi / 2, 0]
    m = np.eye(4)
    frames = []
    for i in range(6):
        m = m @ R("z", q[i]) @ T(z=d[i]) @ T(x=a[i]) @ R("x", al[i])
        frames.append(m)
    return frames


BASE_W_FROM_DH = R("z", math.pi)                   # Webots / UR "Base" frame = base_link rotated by pi about z
M_W_FROM_S = np.array([[-1.0, 0, 0], [0, 0, 1.0], [0, 1.0, 0]])   # STEP -> Webots base (proper rotation)


def s2w(p_mm):
    return M_W_FROM_S @ (np.asarray(p_mm, float) / 1000.0)


def dir_s2w(d):
    v = M_W_FROM_S @ np.asarray(d, float)
    return v / np.linalg.norm(v)


# ----------------------------------------------------------------------------------------------- CAD analysis
def cylinder_groups(shapes, rmin=2.0):
    """Cylindrical faces grouped by (axis line, radius) -> list of dict(dir, point, r (m), area (mm^2), faces)."""
    groups = []
    for sh in shapes:
        for f in faces_of(sh):
            a = BRepAdaptor_Surface(f)
            if a.GetType() != GeomAbs_Cylinder or a.Cylinder().Radius() < rmin:
                continue
            ax = a.Cylinder().Axis()
            d = dir_s2w((ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()))
            i = int(np.argmax(np.abs(d)))
            if d[i] < 0:
                d = -d
            p = s2w((ax.Location().X(), ax.Location().Y(), ax.Location().Z()))
            p = p - d * float(p @ d)                       # point of the axis closest to the origin
            r = a.Cylinder().Radius() / 1000.0
            ar = face_area(f)
            for g in groups:
                if (np.linalg.norm(np.cross(g["dir"], d)) < 1e-4 and np.linalg.norm(g["point"] - p) < 2e-4
                        and abs(g["r"] - r) < 1e-5):
                    g["area"] += ar
                    g["faces"].append(f)
                    break
            else:
                groups.append(dict(dir=d, point=p, r=r, area=ar, faces=[f]))
    return groups


def line_dev(d_pred, p_pred, d_obs, p_obs):
    """Angle (rad) and distance (m, at p_pred) between two lines."""
    ang = math.asin(min(1.0, float(np.linalg.norm(np.cross(d_pred, d_obs)))))
    v = p_pred - p_obs
    dist = float(np.linalg.norm(v - d_obs * float(v @ d_obs)))
    return ang, dist


def face_centroid_w(f):
    g = GProp_GProps()
    BRepGProp.SurfaceProperties_s(f, g)
    c = g.CentreOfMass()
    return s2w((c.X(), c.Y(), c.Z())), g.Mass()


def plane_normal_w(f):
    a = BRepAdaptor_Surface(f)
    n = a.Plane().Axis().Direction()
    return dir_s2w((n.X(), n.Y(), n.Z()))


def face_points_w(f):
    """Triangulation nodes of a face (Webots base frame, m); the shape must have been meshed."""
    from OCP.BRep import BRep_Tool
    from OCP.TopLoc import TopLoc_Location
    lc = TopLoc_Location()
    tri = BRep_Tool.Triangulation_s(f, lc)
    if tri is None:
        return np.zeros((0, 3))
    tr = lc.Transformation()
    P = []
    for i in range(1, tri.NbNodes() + 1):
        p = tri.Node(i).Transformed(tr)
        P.append((p.X(), p.Y(), p.Z()))
    return (M_W_FROM_S @ (np.array(P).T / 1000.0)).T


def housing_axes(groups, seg_pts, joint_lines):
    """Joint housings of a segment: cylinder groups of a housing radius on a joint axis (joint_lines: [(dir, point)]
    at the STEP pose), deduplicated per axis line, with the axial extent of the segment vertices lying inside the
    housing radius."""
    out = []
    for g in sorted(groups, key=lambda g: (-g["area"], -g["r"])):
        if not any(abs(g["r"] * 1000.0 - R0) < 0.05 for R0 in HOUSING_R) or g["area"] < 1500.0:
            continue
        if not any(max(line_dev(d, p, g["dir"], g["point"])) < 1e-4 for d, p in joint_lines):
            continue
        if any(np.linalg.norm(np.cross(h["dir"], g["dir"])) < 1e-3 and np.linalg.norm(h["point"] - g["point"]) < 1e-3
               for h in out):
            continue
        v = seg_pts - g["point"]
        t = v @ g["dir"]
        rad = np.linalg.norm(v - np.outer(t, g["dir"]), axis=1)
        inside = t[rad <= g["r"] + 0.0015]
        out.append(dict(dir=g["dir"], point=g["point"], r=g["r"], t0=float(inside.min()), t1=float(inside.max())))
    return out


def tess_params(cable):
    return (TESS_CABLE if cable else TESS)["deflection"], (TESS_CABLE if cable else TESS)["angle"]


def tessellate_faces(shape, mats, cable):
    """haas_to_meshes.tessellate (normals smoothed inside each face) with one material per face, called face by face
    (with normals=True its face_colours lookup uses a reused loop index)."""
    out = []
    for f, mat in zip(list(faces_of(shape)), mats):
        if face_area(f) < TESS["min_area"]:
            continue
        for tris, _ in tessellate(f, *tess_params(cable), normals=True):
            out.append((tris, mat))
    return out


def write_obj(path, tris, Mx, header):
    """Mx: 4x4 from Webots base frame to the segment Solid frame. Triangles in STEP metres."""
    A = Mx[:3, :3] @ M_W_FROM_S
    b = Mx[:3, 3]
    vid, V, NV, F = {}, [], [], []
    for t, nn in tris:
        idx = []
        for p, n in zip(t, nn):
            q = A @ np.array(p) + b
            v = tuple(round(float(c), DIGITS) + 0.0 for c in q)
            nr = tuple(round(float(c), 3) + 0.0 for c in A @ np.array(n))
            if (v, nr) not in vid:
                vid[(v, nr)] = len(V)
                V.append(v)
                NV.append(nr)
            idx.append(vid[(v, nr)])
        if len({V[k] for k in idx}) == 3:
            F.append(idx)
    with open(path, "w") as fh:
        fh.write("# %s\n# %s\n# metres, segment Solid frame; generated by tools/ur_medium_to_proto.py\n"
                 % (header, NOTICE))
        for v in V:
            fh.write("v %s %s %s\n" % tuple(num(x, DIGITS) for x in v))
        for n in NV:
            fh.write("vn %s %s %s\n" % tuple(num(x, 3) for x in n))
        for f in F:
            fh.write("f %d//%d %d//%d %d//%d\n" % (f[0] + 1, f[0] + 1, f[1] + 1, f[1] + 1, f[2] + 1, f[2] + 1))
    lo = [min(v[i] for v in V) for i in range(3)]
    hi = [max(v[i] for v in V) for i in range(3)]
    return len(F), len(V), lo, hi


# ----------------------------------------------------------------------------------------------- conversion
def convert(arm_key, step, root):
    arm = ARMS[arm_key]
    dh = arm["dh"]
    out_dir = os.path.join(root, "protos", "meshes", arm_key)
    os.makedirs(out_dir, exist_ok=True)
    for fn in sorted(os.listdir(out_dir)):                   # own outputs only (prefix), stale chunks included
        if fn.startswith(arm_key + "_") and fn.endswith(".obj"):
            os.remove(os.path.join(out_dir, fn))
    terms = os.path.join(os.path.dirname(os.path.abspath(step)), TERMS_TXT)
    if os.path.exists(terms):
        shutil.copyfile(terms, os.path.join(out_dir, TERMS_TXT))

    items = collect_items(read_step(step))
    seg_items = {s: [] for s in SEGMENTS}
    unknown = []
    for it in items:
        top = it["path"].split(" / ")[0]
        s = arm["parts"].get(top)
        if s is None:
            unknown.append(it["path"])
            continue
        lo, _ = bbox_mm(it["shape"])
        g = GProp_GProps()
        BRepGProp.VolumeProperties_s(it["shape"], g)
        it["cable"] = s == "base" and lo[2] < CABLE_MIN_Z_MM and g.Mass() < 1e5   # (B-spline bbox of the base: wide)
        seg_items[s].append(it)
    assert not unknown, "unmapped STEP parts: %s" % sorted(set(unknown))

    frames, tool = fk_webots(dh, STEP_POSE)
    seg_frame = dict(base=np.eye(4), **{s: frames[k] for k, s in enumerate(SEGMENTS[1:])})

    # --- mesh everything once (also used to measure extents) -------------------------------------------------
    for it in items:
        dfl, ang = tess_params(it["cable"])
        BRepMesh_IncrementalMesh(it["shape"], dfl, False, ang, True)
    seg_pts = {}
    for s in SEGMENTS:
        pts = [face_points_w(f) for it in seg_items[s] if not it["cable"] for f in faces_of(it["shape"])]
        seg_pts[s] = np.vstack([p for p in pts if len(p)])

    # --- joint axes measured on the CAD vs DH model ------------------------------------------------------------
    groups = {s: cylinder_groups([it["shape"] for it in seg_items[s] if not it["cable"]]) for s in SEGMENTS}
    dhf = fk_dh(dh, STEP_POSE)
    jl = [((BASE_W_FROM_DH @ m)[:3, 2], (BASE_W_FROM_DH @ m)[:3, 3]) for m in [np.eye(4)] + dhf[:5]]
    axes = {s: housing_axes(groups[s], seg_pts[s], jl) for s in SEGMENTS}
    axis_dev = []
    for j in range(6):
        Tj = BASE_W_FROM_DH @ (np.eye(4) if j == 0 else dhf[j - 1])      # joint j+1 turns about z of DH frame j
        d_pred, p_pred = Tj[:3, 2], Tj[:3, 3]
        # the joint housing is shared by the parent and the child segment: best matching big cylinder of either
        best = None
        for s in (SEGMENTS[j], SEGMENTS[j + 1]):
            for g in groups[s]:
                if g["r"] < 0.040 or g["area"] < 1500.0:
                    continue
                ang, dist = line_dev(d_pred, p_pred, g["dir"], g["point"])
                if ang < 0.05 and (best is None or dist < best[1]):
                    best = (ang, dist, s, g["r"])
        assert best, "no bearing housing found for joint %d" % (j + 1)
        axis_dev.append(dict(joint=JOINTS[j], angle_mrad=round(best[0] * 1000, 4), offset_mm=round(best[1] * 1000, 4),
                             housing=best[2], radius_mm=round(best[3] * 1000, 2)))
    # flange face: planar face of wrist_3 perpendicular to the flange normal, farthest along it
    n_fl = tool[:3, 1]
    fl = None
    for it in seg_items["wrist_3"]:
        for f in faces_of(it["shape"]):
            if BRepAdaptor_Surface(f).GetType() == GeomAbs_Plane and abs(plane_normal_w(f) @ n_fl) > 0.999:
                c, ar = face_centroid_w(f)
                if ar > 500.0 and (fl is None or c @ n_fl > fl @ n_fl + 1e-6):
                    fl = c
    flange_dev = (fl - tool[:3, 3]) * 1000.0
    # dowel-pin hole of the flange (cylinder of r 3 mm parallel to the flange axis, off-axis): angle about the
    # wrist_3 Solid y axis, measured from its +z axis towards +x
    pin = None
    for g in groups["wrist_3"]:
        if abs(g["r"] - 0.003) < 1e-5 and abs(g["dir"] @ n_fl) > 0.999:
            v = np.linalg.inv(seg_frame["wrist_3"]) @ np.append(g["point"], 1.0)
            if math.hypot(v[0], v[2]) > 0.01:
                pin = dict(radius_mm=round(math.hypot(v[0], v[2]) * 1000, 2),
                           angle_rad=round(math.atan2(v[0], v[2]), 5))

    # --- meshes ----------------------------------------------------------------------------------------------
    # zones (tools/ur_palette.classify_faces, STEP mm): segment k turns about joint k and carries joint k + 1
    all_items = [(s, it) for s in SEGMENTS for it in seg_items[s]]
    M_S = M_W_FROM_S.T                                       # Webots base -> STEP (proper rotation)
    zones = classify_faces(
        [it["shape"] for _, it in all_items], [s for s, _ in all_items],
        ["cable" if it["cable"] else "flange" if s == "wrist_3" else "body" for s, it in all_items],
        [[(M_S @ face_points_w(f).T).T * 1000.0 for f in faces_of(it["shape"])] for _, it in all_items],
        {s: [(M_S @ jl[j][1] * 1000.0, M_S @ jl[j][0]) for j in ([0] if k == 0 else [5] if k == 6 else [k - 1, k])]
         for k, s in enumerate(SEGMENTS)},
        tube_segs=("upper_arm", "forearm"), no_cap_segs=("base",))
    zones = {id(it): z for (_, it), z in zip(all_items, zones)}
    files, seg_meta = {}, {}
    for s in SEGMENTS:
        bins = {}
        for it in seg_items[s]:
            mats = zones[id(it)]
            for tris, mat in tessellate_faces(it["shape"], mats, it["cable"]):
                bins.setdefault(mat, []).extend(tris)
        Mx = np.linalg.inv(seg_frame[s])
        names = []
        for mat in sorted(bins):
            tris = bins[mat]
            chunks = [tris[i:i + SHADOW_MAX_TRIANGLES] for i in range(0, len(tris), SHADOW_MAX_TRIANGLES)]
            for ci, ch in enumerate(chunks):
                name = "%s_%s_%s%s.obj" % (arm_key, s, mat, "_%d" % (ci + 1) if len(chunks) > 1 else "")
                nt, nv, lo, hi = write_obj(os.path.join(out_dir, name), ch, Mx,
                                           "Universal Robots %s - %s (%s)" % (arm["name"], s, mat))
                files[name] = dict(segment=s, material=mat, appearance=look(s == "base", mat),
                                   triangles=nt, vertices=nv, bbox=[rnd(lo, 5), rnd(hi, 5)],
                                   cast_shadows=nt <= SHADOW_MAX_TRIANGLES,
                                   bytes=os.path.getsize(os.path.join(out_dir, name)))
                names.append(name)
        # bounding cylinders (segment frame): joint housings + the tube of the arm links
        bo = []
        tubes = [g for g in groups[s] if g["r"] >= 0.040 and g["area"] > 20000.0
                 and not any(abs(g["r"] * 1000.0 - R0) < 0.05 for R0 in HOUSING_R)]
        for h in axes[s] + [dict(dir=g["dir"], point=g["point"], r=g["r"]) for g in tubes]:
            if "t0" not in h:
                v = seg_pts[s] - h["point"]
                t = v @ h["dir"]
                rad = np.linalg.norm(v - np.outer(t, h["dir"]), axis=1)
                inside = t[rad <= h["r"] + 0.0015]
                h = dict(h, t0=float(inside.min()), t1=float(inside.max()))
            if h["t1"] - h["t0"] < 0.01:
                continue
            c = Mx @ np.append(h["point"] + h["dir"] * (h["t0"] + h["t1"]) / 2, 1.0)
            d = Mx[:3, :3] @ h["dir"]
            bo.append(dict(centre=rnd(c[:3].tolist(), 5), dir=rnd(d.tolist(), 6), radius=round(h["r"], 4),
                           height=round(h["t1"] - h["t0"], 4)))
        allv = [files[n]["bbox"] for n in names]
        seg_meta[s] = dict(files=names, parts=sorted({it["path"] for it in seg_items[s]}),
                           bbox=[rnd([min(b[0][i] for b in allv) for i in range(3)], 5),
                                 rnd([max(b[1][i] for b in allv) for i in range(3)], 5)],
                           bounding_cylinders=bo)

    # --- physics: UR dynamic model (DH link frames) -> Solid frames ----------------------------------------------
    dh0 = fk_dh(dh, [0.0] * 6)
    w0, _ = fk_webots(dh, [0.0] * 6)
    phys = {"base": dict(mass=arm["mass"]["base"], com=[0.0, 0.0, 0.04], inertia=None)}
    for k, s in enumerate(SEGMENTS[1:]):
        A = np.linalg.inv(w0[k]) @ BASE_W_FROM_DH @ dh0[k]
        com = (A @ np.append(arm["com_dh"][s], 1.0))[:3]
        ixx, ixy, ixz, iyy, iyz, izz = arm["inertia_dh"][s]
        I = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
        Iw = A[:3, :3] @ I @ A[:3, :3].T
        ev = np.linalg.eigvalsh(Iw)
        valid = bool(ev.min() > 0 and ev[0] + ev[1] >= ev[2] - 1e-9)
        phys[s] = dict(mass=arm["mass"][s], com=rnd(com.tolist(), 5),
                       inertia=[round(float(x), 6) + 0.0 for x in (Iw[0, 0], Iw[1, 1], Iw[2, 2], Iw[0, 1], Iw[0, 2],
                                                                   Iw[1, 2])] if valid else None,
                       inertia_valid=valid)

    # --- checks: Webots chain == DH model (flange position and orientation), random joint values ---------------
    rng = np.random.default_rng(1)
    worst_p, worst_r, rot_fix = 0.0, 0.0, None
    for _ in range(500):
        q = rng.uniform(-math.pi, math.pi, 6)
        _, tw = fk_webots(dh, q)
        td = BASE_W_FROM_DH @ fk_dh(dh, q)[5]
        worst_p = max(worst_p, float(np.linalg.norm(tw[:3, 3] - td[:3, 3])))
        rf = td[:3, :3].T @ tw[:3, :3]
        if rot_fix is None:
            rot_fix = rf
        worst_r = max(worst_r, float(np.abs(rf - rot_fix).max()))
    assert worst_p < 1e-9 and worst_r < 1e-9, (worst_p, worst_r)

    # --- overall dimensions --------------------------------------------------------------------------------------
    allp = np.vstack([seg_pts[s] for s in SEGMENTS])
    base_r = float(np.max(np.hypot(seg_pts["base"][:, 0], seg_pts["base"][:, 1])))
    w0f, t0 = fk_webots(dh, [0.0] * 6)
    reach = float(math.hypot(-dh["a2"] - dh["a3"], dh["d4"]))       # J2 axis -> wrist 3 axis (UR datasheet reach)
    dims = dict(base_diameter_m=round(2 * base_r, 4), step_pose_height_m=round(float(allp[:, 2].max()), 4),
                reach_j2_to_wrist_m=round(-dh["a2"] - dh["a3"] + dh["d6"] * 0, 5),
                reach_j1_axis_to_flange_centre_m=round(float(math.hypot(t0[0, 3], t0[1, 3])), 5),
                reach_note="UR datasheet reach = distance from the J1/J2 axes to the centre of the wrist 3 "
                           "(|a2| + |a3| = %.4f m here, %.4f m including the lateral d4)" % (-dh["a2"] - dh["a3"], reach))
    meta = dict(
        arm=arm["name"], proto=arm["proto"], source=os.path.basename(step), notice=NOTICE, terms_file=TERMS_TXT,
        frame="Webots base frame (UR Base = DH base_link rotated by pi about z; z up, arm along +x at q = 0, "
              "shoulder offset along +y): x_w = -x_s, y_w = z_s, z_w = y_s (STEP mm -> m). Each OBJ is in the frame "
              "of its segment Solid (same layout as the Webots UR10e PROTO).",
        step_pose_rad=STEP_POSE, step_pose_note="UR upright pose (0, -90, 0, -90, 0, 0) deg read on the CAD (upper "
        "arm, forearm vertical, wrist 2 axis vertical, flange facing +y_w); q1 = 0 and q6 = 0 assumed",
        dh=dh, dh_source="universal-robots.com, DH parameters for calculations of kinematics and dynamics",
        step_vs_dh=dict(axes=axis_dev, flange_centre_mm=rnd(flange_dev.tolist(), 4), flange_pin_hole=pin),
        chain_check=dict(samples=500, worst_position_m=worst_p, worst_rotation=worst_r),
        toolslot_in_dh_flange_frame=[[round(float(x), 6) + 0.0 for x in row] for row in rot_fix],
        toolslot_note="toolSlot = DH tool flange frame rotated: y_toolSlot = z_flange (out of the flange)",
        limits=dict(position_rad=LIMITS["position"], velocity_rad_s=rnd(LIMITS["velocity"], 6),
                    torque_Nm=LIMITS["torque"],
                    sources="position, velocity: UR datasheet; torque: UR ROS2 description joint_limits.yaml"),
        physics=phys, physics_source="UR dynamic model (universal-robots.com DH page / UR ROS2 description "
                                     "physical_parameters.yaml); base mass 4 kg flagged uncertain by UR ROS2",
        datasheet=arm["datasheet"], dims=dims, tessellation=dict(TESS, cable=TESS_CABLE), palette=PALETTE,
        segments=seg_meta, files=files, total_triangles=sum(f["triangles"] for f in files.values()))
    with open(os.path.join(out_dir, arm_key + ".json"), "w") as fh:
        json.dump(meta, fh, indent=1, sort_keys=True)
        fh.write("\n")
    meta["arm_key"] = arm_key
    return meta


# ----------------------------------------------------------------------------------------------- PROTO
def f6(x):
    return num(float(x), 6)


def vec(v):
    return " ".join(f6(x) for x in v)


def rot_from_to(a, b):
    b = np.asarray(b, float) / np.linalg.norm(b)
    c = float(a @ b)
    ax = np.cross(a, b)
    s = float(np.linalg.norm(ax))
    if s < 1e-9:
        return (1.0, 0.0, 0.0, 0.0 if c > 0 else math.pi)
    ax /= s
    return (ax[0], ax[1], ax[2], math.atan2(s, c))


def shapes(meta, seg, ind):
    out = []
    for fn in meta["segments"][seg]["files"]:
        mat = meta["files"][fn]["appearance"]
        out.append("%sShape { appearance USE UR_%s geometry Mesh { url \"meshes/%s/%s\" } castShadows %s }"
                   % (ind, mat.upper(), meta["arm_key"], fn,
                      "TRUE" if meta["files"][fn]["cast_shadows"] else "FALSE"))
    return "\n".join(out)


def bounding(meta, seg, ind):
    parts = []
    for c in meta["segments"][seg]["bounding_cylinders"]:
        r = rot_from_to(np.array([0.0, 0.0, 1.0]), c["dir"])          # Webots R2025a Cylinder axis = local z
        parts.append("%s    Pose { translation %s rotation %s children [ Cylinder { height %s radius %s subdivision 20 } ] }"
                     % (ind, vec(c["centre"]), vec(r), f6(c["height"]), f6(c["radius"])))
    return "Group {\n%s  children [\n%s\n%s  ]\n%s}" % (ind, "\n".join(parts), ind, ind)


def physics(meta, seg, ind):
    p = meta["physics"][seg]
    txt = "Physics {\n%s  density -1\n%s  mass %s\n%s  centerOfMass [ %s ]\n" % (ind, ind, f6(p["mass"]), ind,
                                                                               vec(p["com"]))
    if p["inertia"]:
        txt += "%s  inertiaMatrix [ %s, %s ]\n" % (ind, vec(p["inertia"][:3]), vec(p["inertia"][3:]))
    return txt + "%s}" % ind


def write_proto(meta, root):
    arm = ARMS[meta["arm_key"]]
    dh = arm["dh"]
    names = SEGMENTS[1:]
    inner = None
    for k in range(5, -1, -1):
        ax, tr, rot = chain(dh)[k]
        ind = "      " + "    " * k
        children = [shapes(meta, names[k], ind + "      ")]
        if k == 5:
            children.append("%s      Pose {\n%s        translation 0 %s 0\n%s        children IS toolSlot\n%s      }"
                            % (ind, ind, f6(dh["d6"]), ind, ind))
        else:
            children.append(inner)
        axis = "0 0 1" if ax == "z" else "0 1 0"
        joint = """%(i)sHingeJoint {
%(i)s  jointParameters HingeJointParameters { axis %(axis)s anchor %(tr)s }
%(i)s  device [
%(i)s    RotationalMotor { name "%(j)s" maxVelocity %(v)s minPosition %(mn)s maxPosition %(mx)s maxTorque %(t)s }
%(i)s    PositionSensor { name "%(j)s_sensor" }
%(i)s  ]
%(i)s  endPoint Solid {
%(i)s    translation %(tr)s
%(i)s    rotation %(rot)s
%(i)s    children [
%(ch)s
%(i)s    ]
%(i)s    name "%(n)s_link"
%(i)s    boundingObject %(bo)s
%(i)s    physics %(ph)s
%(i)s  }
%(i)s}""" % dict(i=ind, axis=axis, tr=vec(tr), j=JOINTS[k], v=f6(LIMITS["velocity"][k]), mn=f6(-LIMITS["position"]),
                 mx=f6(LIMITS["position"]), t=f6(LIMITS["torque"][k]),
                 rot="0 1 0 %s" % f6(rot) if rot else "0 0 1 0", ch="\n".join(children), n=names[k],
                 bo=bounding(meta, names[k], ind + "    "), ph=physics(meta, names[k], ind + "    "))
        inner = joint
    body = shapes(meta, "base", "      ") + "\n" + inner
    used = set()

    def defs(m):                     # DEF each appearance on its first use
        k = m.group(1)
        if k in used:
            return m.group(0)
        used.add(k)
        v = PALETTE[k.lower()]
        return "appearance DEF UR_%s PBRAppearance { baseColor %s roughness %s metalness %s }" % (
            k, vec(v["color"]), f6(v["roughness"]), f6(v["metalness"]))
    body = re.sub(r"appearance USE UR_([A-Z]+)", defs, body)
    deg = [round(v / DEG) for v in LIMITS["velocity"]]
    txt = """#VRML_SIM R2025a utf8
# template language: javascript
# license: %(notice)s
# license url: https://www.universal-robots.com/legal/ (terms copied in meshes/%(key)s/%(terms)s)
# keywords: robot/arm
# Universal Robots %(name)s arm built from the official UR STEP (meshes: format conversion only, logos kept),
# generated by tools/ur_medium_to_proto.py (do not edit by hand).
# Same interface and frames as the Webots R2025a UR10e PROTO: base frame = UR Base frame (z up, arm stretched along
# +x at q = 0, shoulder offset along +y), toolSlot on the tool flange with +y out of the flange.
# Joints: "%(joints)s" (RotationalMotor) + "<name>_sensor" (PositionSensor). Zero pose and signs = UR convention.
# Kinematics: official UR DH (d1 %(d1)s, a2 %(a2)s, a3 %(a3)s, d4 %(d4)s, d5 %(d5)s, d6 %(d6)s m).
# Limits: +-360 deg all joints, speeds %(deg)s deg/s (UR datasheet); torques %(tq)s N.m (UR ROS2 description).
# Masses / centres of mass / inertias: UR dynamic model (DH page / UR ROS2 description).

PROTO %(proto)s [
  field SFVec3f    translation     0 0 0        # Is `Pose.translation`.
  field SFRotation rotation        0 0 1 0      # Is `Pose.rotation`.
  field SFString   name            "%(name)s"   # Is `Solid.name`.
  field SFString   controller      "<none>"     # Is `Robot.controller`.
  field MFString   controllerArgs  []           # Is `Robot.controllerArgs`.
  field SFString   window          "<generic>"  # Is `Robot.window`.
  field SFString   customData      ""           # Is `Robot.customData`.
  field SFBool     supervisor      FALSE        # Is `Robot.supervisor`.
  field SFBool     synchronization TRUE         # Is `Robot.synchronization`.
  field SFBool     selfCollision   FALSE        # Is `Robot.selfCollision`.
  field MFNode     toolSlot        []           # Extend the robot with new nodes at the tool flange (+y out of it).
  field SFBool     staticBase      TRUE         # Defines if the robot base should be pinned to the static environment.
]
{
  Robot {
    translation IS translation
    rotation IS rotation
    children [
%(body)s
    ]
    name IS name
    model "Universal Robots %(name)s"
    boundingObject %(base_bo)s
    %%< if (!fields.staticBase.value) { >%%
    physics Physics {
      density -1
      mass %(base_mass)s
      centerOfMass [ 0 0 0.04 ]
    }
    %%< } >%%
    controller IS controller
    controllerArgs IS controllerArgs
    window IS window
    customData IS customData
    supervisor IS supervisor
    synchronization IS synchronization
    selfCollision IS selfCollision
  }
}
""" % dict(notice=NOTICE, key=meta["arm_key"], terms=TERMS_TXT, name=arm["name"], proto=arm["proto"],
           joints='", "'.join(JOINTS), body=body, base_bo=bounding(meta, "base", "    "),
           base_mass=f6(arm["mass"]["base"]), deg="/".join(str(d) for d in deg),
           tq="/".join("%d" % t for t in LIMITS["torque"]), **{k: f6(v) for k, v in dh.items()})
    path = os.path.join(root, "protos", arm["proto"] + ".proto")
    with open(path, "w") as fh:
        fh.write(txt)
    return path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("arm", choices=sorted(ARMS))
    ap.add_argument("step")
    ap.add_argument("--root", default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    a = ap.parse_args()
    meta = convert(a.arm, a.step, a.root)
    p = write_proto(meta, a.root)
    print("%s -> %s" % (meta["arm"], p))
    print("  STEP vs DH: %s ; flange centre %s mm ; pin %s" % (
        ", ".join("%s %.3f mrad / %.3f mm" % (d["joint"], d["angle_mrad"], d["offset_mm"])
                  for d in meta["step_vs_dh"]["axes"]), meta["step_vs_dh"]["flange_centre_mm"],
        meta["step_vs_dh"]["flange_pin_hole"]))
    print("  physics valid: %s" % {k: v.get("inertia_valid") for k, v in meta["physics"].items()})
    print("  dims: %s ; datasheet %s" % (meta["dims"], meta["datasheet"]))
    print("  triangles: %d ; per segment: %s" % (meta["total_triangles"], {
        s: sum(meta["files"][f]["triangles"] for f in meta["segments"][s]["files"]) for s in SEGMENTS}))
    print("  files: %s" % {f: (v["triangles"], v["material"]) for f, v in meta["files"].items()})
    print("  bounding: %s" % {s: len(meta["segments"][s]["bounding_cylinders"]) for s in SEGMENTS})


if __name__ == "__main__":
    main()
