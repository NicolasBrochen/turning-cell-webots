#!/usr/bin/env python3
"""Universal Robots UR20 / UR30 (new-generation "large" arms): official STEP -> segment OBJ meshes + JSON + Webots PROTO.

    uv run --no-project --python 3.12 --with cadquery-ocp --with numpy --with scipy python -I \
        tools/ur_large_to_proto.py ur20 <UR20.step>        (writes protos/meshes/ur20/ and protos/UR20Cad.proto)
    uv run ... tools/ur_large_to_proto.py ur30 <UR30.step>

© 2023 Universal Robots A/S. Use hereof is subject to Universal Robots A/S' Terms and Conditions for Use of Graphical
Documentation. The terms (.txt next to the STEP) are copied into the mesh folder; meshes are a format conversion only
(re-tessellation, change of frame, no change of shape, logos kept).

STEP (read with OCP, mm): y up, base on y = 0, joint 1 axis = STEP y axis. The UR20 STEP is drawn in the UR "upright"
pose q = (0, -90, 0, -90, 0, 0) deg; the UR30 STEP is drawn in an arbitrary pose. The pose of each STEP is not assumed:
it is FITTED. Joint axes are read on the CAD (cylindrical faces of r >= 40 mm shared by the parts of two consecutive
segments = the joint bearing housings), and q1..q5 are solved by least squares so that the joint axes of the official
DH model coincide with them (residuals reported = DH vs STEP deviation); q5's 180 deg ambiguity is lifted with the
flange face centre, q6 with the flange dowel-pin hole (UR20 STEP taken as q6 = 0, see PIN_REF).
Webots base frame (= UR "Base" frame, the DH base_link rotated by pi about z, like the Webots UR10e PROTO):
x_w = x_s, y_w = -z_s, z_w = y_s (metres). In it, the UR20 STEP's joint 1 is at q1 = 0 (assumption, the base being
axisymmetric apart from the cable connector, which then points to -y).

Kinematic chain = the one of the Webots R2025a UR10e PROTO (same Solid rotations, joint axes and toolSlot frame:
+y out of the flange), with the official DH lengths of the arm. Joint signs / zero = UR convention (checked against
the DH model in the JSON). Deterministic: same input -> byte-identical output.
"""
import argparse
import json
import math
import os
import re
import shutil
import sys

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # python -I drops the script directory

from haas_to_meshes import collect_items, faces_of, face_area, num, read_step, rnd, tessellate  # noqa: E402
from OCP.BRepMesh import BRepMesh_IncrementalMesh                                                       # noqa: E402
from OCP.BRepAdaptor import BRepAdaptor_Surface                                                         # noqa: E402
from OCP.GeomAbs import GeomAbs_Cylinder                                                                 # noqa: E402
from ur_palette import PALETTE as UR_PALETTE, classify_faces, look   # noqa: E402

DIGITS = 6
SHADOW_MAX_TRIANGLES = 21845
NOTICE = ("© 2023 Universal Robots A/S. Use hereof is subject to Universal Robots A/S' Terms and Conditions for Use "
          "of Graphical Documentation.")
TERMS_TXT = "universal-robots.com_legal_terms_and_conditions_for_use_of_graphical_documentation.txt"
SEGMENTS = ["base", "shoulder", "upper_arm", "forearm", "wrist_1", "wrist_2", "wrist_3"]
JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
          "wrist_3_joint"]
# Sources:
#  DH: universal-robots.com "DH parameters for calculations of kinematics and dynamics" (UR20 / UR30), identical to
#      Universal_Robots_ROS2_Description config/<arm>/default_kinematics.yaml (UR, rolling branch).
#  Joint ranges and max speeds: UR20 / UR30 technical datasheets (universal-robots.com, "Updated November 2026"):
#      all joints +-360 deg; base, shoulder 120 deg/s, elbow 150 deg/s, wrists 210 deg/s.
#  Max torques: Universal_Robots_ROS2_Description config/<arm>/joint_limits.yaml (max_effort, N.m; the datasheets do
#      not give joint torques). The file gives the same values for UR20 and UR30.
#  Masses, centres of mass, inertia tensors: Universal_Robots_ROS2_Description config/<arm>/physical_parameters.yaml
#      (UR dynamic model; base mass 4 kg is flagged "might be incorrect" there, only used when staticBase is FALSE).
INERTIA_NOTE = ("inertia tensors of the source NOT used (Webots computes them from the boundingObject and the mass): "
                "the UR30 tensors of the source are a copy of the UR16e ones (identical but one ixy sign), and the UR20 "
                "upper-arm values look taken about the joint, not the centre of mass (29.6 kg x (0.339^2 + 0.210^2) "
                "= 4.71 ~ iyy 4.666)")
DEG = math.pi / 180.0
LIMITS = dict(position=2 * math.pi,
              velocity=[120 * DEG, 120 * DEG, 150 * DEG, 210 * DEG, 210 * DEG, 210 * DEG],
              torque=[738.0, 738.0, 433.0, 107.0, 107.0, 107.0])
PHYS_ROT = dict(shoulder=(math.pi / 2, 0, 0), upper_arm=(0, 0, 0), forearm=(0, 0, 0), wrist_1=(math.pi / 2, 0, 0),
                wrist_2=(-math.pi / 2, 0, 0), wrist_3=(0, 0, 0))
ARMS = {
    "ur20": dict(
        name="UR20", proto="UR20Cad",
        dh=dict(d1=0.2363, a2=-0.8620, a3=-0.7287, d4=0.2010, d5=0.1593, d6=0.1543),
        datasheet=dict(reach=1.750, footprint=0.245, weight=64.0, payload=20.0),
        parts={"C-2003903": "base", "1005866": "base", "C-2003904": "shoulder", "C-2003905": "upper_arm",
               "C-2003906": "forearm", "C-2003907": "wrist_1", "C-2003908": "wrist_2", "C-2006871": "wrist_3"},
        mass=dict(base=4.0, shoulder=16.343, upper_arm=29.632, forearm=7.879, wrist_1=3.054, wrist_2=3.126,
                  wrist_3=0.926),
        cog=dict(shoulder=(0.0, -0.0062, -0.061), upper_arm=(-0.3394, 0.0, 0.2098), forearm=(-0.4053, 0.0, 0.0604),
                 wrist_1=(0.0, -0.0393, -0.0026), wrist_2=(0.0, 0.0379, -0.0024), wrist_3=(0.0, 0.0, -0.0293)),
        inertia=dict(shoulder=(0.08866, -0.00011, -0.00011, 0.07632, 0.00720, 0.08418),
                     upper_arm=(0.14670, 0.00019, -0.05163, 4.66590, 0.00004, 4.63480),
                     forearm=(0.02612, -0.00005, -0.02898, 0.75763, -0.00001, 0.75327),
                     wrist_1=(0.00555, -0.00001, -0.00002, 0.00537, 0.00036, 0.00402),
                     wrist_2=(0.00586, -0.00001, -0.00002, 0.00578, -0.00037, 0.00427),
                     wrist_3=(0.00092, 0.0, 0.0, 0.00091, 0.0, 0.00117))),
    "ur30": dict(
        name="UR30", proto="UR30Cad",
        dh=dict(d1=0.2363, a2=-0.6370, a3=-0.5037, d4=0.2010, d5=0.1593, d6=0.1543),
        datasheet=dict(reach=1.300, footprint=0.245, weight=63.5, payload=30.0),
        parts={"C-2003903": "base", "1005866": "base", "C-2003904": "shoulder", "C-2007307": "upper_arm",
               "704-251-01_filled": "upper_arm", "C-2007308": "forearm", "704-250-01_filled": "forearm",
               "C-2003907": "wrist_1", "C-2003908": "wrist_2", "C-2007588": "wrist_3"},
        mass=dict(base=4.0, shoulder=16.343, upper_arm=28.542, forearm=7.156, wrist_1=3.054, wrist_2=3.126,
                  wrist_3=0.926),
        cog=dict(shoulder=(-0.0001, -0.0069, -0.06), upper_arm=(-0.2476, 0.0, 0.2103), forearm=(-0.278, 0.0, 0.0629),
                 wrist_1=(0.0, -0.0353, -0.0048), wrist_2=(0.0, 0.0341, -0.0046), wrist_3=(0.0, 0.0, -0.0293)),
        inertia=dict(shoulder=(0.03351, 0.00002, -0.00001, 0.03374, 0.00374, 0.02100),
                     upper_arm=(0.02796, -0.00010, -0.00720, 0.47558, 0.00003, 0.47635),
                     forearm=(0.01091, 0.00006, 0.01012, 0.12060, 0.00001, 0.11714),
                     wrist_1=(0.00609, -0.00001, 0.0, 0.00245, 0.00083, 0.00579),
                     wrist_2=(0.00389, 0.00001, 0.0, 0.00219, -0.00045, 0.00363),
                     wrist_3=(0.00117, 0.0, 0.0, 0.00118, 0.0, 0.00084))),
}
# Angle of the flange dowel-pin hole (r = 4.0 mm, on the 80 mm bolt circle) about the wrist_3 Solid y axis, measured
# on the UR20 STEP and taken as its q6 = 0 (assumption: the UR STEP is exported at q6 = 0).
PIN_REF_UR20 = 0.0      # radians; set from the UR20 run (printed)
TESS = dict(deflection=0.5, angle=0.6, min_area=4.0)     # mm, rad, mm^2 (smaller faces dropped: chamfers, tiny holes)
# Colours: the STEP has none; zones per face (tools/ur_palette.classify_faces), palette shared by all UR converters.
# UR20 / UR30 look (UR ROS2 description texture UR20_DIFF_8bit_2K.png, UR inspection plan "blue lids on all joints"):
# same zones and colours as the e-Series.
# Lids kept grey (housing colour, embossed UR logo): joint 1 on top of the shoulder and the outer end of joint 2 on
# the shoulder (UR ROS2 description, UR20 texture: no blue on the shoulder), joint 5 at the outer end of wrist 2 (UR20
# product photo ur20-2022-warm50-1x1-68pct-13): (segment, index of the joint in its [proximal, distal] axes).
GREY_LIDS = (("shoulder", 0), ("shoulder", 1), ("wrist_2", 1))
LID_DEPTH, LID_MARGIN = 1.4, 0.06   # x housing radius: the UR20/UR30 lids are deep, slightly bulging B-spline domes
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
    """Official UR DH model -> flange frame in the DH base (base_link) frame."""
    a = [0, dh["a2"], dh["a3"], 0, 0, 0]
    d = [dh["d1"], 0, 0, dh["d4"], dh["d5"], dh["d6"]]
    al = [math.pi / 2, 0, 0, math.pi / 2, -math.pi / 2, 0]
    m = np.eye(4)
    frames = []
    for i in range(6):
        m = m @ R("z", q[i]) @ T(z=d[i]) @ T(x=a[i]) @ R("x", al[i])
        frames.append(m)
    return frames


def fk_urdf(dh, q):
    """UR ROS2 description chain (default_kinematics.yaml: xyz + rpy per joint, rotation about local z) -> the 6 link
    frames (shoulder_link .. wrist_3_link) in base_link. The dynamic parameters are expressed in these frames."""
    rows = [((0, 0, dh["d1"]), (0, 0, 0)), ((0, 0, 0), (math.pi / 2, 0, 0)), ((dh["a2"], 0, 0), (0, 0, 0)),
            ((dh["a3"], 0, dh["d4"]), (0, 0, 0)), ((0, -dh["d5"], 0), (math.pi / 2, 0, 0)),
            ((0, dh["d6"], 0), (math.pi / 2, math.pi, math.pi))]
    m, out = np.eye(4), []
    for (xyz, (r, p, y)), qi in zip(rows, q):
        m = m @ T(*xyz) @ R("z", y) @ R("y", p) @ R("x", r) @ R("z", qi)
        out.append(m)
    return out


BASE_W_FROM_DH = R("z", math.pi)                   # Webots / UR "Base" frame = base_link rotated by pi about z
M_W_FROM_S = np.array([[1.0, 0, 0, 0], [0, 0, -1.0, 0], [0, 1.0, 0, 0], [0, 0, 0, 1.0]])   # STEP -> Webots (rot.)


def s2w(p_mm):
    p = np.asarray(p_mm, float) / 1000.0
    return M_W_FROM_S[:3, :3] @ p


# ----------------------------------------------------------------------------------------------- CAD analysis
def cylinders(shape, rmin=40.0):
    """Cylindrical faces of radius >= rmin grouped by axis line -> list of dict(dir, point (Webots m), r, area)."""
    groups = []
    for f in faces_of(shape):
        a = BRepAdaptor_Surface(f)
        if a.GetType() != GeomAbs_Cylinder or a.Cylinder().Radius() < rmin:
            continue
        ax = a.Cylinder().Axis()
        d = s2w((ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z())) * 1000.0
        d /= np.linalg.norm(d)
        i = int(np.argmax(np.abs(d)))
        if d[i] < 0:
            d = -d
        p = s2w((ax.Location().X(), ax.Location().Y(), ax.Location().Z()))
        p = p - d * float(p @ d)                       # point of the axis closest to the origin
        ar = face_area(f)
        for g in groups:
            if np.linalg.norm(np.cross(g["dir"], d)) < 1e-4 and np.linalg.norm(g["point"] - p) < 2e-4:
                g["area"] += ar
                g["r"] = max(g["r"], a.Cylinder().Radius() / 1000.0)
                g["faces"].append(f)
                break
        else:
            groups.append(dict(dir=d, point=p, r=a.Cylinder().Radius() / 1000.0, area=ar, faces=[f]))
    return groups


def same_line(g, h, ang=2e-3, dist=1e-3):
    return np.linalg.norm(np.cross(g["dir"], h["dir"])) < ang and \
        np.linalg.norm(np.cross(h["point"] - g["point"], g["dir"])) < dist


def line_residual(dpred, ppred, dobs, pobs):
    if dpred @ dobs < 0:
        dpred = -dpred
    return np.concatenate([np.cross(dpred, dobs), np.cross(pobs - ppred, dpred)])


# ----------------------------------------------------------------------------------------------- main conversion
def convert(arm_key, step, root):
    arm = ARMS[arm_key]
    dh = arm["dh"]
    out_dir = os.path.join(root, "protos", "meshes", arm_key)
    os.makedirs(out_dir, exist_ok=True)
    items = collect_items(read_step(step))
    seg_items = {s: [] for s in SEGMENTS}
    for it in items:
        nm = it["path"].split(" / ")[-1]
        assert nm in arm["parts"], "unknown part " + it["path"]
        seg_items[arm["parts"][nm]].append(it)
    for s in SEGMENTS:
        assert seg_items[s], "no part for segment " + s

    # --- joint axes on the CAD: housings shared by the parts of two consecutive segments
    cyl = {s: [g for it in seg_items[s] for g in cylinders(it["shape"])] for s in SEGMENTS}
    obs = []
    for k in range(6):
        a, b = SEGMENTS[k], SEGMENTS[k + 1]
        cand = [(g["area"] + h["area"], g, h) for g in cyl[a] for h in cyl[b] if same_line(g, h)]
        assert cand, "no shared axis between %s and %s" % (a, b)
        _, g, h = max(cand, key=lambda c: c[0])
        obs.append(dict(dir=g["dir"], point=g["point"], r_parent=g["r"], r_child=h["r"]))

    # flange: wrist_3 vertices projected on the joint 6 axis, end farthest from the joint 5 axis
    w3pts = np.array([s2w(np.array(p) * 1000.0) for it in seg_items["wrist_3"]
                      for T_, _ in tessellate(it["shape"], 1.0, 0.8) for t in T_ for p in t])
    d6, p6 = obs[5]["dir"], obs[5]["point"]
    t = (w3pts - p6) @ d6
    ends = [p6 + d6 * t.min(), p6 + d6 * t.max()]
    dist5 = [np.linalg.norm(np.cross(e - obs[4]["point"], obs[4]["dir"])) for e in ends]
    flange_obs = ends[int(np.argmax(dist5))]

    def residual(q5):
        frames, tool = fk_webots(dh, list(q5) + [0.0])
        res = []
        axes = [frames[k][:3, :3] @ np.array({"z": (0, 0, 1), "y": (0, 1, 0)}[chain(dh)[k][0]]) for k in range(6)]
        for k in range(6):
            ppred = frames[k][:3, 3]
            res.append(line_residual(axes[k], ppred, obs[k]["dir"], obs[k]["point"]))
        res.append(tool[:3, 3] - flange_obs)
        return np.concatenate(res)

    best = None
    for q1 in np.linspace(-math.pi, math.pi, 4, endpoint=False):
        for q2 in np.linspace(-math.pi, math.pi, 4, endpoint=False):
            for q3 in np.linspace(-math.pi, math.pi, 4, endpoint=False):
                for q4 in np.linspace(-math.pi, math.pi, 4, endpoint=False):
                    for q5 in (-math.pi / 2, math.pi / 2):
                        r = least_squares(residual, [q1, q2, q3, q4, q5], xtol=1e-14, ftol=1e-14, gtol=1e-14)
                        if best is None or r.cost < best.cost - 1e-15:
                            best = r
    qfit = [((x + math.pi) % (2 * math.pi)) - math.pi for x in best.x]
    qfit = [0.0 if abs(x) < 1e-9 else x for x in qfit]

    # q6 from the dowel-pin hole of the flange (r = 4.0 mm, axis parallel to joint 6)
    frames0, _ = fk_webots(dh, qfit + [0.0])
    pins = []
    for it in seg_items["wrist_3"]:
        for f in faces_of(it["shape"]):
            a = BRepAdaptor_Surface(f)
            if a.GetType() == GeomAbs_Cylinder and abs(a.Cylinder().Radius() - 4.0) < 0.01:
                ax = a.Cylinder().Axis()
                d = s2w((ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z())) * 1000.0
                if abs(abs(d @ d6) - 1) < 1e-3:
                    pins.append(s2w((ax.Location().X(), ax.Location().Y(), ax.Location().Z())))
    assert len(pins) >= 1, "dowel pin hole not found"
    pin = pins[0]
    v = np.linalg.inv(frames0[5]) @ np.append(pin, 1.0)
    pin_angle = math.atan2(v[0], v[2])            # angle about the wrist_3 Solid y axis
    q6 = pin_angle - PIN_REF_UR20
    q6 = ((q6 + math.pi) % (2 * math.pi)) - math.pi
    if arm_key == "ur20":
        q6 = 0.0                                     # reference (assumption: UR20 STEP at q6 = 0)
    q_step = qfit + [q6]
    frames, tool = fk_webots(dh, q_step)
    res = residual(qfit)
    axis_dev = []
    for k in range(6):
        r6 = res[6 * k:6 * k + 6]
        axis_dev.append(dict(joint=JOINTS[k], angle_mrad=round(float(np.linalg.norm(r6[:3])) * 1000, 3),
                             offset_mm=round(float(np.linalg.norm(r6[3:])) * 1000, 3),
                             housing_radius_mm=[round(obs[k]["r_parent"] * 1000, 1), round(obs[k]["r_child"] * 1000, 1)]))
    flange_dev_mm = round(float(np.linalg.norm(res[36:39])) * 1000, 3)

    # --- direct measurements on the CAD (distances between the measured joint axes)
    def axis_dist(i, j):
        return float(np.linalg.norm(np.cross(obs[j]["point"] - obs[i]["point"], obs[i]["dir"])))
    measured = dict(
        d1=round(float(obs[1]["point"] @ np.array([0, 0, 1.0]) if abs(obs[1]["dir"][2]) < 1e-6 else float("nan")), 5),
        L2_axis2_to_axis3=round(axis_dist(1, 2), 5), L3_axis3_to_axis4=round(axis_dist(2, 3), 5),
        d5_axis4_to_axis6=round(axis_dist(3, 5), 5) if np.linalg.norm(np.cross(obs[3]["dir"], obs[5]["dir"])) < 1e-6
        else "n/a (q5 != 0 in the STEP)",
        d6_axis5_to_flange=round(float(np.linalg.norm(np.cross(flange_obs - obs[4]["point"], obs[4]["dir"]))), 5))

    # --- meshes, per segment and material, in the segment (Solid) frame
    inv = {"base": np.eye(4)}
    for k, s in enumerate(SEGMENTS[1:]):
        inv[s] = np.linalg.inv(frames[k])
    # tessellation first, in the original order (face index as colour), then zones read on these triangles
    # (tools/ur_palette.classify_faces, STEP mm): segment k turns about joint k and carries joint k + 1
    all_items = [(s, it) for s in SEGMENTS for it in seg_items[s]]
    tess = [tessellate_faces(it["shape"], list(range(sum(1 for _ in faces_of(it["shape"]))))) for _, it in all_items]
    nodes = []
    for (_, it), ts in zip(all_items, tess):
        P = [np.zeros((0, 3))] * sum(1 for _ in faces_of(it["shape"]))
        for tris, k in ts:
            P[k] = np.array([p for t, _ in tris for p in t]) * 1000.0
        nodes.append(P)
    M_S = M_W_FROM_S[:3, :3].T                               # Webots base -> STEP (proper rotation)
    zones = classify_faces(
        [it["shape"] for _, it in all_items], [s for s, _ in all_items],
        [part_material(it, s) for s, it in all_items], nodes,
        {s: [(M_S @ obs[j]["point"] * 1000.0, M_S @ obs[j]["dir"])
             for j in ([0] if k == 0 else [5] if k == 6 else [k - 1, k])] for k, s in enumerate(SEGMENTS)},
        tube_segs=("upper_arm", "forearm"), no_cap_segs=("base",), grey_lids=GREY_LIDS,
        lid_depth=LID_DEPTH, lid_margin=LID_MARGIN)
    for (s, it), z in zip(all_items, zones):          # dark ring on top of the base (cylinders of r > 100 mm)
        if s == "base":
            for k, f in enumerate(faces_of(it["shape"])):
                a = BRepAdaptor_Surface(f)
                if z[k] == "body" and a.GetType() == GeomAbs_Cylinder and a.Cylinder().Radius() > 100:
                    z[k] = "seal"
    per_item = {id(it): [(tris, z[k]) for tris, k in ts] for (_, it), ts, z in zip(all_items, tess, zones)}
    files, seg_meta = {}, {}
    total = 0
    for s in SEGMENTS:
        Mx = inv[s] @ np.vstack([np.hstack([M_W_FROM_S[:3, :3] / 1000.0, np.zeros((3, 1))]), [0, 0, 0, 1]])
        Rn = inv[s][:3, :3] @ M_W_FROM_S[:3, :3]
        by_mat = {}
        for it in seg_items[s]:
            for tris, mat in per_item[id(it)]:
                by_mat.setdefault(mat, []).extend(tris)
        names = []
        for mat in sorted(by_mat):
            tris = by_mat[mat]
            chunks = [tris[i:i + SHADOW_MAX_TRIANGLES] for i in range(0, len(tris), SHADOW_MAX_TRIANGLES)]
            for ci, ch in enumerate(chunks):
                name = "%s_%s_%s%s.obj" % (arm_key, s, mat, "_%d" % (ci + 1) if len(chunks) > 1 else "")
                nfaces, nv, lo, hi = write_obj(os.path.join(out_dir, name), ch, Mx, Rn,
                                               "%s %s (%s) - %s" % (arm["name"], s, mat, NOTICE))
                total += nfaces
                files[name] = dict(segment=s, material=mat, appearance=look(s == "base", mat),
                                   triangles=nfaces, vertices=nv, bbox=[rnd(lo), rnd(hi)],
                                   cast_shadows=nfaces <= SHADOW_MAX_TRIANGLES,
                                   bytes=os.path.getsize(os.path.join(out_dir, name)))
                names.append(name)
        # bounding cylinders (segment frame)
        SV = np.array([(Mx @ np.array([p[0] * 1000.0, p[1] * 1000.0, p[2] * 1000.0, 1.0]))[:3]
                       for tris in by_mat.values() for t, _ in tris for p in t])
        bo = []
        for it in seg_items[s]:
            for g in cylinders(it["shape"]):
                if g["area"] < 3000e0:
                    continue
                d = inv[s][:3, :3] @ g["dir"]
                p = (inv[s] @ np.append(g["point"], 1.0))[:3]
                rel = SV - p                          # extent: segment vertices within r + 3 mm of the axis
                ta = rel @ d
                near = np.linalg.norm(rel - np.outer(ta, d), axis=1) < g["r"] + 0.003
                t0, t1 = float(ta[near].min()), float(ta[near].max())
                c = dict(dir=d, point=p, r=g["r"], t0=t0, t1=t1)
                for e in bo:
                    if same_line(e, c, 1e-3, 2e-3):
                        e["r"] = max(e["r"], c["r"])
                        sh = float((c["point"] - e["point"]) @ e["dir"]) * (1 if c["dir"] @ e["dir"] > 0 else -1)
                        e["t0"], e["t1"] = min(e["t0"], sh + min(c["t0"], c["t1"])), max(e["t1"], sh + max(c["t0"], c["t1"]))
                        break
                else:
                    bo.append(c)
        bo_out = []
        for e in sorted(bo, key=lambda e: -(e["t1"] - e["t0"]) * e["r"]):
            if e["t1"] - e["t0"] < 0.01:
                continue
            centre = e["point"] + e["dir"] * (e["t0"] + e["t1"]) / 2
            bo_out.append(dict(centre=rnd(centre.tolist(), 5), dir=rnd(e["dir"].tolist(), 6), radius=round(e["r"], 4),
                               height=round(e["t1"] - e["t0"], 4)))
        allv = [files[n]["bbox"] for n in names]
        seg_meta[s] = dict(files=names, parts=sorted({it["path"] for it in seg_items[s]}),
                           bbox=[rnd([min(b[0][i] for b in allv) for i in range(3)]),
                                 rnd([max(b[1][i] for b in allv) for i in range(3)])],
                           bounding_cylinders=bo_out[:3])

    # --- physics: UR dynamic parameters (DH link frames) -> Solid frames
    dhf = fk_urdf(dh, [0.0] * 6)
    w0, _ = fk_webots(dh, [0.0] * 6)
    phys = {"base": dict(mass=arm["mass"]["base"], com=[0.0, 0.0, 0.03], inertia=None)}
    for k, s in enumerate(SEGMENTS[1:]):
        rr, pp, yy = PHYS_ROT[s]
        Rrpy = (R("z", yy) @ R("y", pp) @ R("x", rr))[:3, :3]
        A = np.linalg.inv(w0[k]) @ BASE_W_FROM_DH @ dhf[k]
        com = (A @ np.append(arm["cog"][s], 1.0))[:3]
        ixx, ixy, ixz, iyy, iyz, izz = arm["inertia"][s]
        I = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
        Rt = A[:3, :3] @ Rrpy
        Iw = Rt @ I @ Rt.T
        ev = np.linalg.eigvalsh(Iw)
        valid = bool(ev.min() > 0 and ev[0] + ev[1] >= ev[2] - 1e-9)
        lo, hi = seg_meta[s]["bbox"]
        assert all(lo[i] - 0.005 <= com[i] <= hi[i] + 0.005 for i in range(3)), "CoM of %s outside its mesh" % s
        phys[s] = dict(mass=arm["mass"][s], com=rnd(com.tolist(), 5),
                       inertia_source_not_used=[round(float(x), 6) for x in
                                                (Iw[0, 0], Iw[1, 1], Iw[2, 2], Iw[0, 1], Iw[0, 2], Iw[1, 2])],
                       inertia_valid=valid)

    # --- checks: Webots chain == DH model (flange position and orientation), random joint values
    rng = np.random.default_rng(1)
    worst, rot_fix = 0.0, None
    for _ in range(200):
        q = rng.uniform(-math.pi, math.pi, 6)
        _, tw = fk_webots(dh, q)
        td = BASE_W_FROM_DH @ fk_dh(dh, q)[5]
        tu = BASE_W_FROM_DH @ fk_urdf(dh, q)[5]
        worst = max(worst, float(np.linalg.norm(tw[:3, 3] - td[:3, 3])), float(np.abs(tu - td).max()))
        rf = td[:3, :3].T @ tw[:3, :3]
        if rot_fix is None:
            rot_fix = rf
        worst = max(worst, float(np.abs(rf - rot_fix).max()))
    assert worst < 1e-9, "Webots chain differs from the DH model: %g" % worst

    # outer dimensions
    base_b = seg_meta["base"]["bbox"]
    j0, t0 = fk_webots(dh, [0.0] * 6)
    reach_dh = math.hypot(-dh["a2"] - dh["a3"], dh["d4"])
    meta = dict(
        arm=arm["name"], source=os.path.basename(step), notice=NOTICE, terms=TERMS_TXT,
        frame="Webots base frame = UR Base frame (DH base_link rotated by pi about z), z up, metres; STEP mm -> "
              "x_w = x_s, y_w = -z_s, z_w = y_s; each OBJ is expressed in its segment Solid frame (UR10e PROTO layout)",
        dh=dh, dh_alpha=[math.pi / 2, 0, 0, math.pi / 2, -math.pi / 2, 0],
        step_pose_deg=[round(math.degrees(x), 4) for x in q_step], pin_angle=round(pin_angle, 6),
        step_pose_note="q1..q5 fitted on the joint housings of the STEP (least squares), q6 from the flange dowel pin "
                       "(UR20 STEP = q6 0 by assumption); UR20 q1 = 0 by assumption (Webots base frame choice)",
        step_vs_dh=dict(axes=axis_dev, flange_centre_mm=flange_dev_mm, fit_cost=float(best.cost)),
        measured_on_step_m=measured,
        chain_vs_dh_max_error=worst,
        toolslot_in_dh_flange_frame=[[round(float(x), 6) + 0.0 for x in row] for row in rot_fix],
        limits=dict(position_rad=[-LIMITS["position"], LIMITS["position"]], velocity_rad_s=rnd(LIMITS["velocity"], 6),
                    torque_Nm=LIMITS["torque"], source="datasheet (ranges, speeds); UR ROS2 description joint_limits.yaml "
                    "(torques)"),
        physics=phys,
        physics_source="Universal_Robots_ROS2_Description physical_parameters.yaml (UR dynamic model): masses and "
                       "centres of mass (URDF link frames, ur_macro.xacro <inertial>) transformed into the Solid frames; "
                       + INERTIA_NOTE,
        datasheet=arm["datasheet"],
        dims=dict(base_diameter=round(base_b[1][0] - base_b[0][0], 4), reach_dh=round(reach_dh + 0.0, 4),
                  reach_a2_a3_d6=round(-dh["a2"] - dh["a3"] + dh["d6"], 4),
                  flange_at_zero=rnd(t0[:3, 3].tolist(), 5)),
        tessellation=TESS, segments=seg_meta, files=files, total_triangles=total)
    with open(os.path.join(out_dir, arm_key + ".json"), "w") as fh:
        json.dump(meta, fh, indent=1, ensure_ascii=False)
        fh.write("\n")
    shutil.copyfile(os.path.join(os.path.dirname(step), TERMS_TXT), os.path.join(out_dir, TERMS_TXT))
    return meta


def tessellate_faces(shape, mats):
    """haas_to_meshes.tessellate (normals smoothed inside each face) with one material per face, called face by
    face (independent of tessellate's face_colours lookup; same triangles either way)."""
    BRepMesh_IncrementalMesh(shape, TESS["deflection"], False, TESS["angle"], True)
    out = []
    for f, mat in zip(list(faces_of(shape)), mats):
        if face_area(f) < TESS["min_area"]:
            continue
        for tris, _ in tessellate(f, TESS["deflection"], TESS["angle"], normals=True):
            out.append((tris, mat))
    return out


def part_material(it, seg):
    """Solid-level material: base cable connector, tool flange (wrist 3); the other solids are split per face."""
    if it["path"].split(" / ")[-1] == "1005866":
        return "connector"
    return "flange" if seg == "wrist_3" else "body"


def write_obj(path, tris, Mx, Rn, header):
    vid, V, NV, F = {}, [], [], []
    for t, nn in tris:
        idx = []
        for p, n in zip(t, nn):
            q = Mx @ np.array([p[0] * 1000.0, p[1] * 1000.0, p[2] * 1000.0, 1.0])
            v = tuple(round(float(c), DIGITS) + 0.0 for c in q[:3])
            nr = Rn @ np.array(n)
            nr = tuple(round(float(c), 3) + 0.0 for c in nr)
            if (v, nr) not in vid:
                vid[(v, nr)] = len(V)
                V.append(v)
                NV.append(nr)
            idx.append(vid[(v, nr)])
        if len({V[k] for k in idx}) == 3:
            F.append(idx)
    with open(path, "w") as fh:
        fh.write("# %s\n# metres, segment Solid frame; generated by tools/ur_large_to_proto.py\n" % header)
        for v in V:
            fh.write("v %s %s %s\n" % tuple(num(x, DIGITS) for x in v))
        for n in NV:
            fh.write("vn %s %s %s\n" % tuple(num(x, 3) for x in n))
        for f in F:
            fh.write("f %d//%d %d//%d %d//%d\n" % (f[0] + 1, f[0] + 1, f[1] + 1, f[1] + 1, f[2] + 1, f[2] + 1))
    lo = [min(v[i] for v in V) for i in range(3)]
    hi = [max(v[i] for v in V) for i in range(3)]
    return len(F), len(V), lo, hi


# ----------------------------------------------------------------------------------------------- PROTO
def f6(x):
    return num(float(x), 6)


def vec(v):
    return " ".join(f6(x) for x in v)


def rot_z_to(d):
    """Webots rotation (axis angle) taking the local z axis (axis of a Webots R2025a Cylinder) -> d."""
    return rot_from_to(np.array([0.0, 0.0, 1.0]), np.asarray(d, float))


def rot_from_to(a, b):
    b = b / np.linalg.norm(b)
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
        out.append("%sShape {\n%s  appearance USE UR_%s\n%s  geometry Mesh { url \"meshes/%s/%s\" }\n%s  castShadows %s\n%s}"
                   % (ind, ind, mat.upper(), ind, meta["arm_key"], fn, ind,
                      "TRUE" if meta["files"][fn]["cast_shadows"] else "FALSE", ind))
    return "\n".join(out)


def bounding(meta, seg, ind):
    cs = meta["segments"][seg]["bounding_cylinders"]
    parts = []
    for c in cs:
        r = rot_z_to(c["dir"])
        parts.append("%s  Pose { translation %s rotation %s children [ Cylinder { height %s radius %s subdivision 16 } ] }"
                     % (ind, vec(c["centre"]), vec(r), f6(c["height"]), f6(c["radius"])))
    return "Group {\n%s  children [\n%s\n%s  ]\n%s}" % (ind, "\n".join("  " + x for x in parts), ind, ind)


def physics(meta, seg, ind):
    p = meta["physics"][seg]
    s = "Physics {\n%s  density -1\n%s  mass %s\n%s  centerOfMass [ %s ]\n" % (ind, ind, f6(p["mass"]), ind,
                                                                            vec(p["com"]))
    # no inertiaMatrix: Webots derives it from the boundingObject scaled to `mass` (like the Webots UR10e PROTO), see
    # INERTIA_NOTE
    return s + ind + "}"


def write_proto(meta, root):
    arm = ARMS[meta["arm_key"]]
    dh = arm["dh"]
    ch = chain(dh)
    L = LIMITS
    names = ["shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link"]
    axis_vec = {"z": "0 0 1", "y": "0 1 0"}
    apps = []
    for k, v in PALETTE.items():
        apps.append("DEF UR_%s PBRAppearance { baseColor %s roughness %s metalness %s }"
                    % (k.upper(), vec(v["color"]), f6(v["roughness"]), f6(v["metalness"])))
    # nested joints, built from the inside out
    inner = None
    for k in range(5, -1, -1):
        ind = "  " * (3 + 2 * k)
        ax, tr, rot = ch[k]
        seg = SEGMENTS[k + 1]
        children = [shapes(meta, seg, ind + "    ")]
        if k == 5:
            children.append("%s    Pose {\n%s      translation 0 %s 0\n%s      children IS toolSlot\n%s    }"
                            % (ind, ind, f6(dh["d6"]), ind, ind))
        if inner:
            children.append(inner)
        if k == 0:
            # appearances are DEFed in the first Shape of the base (see below)
            pass
        joint = (
            "%sHingeJoint {\n"
            "%s  jointParameters HingeJointParameters {\n%s    axis %s\n%s    anchor %s\n%s  }\n"
            "%s  device [\n"
            "%s    RotationalMotor {\n%s      name \"%s\"\n%s      maxVelocity %s\n%s      minPosition %s\n"
            "%s      maxPosition %s\n%s      maxTorque %s\n%s    }\n"
            "%s    PositionSensor { name \"%s_sensor\" }\n"
            "%s  ]\n"
            "%s  endPoint Solid {\n%s    translation %s\n%s%s    children [\n%s\n%s    ]\n%s    name \"%s\"\n"
            "%s    boundingObject %s\n%s    physics %s\n%s  }\n%s}") % (
            ind, ind, ind, axis_vec[ax], ind, vec(tr), ind,
            ind, ind, ind, JOINTS[k], ind, f6(L["velocity"][k]), ind, f6(-L["position"]), ind, f6(L["position"]),
            ind, f6(L["torque"][k]), ind,
            ind, JOINTS[k], ind,
            ind, ind, vec(tr), ind,
            ("%s    rotation 0 1 0 %s\n" % (ind, f6(rot))) if rot else "",
            "\n".join(children), ind, ind, names[k],
            ind, bounding(meta, seg, ind + "    "), ind, physics(meta, seg, ind + "    "), ind, ind)
        inner = joint
    base_shapes = shapes(meta, "base", "      ")
    # DEF the appearances on first use: an invisible-free trick = a Group with no geometry is not allowed, so the
    # first Shape of each material carries the DEF.
    used = set()

    def defs(txt):
        def rep(m):
            k = m.group(1)
            if k in used:
                return m.group(0)
            used.add(k)
            v = PALETTE[k.lower()]
            return "appearance DEF UR_%s PBRAppearance { baseColor %s roughness %s metalness %s }" % (
                k, vec(v["color"]), f6(v["roughness"]), f6(v["metalness"]))
        return re.sub(r"appearance USE UR_([A-Z]+)", rep, txt)

    body = defs(base_shapes + "\n" + inner)
    bc = meta["segments"]["base"]["bounding_cylinders"]
    txt = """#VRML_SIM R2025a utf8
# template language: javascript
# license: %(notice)s
# license url: https://www.universal-robots.com/legal/ (terms copied in meshes/%(key)s/%(terms)s)
# keywords: robot/arm
# Universal Robots %(name)s arm built from the official UR STEP (meshes: format conversion only, logos kept),
# generated by tools/ur_large_to_proto.py (do not edit by hand).
# Same interface and frames as the Webots R2025a UR10e PROTO: base frame = UR Base frame (z up, arm stretched along
# +x at q = 0, shoulder offset along +y), toolSlot on the tool flange with +y out of the flange.
# Joints: "%(joints)s" (RotationalMotor) + "<name>_sensor" (PositionSensor). Zero pose and signs = UR convention.
# Kinematics: official UR DH (d1 %(d1)s, a2 %(a2)s, a3 %(a3)s, d4 %(d4)s, d5 %(d5)s, d6 %(d6)s m).
# Limits: +-360 deg all joints, speeds 120/120/150/210/210/210 deg/s (UR datasheet); torques 738/738/433/107/107/107
# N.m (UR ROS2 description). Masses / centres of mass: UR dynamic model (UR ROS2 description); inertia from the\n# boundingObject (source tensors unreliable, see the JSON).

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
      centerOfMass [ 0 0 0.03 ]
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
           base_mass=f6(arm["mass"]["base"]), **{k: f6(v) for k, v in dh.items()})
    assert bc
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
    meta["arm_key"] = a.arm
    p = write_proto(meta, a.root)
    print("%s: STEP pose (deg) %s ; pin angle %.6f rad" % (meta["arm"], meta["step_pose_deg"], meta["pin_angle"]))
    print("  STEP vs DH: %s ; flange centre %.3f mm" % (
        ", ".join("%s %.3f mrad / %.3f mm" % (d["joint"], d["angle_mrad"], d["offset_mm"])
                  for d in meta["step_vs_dh"]["axes"]), meta["step_vs_dh"]["flange_centre_mm"]))
    print("  measured on STEP: %s" % meta["measured_on_step_m"])
    print("  physics: %s" % {k: (v["com"], v.get("inertia_valid")) for k, v in meta["physics"].items()})
    print("  dims: %s, datasheet %s" % (meta["dims"], meta["datasheet"]))
    print("  triangles: %d in %d files -> %s" % (meta["total_triangles"], len(meta["files"]), p))
    for s in SEGMENTS:
        print("   %-9s %s bbox %s bo %s" % (s, sum(meta["files"][f]["triangles"] for f in meta["segments"][s]["files"]),
                                           meta["segments"][s]["bbox"], meta["segments"][s]["bounding_cylinders"]))


if __name__ == "__main__":
    main()
