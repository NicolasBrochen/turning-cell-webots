#!/usr/bin/env python3
"""Rollon CTU160-1S linear axis (7th axis for UR cobots) STEP -> grouped OBJ meshes + JSON + Webots PROTO.

    uv run --no-project --python 3.12 --with cadquery-ocp python -I tools/rollon_ctu_to_proto.py \
        ~/CAD/rollon/CTU160-1S-05304-H-UR10-16.step protos/meshes/rollon_ctu --proto protos/RollonCTU.proto

CAD data: Rollon S.p.A. (Timken), file CTU160-1S-05304-H-UR10-16.step (SolidWorks 2025 AP214 export, no licence
notice in the file). Rollon distributes its CAD models through its website / TraceParts; their terms of use apply to
the CAD data and to the meshes derived from it (format conversion only: re-tessellation, change of frame).

Assembly (OCP, mm; STEP frame: y up, y = 0 = floor, rail axis along -z, drive head (motor) at z ~ 0):
  CTU160_1S_D162RxxxxxyR_GD16C4R    RS160 profile (+ 2 guide rails + belt), drive head, idler head,
                                    GD16C4R carriage, 3 proximity sensors (2 at the drive end, 1 at the idler end)
  Lift Kit-UR10 & UR16              riser plate under the UR base (moves with the carriage)
  RS120_Carriage Distribution Blk   (moves with the carriage)
  EC Mounting Bkt                   energy-chain bracket on the carriage (moves)
  RS160_EC Profile _Without/_With Air Connection   tray + energy chain fused in one solid, two variants drawn on top
                                    of each other: the "without air" one is kept (no pneumatic brake option), the
                                    chain is cut away (it is rebuilt procedurally and animated, see below)
  EC Support Bkt x9, Leveling Feet x10 (anchor bolts below the floor dropped), Motor & Gearbox, Cabin Box (Rollon
  electrical cabinet, on the floor beyond the drive head).
The CAD carriage pose is the +x end of the 4500 mm stroke (flag over the idler-end proximity sensor).

Rail frame (written, metres; origin on the floor at the centre of the rail length, x = rail axis towards the idler
head, z up, y = +x_step side = energy chain, motor and cabinet side):
  x = (-z_s - 2582) / 1000,  y = -x_s / 1000,  z = y_s / 1000      (proper rotation, winding kept)
Groups: "static" (origin = rail origin), "carriage" (origin = robot mounting point: centre of the top face of the
lift kit, carriage at joint position 0 = centred on the rail). Energy chain: link meshes (two alternating plate
widths, as real inner / outer links) and end connectors, laid out by the PROTO / controllers/ctu_demo/ctu_chain.py.
Deterministic: same input -> byte-identical output.
"""
import argparse
import json
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # python -I drops the script directory

from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut                        # noqa: E402
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox                    # noqa: E402
from OCP.gp import gp_Pnt                                          # noqa: E402

from haas_to_meshes import (_unit, bbox_mm, collect_items, face_area, faces_of, num, read_step, rnd,   # noqa: E402
                            tessellate)

ATTRIBUTION = "CAD data: Rollon S.p.A. (Timken)"
LICENCE = ("no licence notice in the STEP file; Rollon CAD models are distributed through rollon.com / TraceParts "
           "under their terms of use - meshes = format conversion only, keep the attribution, ask Rollon before "
           "redistributing them")
FILE_PREFIX = "ctu_"
DIGITS = 5
SHADOW_MAX_TRIANGLES = 21845                   # Webots casts no shadow for meshes above this (65535 / 3)
DEFLECTION_MM, ANGLE_RAD = 0.3, 0.35
MIN_DIAG_MM = 4.0

# ---------------------------------------------------------------------------------------------- frame
S0 = 2582.0                                    # mid-length of the axis along s = -z_s (heads: s = -70 .. 5234)


def to_rail(p):                                # p in STEP metres -> rail frame metres
    return ((-p[2] * 1000.0 - S0) / 1000.0, -p[0], p[1])


def n_to_rail(n):
    return (-n[2], -n[0], n[1])


# ---------------------------------------------------------------------------------------------- measured data (mm)
LIFT_TOP_Y = 215.0                             # top face of the lift kit (robot mounting face)
CARRIAGE_S_CAD = 4832.0                        # carriage / lift-kit centre in the CAD pose (s = -z_s)
FLAG_S_CAD = 4659.75                           # proximity flag (L bracket on the carriage, 15.5 mm long)
SENSORS_S = {"drive_limit": 163.0, "home": 193.0, "idler_limit": 4661.0}   # proximity sensor axes
SENSOR_Y = 97.0                                # sensor axis x_s = -97 -> y = +0.097; sensing face y_s = 125.6
BUMPER_DRIVE_S, BUMPER_IDLER_S = 95.5, 5068.5  # rubber stops on the heads (faces towards the carriage)
CARRIAGE_HALF = 214.0                          # carriage end faces: centre -/+ 214 mm
STROKE = 4.5                                   # ordered useful stroke (m), +-2.25 about the rail centre
# energy chain (measured on the fused tray + chain solid)
CHAIN_X_S = (-264.3, -173.3)                   # chain width (x_s) -> y 0.1733 .. 0.2643
CHAIN_LOW_Y = (48.5, 98.5)                     # lower strand bottom / top (y_s)
CHAIN_UP_Y = (248.5, 298.5)                    # upper strand
LOOP_C_Y, LOOP_R = 173.5, 100.0                # loop centre height, centreline bend radius (inner 75, outer 125)
LOOP_C_S_CAD = 4777.0
FIXED_END_S = (292.0, 327.0, 352.0)            # fixed connector (stepped) -> chain links from s = 352
MOVING_END_S_CAD = (4637.0, 4677.0, 4702.0)    # moving connector on the carriage bracket -> links from s = 4702
CHAIN_PITCH = 0.050                            # simplified links (assumed pitch)

# ---------------------------------------------------------------------------------------------- palette
PALETTE = {
    "alu":     (0.80, 0.81, 0.82),             # anodised aluminium: profile, lift kit, tray, brackets
    "steel":   (0.70, 0.71, 0.73),             # guide rails, levelling feet, screws
    "grey":    (0.53, 0.53, 0.53),             # heads, carriage, gearbox (CAD colour 0.527)
    "dark":    (0.22, 0.22, 0.23),             # sensor bodies, servo motor
    "black":   (0.05, 0.05, 0.05),             # belt, rubber stops, labels, energy chain
    "white":   (0.92, 0.92, 0.92),             # carriage label
    "yellow":  (0.95, 0.80, 0.10),             # sensor LEDs
    "cabinet": (0.84, 0.85, 0.84),             # electrical cabinet (light grey)
}
DEFAULT_XCAF = [(0.591, 0.638, 0.855), (0.591, 0.638, 0.847)]
CAD_COLOURS = {(0.527, 0.527, 0.527): "grey", (0.051, 0.051, 0.051): "black", (1.0, 1.0, 1.0): "white",
               (0.0, 0.0, 0.0): "black", (0.216, 0.216, 0.216): "dark", (1.0, 1.0, 0.0): "yellow",
               (0.807, 0.753, 0.638): "alu", (0.565, 0.533, 0.503): "alu"}

# (regex on the item path, group or "drop", material or None = CAD colours, fallback material, min face area mm2,
#  deflection mm or None, angle rad or None). Small dense parts (threads, knurls) get a coarser tessellation.
RULES = [
    (r"EC Profile _With Air Connection", "drop", None, None, 0, None, None),
    (r"EC Profile _Without Air Connection", "static", "alu", "alu", 0, None, None),
    (r"_RS160_Profile_Profile", "static", "profile", "alu", 0, None, None),     # per solid: profile / rails / belt
    (r"_RS160_(Drive|Idler) Head", "static", "head", "grey", 0, 0.5, 0.5),    # per solid: rubber stops in black
    (r"_GD16C4R$", "carriage", None, "grey", 0.5, 0.4, 0.5),
    (r"_Proximity", "static", None, "dark", 2.0, 1.0, 0.9),
    (r"Lift Kit", "carriage", None, "alu", 0, None, None),
    (r"Carriage Distribution Blk", "carriage", None, "alu", 1.0, 0.8, 0.8),
    (r"EC Mounting Bkt", "carriage", "alu", "alu", 0, None, None),
    (r"EC Support Bkt", "static", "alu", "alu", 0, None, None),
    (r"Leveling Feet", "static", "steel", "steel", 2.0, 0.8, 0.8),
    (r"Motor & Gearbox", "static", "motor", "grey", 0, 0.6, 0.6),
    (r"Cabin Box", "cabinet", "cabinet", "cabinet", 0, 0.6, 0.6),
    (r".*", "static", None, "grey", 0, None, None),
]


def classify(path):
    for rx, grp, mat, fb, amin, defl, ang in RULES:
        if re.search(rx, path):
            return grp, mat, fb, amin, defl or DEFLECTION_MM, ang or ANGLE_RAD
    raise AssertionError(path)


def solid_material(kind, lo, hi):
    """Materials of multi-solid parts whose solids all carry the SolidWorks default colour."""
    if kind == "profile":
        if hi[1] - lo[1] < 5.0:
            return "black"                                       # toothed belt (50 x 4.5 mm strip)
        if hi[0] - lo[0] < 25.0:
            return "steel"                                       # guide rails
        return "alu"
    if kind == "head":
        return "black" if max(h - l for h, l in zip(hi, lo)) < 16.0 else "grey"   # rubber stop / head
    if kind == "motor":
        if lo[0] < -221.0 and hi[0] < -221.0:
            return "dark"                                        # servo motor body
        if hi[0] - lo[0] < 10.0:
            return "steel"                                       # screws
        return "grey"                                            # gearbox, adapter flange
    return kind


def face_material(fc, item_col, fallback):
    for c in (fc, item_col):
        if c is not None and c not in DEFAULT_XCAF:
            if c in CAD_COLOURS:
                return CAD_COLOURS[c]
            return min(PALETTE, key=lambda k: sum((a - b) ** 2 for a, b in zip(PALETTE[k], c)))
    return fallback


# ---------------------------------------------------------------------------------------------- chain layout
def chain_params():
    """Energy chain constants in the rail frame (also used by the PROTO template and ctu_chain.py)."""
    xF = (FIXED_END_S[2] - S0) / 1000.0                          # first link (fixed end), x
    xm0 = (MOVING_END_S_CAD[2] - CARRIAGE_S_CAD) / 1000.0        # last link end relative to the carriage centre
    R = LOOP_R / 1000.0
    xl_cad = (LOOP_C_S_CAD - S0) / 1000.0
    q_cad = (CARRIAGE_S_CAD - S0) / 1000.0
    length = (xl_cad - xF) + math.pi * R + (xl_cad - (q_cad + xm0))      # centreline length of the links
    k0 = length - math.pi * R
    return dict(
        x_fixed=round(xF, 4), x_moving_rel=round(xm0, 4), loop_radius=R, length=round(length, 5), k0=round(k0, 5),
        y=round(-(CHAIN_X_S[0] + CHAIN_X_S[1]) / 2000.0, 4), width=round((CHAIN_X_S[1] - CHAIN_X_S[0]) / 1000.0, 4),
        height=round((CHAIN_LOW_Y[1] - CHAIN_LOW_Y[0]) / 1000.0, 4),
        z_lower=round((CHAIN_LOW_Y[0] + CHAIN_LOW_Y[1]) / 2000.0, 4),
        z_upper=round((CHAIN_UP_Y[0] + CHAIN_UP_Y[1]) / 2000.0, 4), z_loop=LOOP_C_Y / 1000.0,
        pitch=CHAIN_PITCH, loop_links=7,
        note="loop centre x_l = (x_fixed + q + x_moving_rel + k0) / 2 (half the carriage speed); lower strand links "
             "x_fixed + i*pitch are static, upper strand links (q + x_moving_rel + j*pitch) move with the carriage; "
             "a link is shown when it starts before x_l - pitch (the loop body carries a stub link on each strand "
             "from x_l - pitch to x_l, slightly larger, that hides the overlap), otherwise parked 3 m below")


def chain_counts(cp, qmax):
    """Number of lower / upper links needed over the whole mechanical travel [-qmax, qmax]."""
    xl_max = (cp["x_fixed"] + qmax + cp["x_moving_rel"] + cp["k0"]) / 2
    n_low = int(math.ceil((xl_max - cp["pitch"] - cp["x_fixed"]) / cp["pitch"]))
    u_max = (cp["x_fixed"] - (-qmax + cp["x_moving_rel"]) + cp["k0"]) / 2
    n_up = int(math.ceil((u_max - cp["pitch"]) / cp["pitch"]))
    return n_low, n_up


def box_tris(lo, hi):
    """12 outward triangles of an axis-aligned box, with flat normals."""
    x0, y0, z0 = lo
    x1, y1, z1 = hi
    quads = [((x0, y0, z0), (x0, y1, z0), (x1, y1, z0), (x1, y0, z0)),     # -z
             ((x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)),     # +z
             ((x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)),     # -y
             ((x0, y1, z0), (x0, y1, z1), (x1, y1, z1), (x1, y1, z0)),     # +y
             ((x0, y0, z0), (x0, y0, z1), (x0, y1, z1), (x0, y1, z0)),     # -x
             ((x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1))]     # +x
    out = []
    for q in quads:
        out += flat([q[0], q[1], q[2]]) + flat([q[0], q[2], q[3]])
    return out


def flat(t):
    u = [t[1][j] - t[0][j] for j in range(3)]
    v = [t[2][j] - t[0][j] for j in range(3)]
    n = _unit((u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]))
    return [(tuple(t), (n, n, n))]


def prism_y(profile, y0, y1):
    """Prism along y of a convex x-z polygon (counter-clockwise seen from +y)."""
    out = []
    n = len(profile)
    a = [(x, y1, z) for x, z in profile]                       # +y cap
    b = [(x, y0, z) for x, z in profile]                       # -y cap
    for k in range(1, n - 1):
        out += flat([a[0], a[k + 1], a[k]])
        out += flat([b[0], b[k], b[k + 1]])
    for k in range(n):
        k2 = (k + 1) % n
        out += flat([b[k], a[k], a[k2]]) + flat([b[k], a[k2], b[k2]])
    return out


def link_tris(cp, inset=0.0, scale=1.0):
    """One simplified chain link centred on the origin: x along the chain, z = outer side of the bend (up on the lower
    strand), y across. Two octagonal side plates + two cross bars; inset narrows the plates (alternating links)."""
    p, h, w = cp["pitch"], cp["height"], cp["width"]
    L, t, c = (p - 0.003) / 2, 0.007, 0.008
    hh = h / 2
    prof = [(-L + c, -hh), (L - c, -hh), (L, -hh + c), (L, hh - c), (L - c, hh), (-L + c, hh), (-L, hh - c),
            (-L, -hh + c)]
    yo = w / 2 - inset
    tris = prism_y(prof, yo - t, yo) + prism_y(prof, -yo, -yo + t)
    for zc in (hh - 0.003, -hh + 0.003):
        tris += box_tris((-0.007, -yo + t, zc - 0.003), (0.007, yo - t, zc + 0.003))
    if scale != 1.0:
        tris = [(tuple(tuple(v * scale for v in pt) for pt in tri), nn) for tri, nn in tris]
    return tris


# ---------------------------------------------------------------------------------------------- OBJ writer
def write_obj(path, tris, origin, header):
    vid, V, NV, F = {}, [], [], []
    for t, nn in tris:
        idx = []
        for pt, n in zip(t, nn):
            v = tuple(round(pt[i] - origin[i], DIGITS) + 0.0 for i in range(3))
            nr = tuple(round(n[i], 3) + 0.0 for i in range(3))
            if (v, nr) not in vid:
                vid[(v, nr)] = len(V)
                V.append(v)
                NV.append(nr)
            idx.append(vid[(v, nr)])
        if len({V[k] for k in idx}) == 3:
            F.append(idx)
    with open(path, "w") as fh:
        fh.write("# %s\n# %s; metres\n" % (ATTRIBUTION, header))
        for v in V:
            fh.write("v %s %s %s\n" % tuple(num(x, DIGITS) for x in v))
        for n in NV:
            fh.write("vn %s %s %s\n" % tuple(num(x, 3) for x in n))
        for f in F:
            fh.write("f %d//%d %d//%d %d//%d\n" % (f[0] + 1, f[0] + 1, f[1] + 1, f[1] + 1, f[2] + 1, f[2] + 1))
    lo = [min(v[i] for v in V) for i in range(3)]
    hi = [max(v[i] for v in V) for i in range(3)]
    return dict(triangles=len(F), vertices=len(V), bbox=[rnd(lo), rnd(hi)], bytes=os.path.getsize(path))


# ---------------------------------------------------------------------------------------------- conversion
def convert(step, out_dir):
    doc = read_step(step)
    items = collect_items(doc)
    buckets, dropped, kept = {}, [], []
    tray_cut = None
    for it in items:
        path = it["path"]
        grp, mat, fb, amin, defl, ang = classify(path)
        lo, hi = bbox_mm(it["shape"])
        diag = math.dist(lo, hi)
        if grp == "drop":
            dropped.append((path, "alternative variant (with air connection, not ordered)"))
            continue
        if hi[1] <= 0.5:
            dropped.append((path, "below the floor (anchor bolt)"))
            continue
        if diag < MIN_DIAG_MM:
            dropped.append((path, "tiny (bbox diagonal %.1f mm)" % diag))
            continue
        shape = it["shape"]
        fcols = it["face_colours"]
        if re.search(r"EC Profile _Without Air", path) and hi[2] - lo[2] > 1000:
            box = BRepPrimAPI_MakeBox(gp_Pnt(CHAIN_X_S[0] - 0.1, CHAIN_LOW_Y[0], -5100.0),
                                      gp_Pnt(CHAIN_X_S[1] + 0.1, 400.0, -100.0)).Shape()
            cut = BRepAlgoAPI_Cut(shape, box)
            cut.Build()
            assert cut.IsDone()
            shape = cut.Shape()
            fcols = None                                           # face order changed; all default colour anyway
            tray_cut = [rnd(v, 1) for v in bbox_mm(shape)]
        if mat in ("profile", "head", "motor"):
            mat = solid_material(mat, lo, hi)
        kept.append(path)
        for tl, fc in tessellate(shape, defl, ang, face_colours=fcols, min_area=amin, normals=True):
            m = mat if mat is not None else face_material(fc, it["colour"], fb)
            key = (grp, m)
            for t, nn in tl:
                buckets.setdefault(key, []).append((tuple(to_rail(p) for p in t), tuple(n_to_rail(n) for n in nn)))

    cp = chain_params()
    q_cad = (CARRIAGE_S_CAD - S0) / 1000.0
    car_origin = (q_cad, 0.0, LIFT_TOP_Y / 1000.0)               # robot mounting point in the CAD pose
    origins = {"static": (0.0, 0.0, 0.0), "cabinet": (0.0, 0.0, 0.0), "carriage": car_origin}

    # energy chain end connectors (procedural, stepped like the CAD ones)
    y0, y1 = cp["y"] - cp["width"] / 2, cp["y"] + cp["width"] / 2
    xs = [(s - S0) / 1000.0 for s in FIXED_END_S]
    zl = CHAIN_LOW_Y[0] / 1000.0
    fixed_end = (box_tris((xs[0], y0, zl), (xs[1], y1, zl + 0.010)) +
                 box_tris((xs[1], y0, zl), (xs[2], y1, zl + 0.025)))
    xm = [(s - CARRIAGE_S_CAD) / 1000.0 + q_cad for s in MOVING_END_S_CAD]
    zu = CHAIN_UP_Y[0] / 1000.0
    moving_end = (box_tris((xm[0], y0, zu), (xm[1], y1, zu + 0.010)) +
                  box_tris((xm[1], y0, zu), (xm[2], y1, zu + 0.025)))
    buckets.setdefault(("static", "chain"), []).extend(fixed_end)
    buckets.setdefault(("carriage", "chain"), []).extend(moving_end)

    files, total = {}, 0
    for (grp, mat) in sorted(buckets):
        tris = buckets[(grp, mat)]
        parts = [tris[i:i + SHADOW_MAX_TRIANGLES] for i in range(0, len(tris), SHADOW_MAX_TRIANGLES)]
        for k, part in enumerate(parts):
            name = FILE_PREFIX + grp + "_" + mat + ("_%d" % (k + 1) if len(parts) > 1 else "") + ".obj"
            info = write_obj(os.path.join(out_dir, name), part, origins[grp],
                             "Rollon CTU160-1S - group %s, %s, %s group frame" % (grp, mat, grp))
            info.update(group=grp, material=mat, colour=list(PALETTE.get(mat, PALETTE["black"])))
            files[name] = info
            total += info["triangles"]
    links = {}
    for name, tris in (("link_a", link_tris(cp)), ("link_b", link_tris(cp, inset=0.0015)),
                       ("link_stub", link_tris(cp, scale=1.03))):
        fn = FILE_PREFIX + "chain_" + name + ".obj"
        info = write_obj(os.path.join(out_dir, fn), tris, (0.0, 0.0, 0.0),
                         "Rollon CTU160-1S energy chain, simplified %s (procedural), link frame" % name)
        info.update(group="chain link", material="chain")
        files[fn] = info
        links[name] = fn
    return dict(files=files, total_triangles=total, dropped=dropped, kept=sorted(set(kept)), chain=cp,
                tray_bbox_mm_after_cut=tray_cut, q_cad=q_cad, links=links)


def key_positions(cp):
    qs = {k: round((s + (CARRIAGE_S_CAD - FLAG_S_CAD) - S0) / 1000.0, 5) for k, s in SENSORS_S.items()}
    mech = [round((BUMPER_DRIVE_S + CARRIAGE_HALF - S0) / 1000.0, 4), round((BUMPER_IDLER_S - CARRIAGE_HALF - S0) / 1000.0, 4)]
    n_low, n_up = chain_counts(cp, max(-mech[0], mech[1]))
    return dict(
        joint="rail motor: SliderJoint along +x, position = x of the carriage centre (lift-kit centre) on the rail; "
              "0 = carriage centred on the rail = middle of the mechanical travel",
        stroke=STROKE, motor_limits=[-STROKE / 2, STROKE / 2],
        mechanical_stops=mech, mechanical_travel=round(mech[1] - mech[0], 4),
        margin_to_stops=[round(-STROKE / 2 - mech[0], 4), round(mech[1] - STROKE / 2, 4)],
        sensors_x={k: round((s - S0) / 1000.0, 4) for k, s in SENSORS_S.items()},
        sensors_y=SENSOR_Y / 1000.0, sensor_face_z=0.1256,
        carriage_flag_rel_x=round((FLAG_S_CAD - CARRIAGE_S_CAD) / 1000.0, 5), flag_length=0.0155,
        sensor_trigger_q=qs,
        sensor_note="joint position at which the carriage flag is centred over each sensor; the M12 sensors "
                    "(D 12 mm) see the 15.5 mm flag over ~ +-14 mm around these values",
        cad_pose_q=round((CARRIAGE_S_CAD - S0) / 1000.0, 4),
        robot_mount=dict(z=LIFT_TOP_Y / 1000.0, frame="carriage origin = centre of the lift-kit top face, "
                         "x along the rail, z up", bolt_pattern="4 x D 8.3 mm (M8) on PCD 170 mm at 45 deg "
                         "(UR e-series base: 4 x M8 on D 170) + 2 x D 8 mm dowel holes at (x -0.010, y +-0.060)",
                         mark="orientation groove at y = -0.090 (x_s = +90)", lift_kit="190 x 190 x 50 mm",
                         carriage_top_z=0.165),
        overall_length=round((5234.0 + 70.0) / 1000.0, 4), heads_x=[-2.652, 2.652],
        profile_x=[round((78.0 - S0) / 1000, 4), round((5086.0 - S0) / 1000, 4)], profile_section="160 x 117 mm",
        profile_z=[0.023, 0.140], feet_z=[0.0, 0.057], chain_links=dict(lower=n_low, upper=n_up),
        rollon_dynamics=dict(max_speed=1.5, max_acceleration=3.0,
                             source="Rollon Cobot Transfer Unit leaflet 2022-09 (CTU range, 'optimized for UR': "
                                    "V = 1.5 m/s, A = 3 m/s2); stroke 500 mm steps, max 5500 mm"),
    )


# ---------------------------------------------------------------------------------------------- PROTO
def write_proto(path, conv, kp):
    cp = conv["chain"]
    f = conv["files"]
    mats = {"alu": "roughness 0.35 metalness 0.6", "steel": "roughness 0.3 metalness 0.8",
            "grey": "roughness 0.45 metalness 0.3", "dark": "roughness 0.5 metalness 0.1",
            "black": "roughness 0.7 metalness 0", "white": "roughness 0.5 metalness 0",
            "yellow": "roughness 0.4 metalness 0", "cabinet": "roughness 0.5 metalness 0",
            "chain": "roughness 0.65 metalness 0"}
    colours = dict(PALETTE, chain=(0.07, 0.07, 0.075))
    defined = set()

    def shape(fn, mat, cast=True):
        d = "CTU_" + mat.upper()
        if d in defined:
            app = "USE " + d
        else:
            defined.add(d)
            app = "DEF %s PBRAppearance { baseColor %s %s }" % (d, " ".join("%g" % c for c in colours[mat]), mats[mat])
        return ('Shape { appearance %s geometry Mesh { url "meshes/rollon_ctu/%s" } castShadows %s }'
                % (app, fn, "TRUE" if cast else "FALSE"))

    def shapes(grp, indent):
        return "\n".join(indent + shape(fn, f[fn]["material"]) for fn in sorted(f) if f[fn]["group"] == grp)

    static_txt, cabinet_txt = shapes("static", "      "), shapes("cabinet", "        ")
    n_low, n_up = kp["chain_links"]["lower"], kp["chain_links"]["upper"]
    p = cp["pitch"]
    zl, zu, zc, R, yc = cp["z_lower"], cp["z_upper"], cp["z_loop"], cp["loop_radius"], cp["y"]
    mount_z = kp["robot_mount"]["z"]
    assert "CTU_CHAIN" in defined                                # static chain connector came first
    link_def = ('DEF CTU_LINK_A Shape { appearance USE CTU_CHAIN geometry Mesh { url "meshes/rollon_ctu/%s" } '
                'castShadows TRUE }' % conv["links"]["link_a"])
    link_b_def = ('DEF CTU_LINK_B Shape { appearance USE CTU_CHAIN geometry Mesh { url "meshes/rollon_ctu/%s" } '
                  'castShadows TRUE }' % conv["links"]["link_b"])
    stub_def = ('Shape { appearance USE CTU_CHAIN geometry Mesh { url "meshes/rollon_ctu/%s" } castShadows TRUE }'
                % conv["links"]["link_stub"])

    def link_shape(k):
        nonlocal link_def, link_b_def
        if k % 2 == 0:
            s, link_def = link_def, "USE CTU_LINK_A"
        else:
            s, link_b_def = link_b_def, "USE CTU_LINK_B"
        return s

    lines = []
    # lower strand: static links with a park joint
    for i in range(n_low):
        x = cp["x_fixed"] + (i + 0.5) * p
        lines.append('      DEF CTU_LOW_%02d SliderJoint { jointParameters JointParameters { axis 0 0 1 position %%<= low(%d) >%% } '
                     'endPoint Solid { translation %s %s %%<= %s + low(%d) >%% name "chain lower %02d" children [ %s ] } }'
                     % (i, i, num(x, 5), num(yc, 4), num(zl, 4), i, i, link_shape(i)))
    low_txt = "\n".join(lines)
    lines = []
    for j in range(n_up):
        x = cp["x_moving_rel"] + (j + 0.5) * p
        lines.append('          DEF CTU_UP_%02d SliderJoint { jointParameters JointParameters { axis 0 0 1 position %%<= up(%d) >%% } '
                     'endPoint Solid { translation %s %s %%<= %s + up(%d) >%% name "chain upper %02d" children [ %s ] } }'
                     % (j, j, num(x, 5), num(yc, 4), num(zu - mount_z, 4), j, j, link_shape(j + 1)))
    up_txt = "\n".join(lines)
    lines = []
    nl = cp["loop_links"]
    for k in range(nl):
        phi = (k + 0.5) * math.pi / nl
        lines.append('              Pose { translation %s 0 %s rotation 0 -1 0 %s children [ %s ] }'
                     % (num(R * math.sin(phi), 5), num(-R * math.cos(phi), 5), num(phi, 5), link_shape(k)))
    lines.append('              Pose { translation %s 0 %s children [ DEF CTU_STUB %s ] }' % (num(-p / 2, 4), num(-R, 4), stub_def))
    lines.append('              Pose { translation %s 0 %s children [ USE CTU_STUB ] }' % (num(-p / 2, 4), num(R, 4)))
    loop_txt = "\n".join(lines)

    q0 = cp["k0"] + cp["x_fixed"] + cp["x_moving_rel"]
    txt = PROTO_TEMPLATE % dict(
        attribution=ATTRIBUTION, licence=LICENCE, stroke_mm=STROKE * 1000, lo=num(-STROKE / 2, 4), hi=num(STROKE / 2, 4),
        mech_lo=num(kp["mechanical_stops"][0], 4), mech_hi=num(kp["mechanical_stops"][1], 4),
        sens=", ".join("%s %+.4f" % (k, v) for k, v in sorted(kp["sensor_trigger_q"].items())),
        mount_z=num(mount_z, 4), static=static_txt, cabinet=cabinet_txt,
        carriage=shapes("carriage", "          "), xF=num(cp["x_fixed"], 4), xm0=num(cp["x_moving_rel"], 4),
        k0=num(cp["k0"], 5), pitch=num(p, 4), n_low=n_low, n_up=n_up, low=low_txt, up=up_txt, loop=loop_txt,
        loop_x0=num(q0 / 2, 5), yc=num(yc, 4), zc=num(zc, 4), half=num(STROKE / 2, 4),
        chain_len=num(cp["length"], 4), R=num(R, 3))
    with open(path, "w") as fh:
        fh.write(txt)


PROTO_TEMPLATE = r"""#VRML_SIM R2025a utf8
# template language: javascript
# license: %(attribution)s - %(licence)s
# Rollon CTU160-1S Cobot Transfer Unit (belt-driven 7th axis for UR cobots, horizontal, UR10/UR16 lift kit), total
# length 5304 mm, generated by tools/rollon_ctu_to_proto.py from the Rollon STEP CTU160-1S-05304-H-UR10-16 (meshes:
# format conversion only; energy chain links and end connectors procedural). Do not edit by hand.
# Frame: origin on the floor at the centre of the rail length, x = rail axis (drive head + motor at -x, idler head at
# +x), z up; the energy chain, the motor and the electrical cabinet are on the +y side. Root Robot without physics
# (fixed to the world); all moving bodies are kinematic.
# Devices:
#   "rail motor"  LinearMotor of the carriage, position = x of the carriage centre, 0 = carriage centred on the rail
#                 (middle of the travel); limits [%(lo)s, %(hi)s] m = ordered stroke %(stroke_mm)g mm; mechanical
#                 stops (rubber stops of the heads) at [%(mech_lo)s, %(mech_hi)s] m. maxVelocity 1.5 m/s and
#                 acceleration 3 m/s2 = Rollon CTU data (leaflet 2022-09, "optimized for UR").
#   "rail sensor" PositionSensor of the carriage.
# Proximity sensors (CAD positions, not simulated as devices): carriage flag centred over them at joint positions
#   %(sens)s m.
# robotSlot: children of the carriage, frame = centre of the top face of the lift kit (z = %(mount_z)s m above the
#   floor), x along the rail, z up: put the UR base there (UR10e/UR12e/UR16e: 4 x M8 on D 170 at 45 deg). A Robot
#   placed there (e.g. UR12eCad) is a nested robot with its own controller.
# Energy chain (simplified links, pitch %(pitch)s m, length %(chain_len)s m, bend radius %(R)s m): fixed end at
#   x = %(xF)s, moving end on the carriage bracket. The real lower strand lies still in the tray, the upper strand
#   moves with the carriage and the loop runs at half speed: x_loop = (%(xF)s + q + %(xm0)s + %(k0)s) / 2.
#   Built exactly like that: lower links static (DEF CTU_LOW_ii), upper links on the carriage (DEF CTU_UP_jj), loop
#   (7 links + one stub link per strand) on DEF CTU_LOOP_JOINT (SliderJoint along x, position = q / 2). A link is
#   shown (park joint 0) when it starts before x_loop - pitch, otherwise parked 3 m below (park joint -3).
#   The template lays the chain out for railPosition; while the carriage moves, a supervisor must call
#   controllers/ctu_demo/ctu_chain.py (CtuChain.update(q), one setJointPosition per changed link) - see ctu_demo.

PROTO RollonCTU [
  field SFVec3f    translation     0 0 0
  field SFRotation rotation        0 0 1 0
  field SFString   name            "Rollon CTU"
  field SFString   controller      "<none>"
  field MFString   controllerArgs  []
  field SFString   customData      ""
  field SFBool     supervisor      FALSE
  field SFFloat    railPosition    0       # initial carriage position, m, in [%(lo)s, %(hi)s]
  field SFBool     cabinet         TRUE    # Rollon electrical cabinet on the floor beyond the drive head
  field MFNode     robotSlot       []      # nodes on the carriage (frame: centre of the lift-kit top face)
]
{
  %%<
    const half = %(half)s;
    const q = Math.min(half, Math.max(-half, fields.railPosition.value));
    const P = %(pitch)s, XF = %(xF)s, XM0 = %(xm0)s, K0 = %(k0)s;
    const xl = (XF + q + XM0 + K0) / 2;                // loop centre
    function low(i) { return (XF + i * P < xl - P) ? 0 : -3; }
    function up(j) { return (q + XM0 + j * P < xl - P) ? 0 : -3; }
  >%%
  Robot {
    translation IS translation
    rotation IS rotation
    name IS name
    model "Rollon CTU160-1S"
    controller IS controller
    controllerArgs IS controllerArgs
    customData IS customData
    supervisor IS supervisor
    children [
%(static)s
      %%< if (fields.cabinet.value) { >%%
      Pose {
        children [
%(cabinet)s
        ]
      }
      %%< } >%%
%(low)s
      DEF CTU_LOOP_JOINT SliderJoint {
        jointParameters JointParameters { axis 1 0 0 position %%<= q / 2 >%% }
        endPoint Solid {
          translation %%<= %(loop_x0)s + q / 2 >%% %(yc)s %(zc)s
          name "chain loop"
          children [
%(loop)s
          ]
        }
      }
      DEF CTU_RAIL_JOINT SliderJoint {
        jointParameters JointParameters { axis 1 0 0 position %%<= q >%% }
        device [
          LinearMotor { name "rail motor" maxVelocity 1.5 acceleration 3 minPosition %(lo)s maxPosition %(hi)s maxForce 5000 }
          PositionSensor { name "rail sensor" }
        ]
        endPoint Solid {
          translation %%<= q >%% 0 %(mount_z)s
          name "carriage"
          children [
%(carriage)s
%(up)s
            Pose { children IS robotSlot }
          ]
        }
      }
    ]
  }
}
"""


# ---------------------------------------------------------------------------------------------- control image
def control_image(out_dir, conv, kp, png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    def load(fn):
        V, F = [], []
        for ln in open(os.path.join(out_dir, fn)):
            if ln.startswith("v "):
                V.append([float(x) for x in ln.split()[1:]])
            elif ln.startswith("f "):
                F.append([int(x.split("//")[0]) - 1 for x in ln.split()[1:]])
        return V, F
    meshes = {fn: load(fn) for fn in conv["files"] if conv["files"][fn]["group"] in ("static", "carriage", "cabinet")}
    cp = conv["chain"]
    fig, axs = plt.subplots(4, 1, figsize=(18, 16))
    for ax, (q, title) in zip(axs[:3], ((-STROKE / 2, "q = -2.25 (drive end)"), (0.0, "q = 0"),
                                         (STROKE / 2, "q = +2.25 (idler end)"))):
        for fn, (V, F) in meshes.items():
            info = conv["files"][fn]
            off = (q, 0.0, kp["robot_mount"]["z"]) if info["group"] == "carriage" else (0, 0, 0)
            xs = [V[k][0] + off[0] for fc in F for k in fc[:1]]
            zs = [V[k][2] + off[2] for fc in F for k in fc[:1]]
            ax.scatter(xs, zs, s=0.05, color=info["colour"] if info["material"] != "alu" else (0.6, 0.6, 0.65))
        xl = (cp["x_fixed"] + q + cp["x_moving_rel"] + cp["k0"]) / 2
        t = [i / 50 * math.pi for i in range(51)]
        ax.plot([cp["x_fixed"], xl], [cp["z_lower"]] * 2, "k-", lw=3)
        ax.plot([q + cp["x_moving_rel"], xl], [cp["z_upper"]] * 2, "k-", lw=3)
        ax.plot([xl + cp["loop_radius"] * math.sin(a) for a in t],
                [cp["z_loop"] - cp["loop_radius"] * math.cos(a) for a in t], "k-", lw=3)
        for k, v in kp["sensors_x"].items():
            ax.axvline(v, color="orange", lw=0.6)
        ax.set_title("side view (x-z), " + title)
        ax.set_aspect("equal")
        ax.set_xlim(-3.2, 2.8)
        ax.set_ylim(-0.05, 0.7)
    ax = axs[3]
    for fn, (V, F) in meshes.items():
        info = conv["files"][fn]
        off = (kp["cad_pose_q"], 0.0, 0) if info["group"] == "carriage" else (0, 0, 0)
        ax.scatter([V[fc[0]][0] + off[0] for fc in F], [V[fc[0]][1] for fc in F], s=0.05, color=info["colour"])
    ax.set_title("top view (x-y), CAD pose")
    ax.set_aspect("equal")
    ax.set_xlim(-3.2, 2.8)
    fig.tight_layout()
    fig.savefig(png, dpi=90)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("step")
    ap.add_argument("out_dir")
    ap.add_argument("--proto", help="also write the Webots PROTO (expects out_dir = <proto dir>/meshes/rollon_ctu)")
    ap.add_argument("--png", help="control image (matplotlib)")
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    conv = convert(args.step, args.out_dir)
    kp = key_positions(conv["chain"])
    meta = dict(attribution=ATTRIBUTION, licence=LICENCE, source=os.path.basename(args.step), units="metres",
                frame="rail frame: origin on the floor at the centre of the rail length, x = rail axis towards the "
                      "idler head, y towards the energy chain / motor / cabinet side, z up; x = (-z_s - 2582 mm), "
                      "y = -x_s, z = y_s",
                groups=dict(static=dict(origin=[0, 0, 0]),
                            cabinet=dict(origin=[0, 0, 0], note="Rollon electrical cabinet, optional in the PROTO"),
                            carriage=dict(origin_in_cad_pose=[kp["cad_pose_q"], 0.0, kp["robot_mount"]["z"]],
                                          axis=[1, 0, 0], note="origin = robot mounting point; joint position q puts "
                                          "it at (q, 0, %.3f)" % kp["robot_mount"]["z"])),
                key_positions=kp, chain=conv["chain"], tray_bbox_mm_after_cut=conv["tray_bbox_mm_after_cut"],
                files=conv["files"], total_triangles=conv["total_triangles"],
                dropped=[dict(path=p, reason=r) for p, r in conv["dropped"]], kept_parts=conv["kept"],
                parameters=dict(deflection_mm=DEFLECTION_MM, angle_rad=ANGLE_RAD, min_diag_mm=MIN_DIAG_MM))
    with open(os.path.join(args.out_dir, "rollon_ctu.json"), "w") as fh:
        json.dump(meta, fh, indent=1, sort_keys=True)
    if args.proto:
        write_proto(args.proto, conv, kp)
    if args.png:
        control_image(args.out_dir, conv, kp, args.png)
    for fn, f in sorted(conv["files"].items()):
        print("  %-30s %6d tri %8.1f kB" % (fn, f["triangles"], f["bytes"] / 1024))
    print("total %d triangles (CAD meshes); dropped %d items; chain links lower %d upper %d"
          % (conv["total_triangles"], len(conv["dropped"]), kp["chain_links"]["lower"], kp["chain_links"]["upper"]))


if __name__ == "__main__":
    sys.exit(main())
