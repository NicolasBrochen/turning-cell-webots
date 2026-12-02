#!/usr/bin/env python3
"""Universal Robots e-Series accessories: STEP -> OBJ meshes + JSON + Webots PROTOs.

    uv run --no-project --python 3.12 --with cadquery-ocp --with numpy --with fast-simplification \
        python -I tools/ur_accessories_to_meshes.py \
        "<707-209-01_simplified.STEP>" "<eSeries_TeachPendant.STEP>" protos/meshes/ur_accessories \
        --proto-dir protos --terms "<universal-robots.com_legal_terms...graphical_documentation.txt>"

(c) 2023 Universal Robots A/S. Use hereof is subject to Universal Robots A/S' Terms and Conditions for Use of
Graphical Documentation. The meshes are a format conversion of the official UR STEP files (re-tessellation, change
of frame, colours re-mapped where the CAD only carries default colours; no change of shape). The terms are copied
next to the meshes (`--terms`); any public redistribution must keep that file in the package.

Control box CB5.5 / CB5.6 (707-209-01_simplified, 141 shells, no names, no colours), read with OCP in mm:
  STEP frame: x = width, y = up (carrying handle on +y, cable connectors on -y), z = depth (front door with the key
  lock on +z, wall-mounting studs on -z). Two shells under the cabinet (x = +-125..170, 100 mm high) are the floor
  feet: they form the optional `feet` group. Four shells have no geometry (infinite bounding box): skipped.
  Box frame (written, metres): origin on the floor under the feet, centred on the CAD origin (x = 0, z_s = 0);
  x = x_s, y = -z_s (front door towards -y), z = y_s - y_floor (a rotation of +90 deg about x: winding kept).
  Colours: none in the CAD -> palette by rules (cabinet light grey, handle / connectors / fans dark).
Teach pendant e-Series (eSeries_TeachPendant.STEP, 98 shells, per-face colours):
  STEP frame: x = width, z = up (cable on +z), y = normal (screen and emergency stop on +y).
  The cable, its bend relief and its connector are dropped: every face that reaches above CABLE_CUT_MM.
  Pendant frame (written, metres): origin at the bottom of the casing, on its back-most plane, centred in x;
  x = -x_s, y = -y_s - y_back, z = z_s - z_bottom (a rotation of 180 deg about z: winding kept); screen towards -y.
  Colours: the CAD carries SolidWorks default / highlight colours; they are mapped to a small palette (see TP_RULES).
Budget: the CAD faces are small and numerous, so even a coarse tessellation gives ~100 k triangles per object.
Each (group, material) mesh above DECIMATE_MIN triangles is welded and decimated (quadric, fast-simplification)
so that the object stays under BUDGET triangles; normals are then recomputed with a crease angle (CREASE_DEG).
Shadows: Webots casts shadows only for meshes up to 21 845 triangles: bigger files are split in chunks.
Deterministic: same input -> byte-identical output.
"""
import argparse
import json
import math
import os
import shutil
import sys

from OCP.BRepMesh import BRepMesh_IncrementalMesh

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # python -I drops the script directory

from haas_to_meshes import bbox_mm, collect_items, num, read_step, rnd, faces_of, tessellate as _tess   # noqa: E402


def tessellate(shape, defl, ang, face_colours=None, normals=False):
    """haas_to_meshes.tessellate with the face colours re-attached: with normals=True that function reuses its
    face index `k` in the normal loop, so its returned face colours are wrong. Faces are tessellated per face here
    (same mesh, same order) to keep the colour of each face."""
    if not face_colours:
        return _tess(shape, defl, ang, normals=normals)
    BRepMesh_IncrementalMesh(shape, defl, False, ang, True)
    out = []
    for k, face in enumerate(faces_of(shape)):
        T = [t for TT, _ in _tess(face, defl, ang, normals=normals) for t in TT]
        if T:
            out.append((T, face_colours[k] if k < len(face_colours) else None))
    return out

DIGITS = 6
SHADOW_MAX_TRIANGLES = 21845
NOTICE = ("(c) 2023 Universal Robots A/S. Use hereof is subject to Universal Robots A/S' Terms and Conditions for "
          "Use of Graphical Documentation.")
TERMS_NAME = "universal-robots.com_legal_terms_and_conditions_for_use_of_graphical_documentation.txt"
MESH_DIR = "meshes/ur_accessories"

# ----------------------------------------------------------------------------------------------- palettes
# material -> (rgb, roughness, metalness)
CB_MATERIALS = {
    # cabinet: RAL 9007 grey aluminium powder coat (UR colour chart, "control box RAL 9007", the paint of the arm
    # housings; sRGB ~0.56 0.56 0.55), as a satin semi-metallic finish (large flat panels: a full metal reflects the
    # floor and turns almost black):
    # https://www.universal-robots.com/articles/ur/robot-care-maintenance/color-chart-for-some-components/
    "cabinet": ((0.62, 0.62, 0.61), 0.5, 0.3),
    "dark": ((0.20, 0.21, 0.22), 0.5, 0.2),         # handle, lock, fans, studs
    "connector": ((0.08, 0.08, 0.09), 0.5, 0.1),    # cable connectors and glands under the box
    "feet": ((0.55, 0.56, 0.57), 0.45, 0.5),        # floor feet (sheet metal)
}
TP_MATERIALS = {
    "back": ((0.23, 0.24, 0.25), 0.6, 0.0),         # rear housing (CAD default colour)
    "bezel": ((0.78, 0.79, 0.80), 0.5, 0.0),        # front frame (CAD "blue")
    "screen": ((0.03, 0.035, 0.045), 0.08, 0.0),    # 12" touch screen, switched off (CAD white face)
    "black": ((0.05, 0.05, 0.05), 0.6, 0.0),        # strap, buttons, seals, ports
    "grey": ((0.45, 0.45, 0.45), 0.4, 0.3),         # small metal / grey parts
    "estop": ((0.70, 0.03, 0.03), 0.35, 0.0),       # emergency stop mushroom
    "yellow": ((0.85, 0.72, 0.05), 0.45, 0.0),      # emergency stop collar / labels
    "green": ((0.05, 0.55, 0.10), 0.4, 0.0),        # power button ring
}
TP_DEFAULT = (0.591, 0.638, 0.855)                   # SolidWorks default colour of the TP file
CABLE_CUT_MM = 112.0
BUDGET = 55000                                       # triangles per object (after decimation)
DECIMATE_MIN = 1500                                  # smaller meshes are kept as tessellated
CREASE_DEG = 35.0
NO_DECIMATE = ("cabinet",)                           # large flat panels: decimation leaves visible cracks
INNER_MARGIN_MM = 1.0                                # CB shells this far inside the cabinet are hidden                                 # TP faces reaching above this z_s belong to the cable


def tp_material(c):
    """CAD colour of a TP face -> palette material."""
    if c is None or c == TP_DEFAULT or max(abs(a - b) for a, b in zip(c, TP_DEFAULT)) < 0.02:
        return "back"
    r, g, b = c
    if (r, g, b) == (0.198, 0.591, 1.0):
        return "bezel"
    if (r, g, b) == (1.0, 1.0, 1.0):
        return "screen"                              # only the screen face is large; tiny white faces are inside
    if r > 0.35 and g < 0.1 and b < 0.1 and r < 0.6:
        return "estop"                               # (0.44, 0.01, 0.01)
    if r > 0.5 and g > 0.45 and b < 0.35:
        return "yellow"                              # (0.527, 0.527, 0), (0.888, 0.539, 0.027), (0.93, 0.745, 0.32)
    if g > 0.45 and r < 0.1 and b < 0.1:
        return "green"
    if (r, g, b) in ((1.0, 0.0, 0.0), (1.0, 0.319, 0.319), (0.0, 0.0, 1.0)):
        return "black"                               # SolidWorks highlight colours of seals / inner parts
    if max(c) < 0.12:
        return "black"
    return "grey"


def cb_material(lo, hi, idx, shell_lo):
    """Rule-based material of a control box shell from its bounding box (mm, STEP frame)."""
    if idx in (0, 1):                                 # cabinet shell and front door panel
        return "cabinet"
    if hi[1] < shell_lo[1] + 10.0:                    # (almost) entirely below the cabinet floor
        return "connector"
    return "dark"


# ----------------------------------------------------------------------------------------------- decimation
def decimate(tris, reduction):
    """Weld, decimate by `reduction` (0..1) and recompute crease-angle normals -> [((p0,p1,p2), (n0,n1,n2))]."""
    import numpy as np
    import fast_simplification
    vid, V, F = {}, [], []
    for t, _ in tris:
        f = []
        for p in t:
            key = tuple(round(c, 7) for c in p)
            if key not in vid:
                vid[key] = len(V)
                V.append(key)
            f.append(vid[key])
        if len(set(f)) == 3:
            F.append(f)
    V2, F2 = fast_simplification.simplify(np.array(V, dtype=np.float64), np.array(F, dtype=np.int64),
                                          target_reduction=reduction)
    V2 = np.asarray(V2, dtype=np.float64)
    F2 = np.asarray(F2, dtype=np.int64)
    fn = np.cross(V2[F2[:, 1]] - V2[F2[:, 0]], V2[F2[:, 2]] - V2[F2[:, 0]])     # area-weighted face normals
    ok = np.linalg.norm(fn, axis=1) > 1e-14
    F2, fn = F2[ok], fn[ok]
    fu = fn / np.linalg.norm(fn, axis=1)[:, None]
    around = [[] for _ in range(len(V2))]
    for i, f in enumerate(F2.tolist()):
        for v in f:
            around[v].append(i)
    cos_c = math.cos(math.radians(CREASE_DEG))
    out = []
    for i, f in enumerate(F2.tolist()):
        nn = []
        for v in f:
            adj = [j for j in around[v] if float(np.dot(fu[i], fu[j])) >= cos_c]
            n = fn[adj].sum(axis=0)
            n = n / (np.linalg.norm(n) or 1.0)
            nn.append(tuple(float(x) for x in n))
        out.append((tuple(tuple(float(x) for x in V2[v]) for v in f), tuple(nn)))
    return out


def fit_budget(groups):
    """Decimate the big meshes of one object in place so that it stays under BUDGET triangles; -> report."""
    total = sum(len(T) for T in groups.values())
    def dec(key):
        return len(groups[key]) > DECIMATE_MIN and key[1] not in NO_DECIMATE
    big = sum(len(groups[k]) for k in groups if dec(k))
    report = dict(before=total)
    if total > BUDGET and big:
        keep = (BUDGET - (total - big)) / big           # fraction of the big meshes to keep
        assert keep > 0.05, "budget too small"
        report["kept_fraction"] = round(keep, 4)
        for key in sorted(groups):
            if dec(key):
                groups[key] = decimate(groups[key], 1.0 - keep)
    report["after"] = sum(len(T) for T in groups.values())
    return report


# ----------------------------------------------------------------------------------------------- writing
def write_obj(path, header, tris):
    """tris = [((p0,p1,p2), (n0,n1,n2))] in output metres -> OBJ with shared (vertex, normal) pairs."""
    vid, V, NV, F = {}, [], [], []
    for t, nn in tris:
        idx = []
        for p, n in zip(t, nn):
            v = tuple(round(c, DIGITS) + 0.0 for c in p)
            nr = tuple(round(c, 3) + 0.0 for c in n)
            if (v, nr) not in vid:
                vid[(v, nr)] = len(V)
                V.append(v)
                NV.append(nr)
            idx.append(vid[(v, nr)])
        if len({V[k] for k in idx}) == 3:
            F.append(idx)
    with open(path, "w") as fh:
        for line in header:
            fh.write("# %s\n" % line)
        for v in V:
            fh.write("v %s %s %s\n" % tuple(num(x, DIGITS) for x in v))
        for n in NV:
            fh.write("vn %s %s %s\n" % tuple(num(x, 3) for x in n))
        for f in F:
            fh.write("f %d//%d %d//%d %d//%d\n" % (f[0] + 1, f[0] + 1, f[1] + 1, f[1] + 1, f[2] + 1, f[2] + 1))
    lo = [min(v[i] for v in V) for i in range(3)]
    hi = [max(v[i] for v in V) for i in range(3)]
    return len(F), len(V), lo, hi


def write_groups(out_dir, prefix, title, groups, materials):
    """groups = {(group, material): [tris]} -> chunked OBJ files; returns the file table."""
    files = {}
    for (grp, mat) in sorted(groups):
        tris = groups[(grp, mat)]
        chunks = [tris[i:i + SHADOW_MAX_TRIANGLES] for i in range(0, len(tris), SHADOW_MAX_TRIANGLES)]
        for ci, ch in enumerate(chunks):
            name = "%s_%s_%s%s.obj" % (prefix, grp, mat, "_%d" % (ci + 1) if len(chunks) > 1 else "")
            nt, nv, lo, hi = write_obj(os.path.join(out_dir, name),
                                       [NOTICE, "%s - group %s, material %s; metres" % (title, grp, mat)], ch)
            rgb, rough, metal = materials[mat]
            files[name] = dict(group=grp, material=mat, colour=list(rgb), roughness=rough, metalness=metal,
                               triangles=nt, vertices=nv, bbox=[rnd(lo), rnd(hi)],
                               cast_shadows=nt <= SHADOW_MAX_TRIANGLES,
                               bytes=os.path.getsize(os.path.join(out_dir, name)))
    return files


def bbox_of(tris):
    lo = [min(p[i] for t, _ in tris for p in t) for i in range(3)]
    hi = [max(p[i] for t, _ in tris for p in t) for i in range(3)]
    return lo, hi


# ----------------------------------------------------------------------------------------------- control box
def convert_cb(step, out_dir, defl, ang):
    items = collect_items(read_step(step))
    # The B-rep bounding boxes of some shells are meaningless (untrimmed surfaces: the two feet report +-6.7 m):
    # every rule below uses the bounding box of the tessellation instead.
    tess, tbox = {}, {}
    for k, it in enumerate(items):
        tris = [t for T, _ in tessellate(it["shape"], defl, ang, normals=True) for t in T]
        if tris:
            tess[k] = tris
            tbox[k] = [[min(p[i] for t, _ in tris for p in t) * 1000 for i in range(3)],
                       [max(p[i] for t, _ in tris for p in t) * 1000 for i in range(3)]]
    shell_lo, shell_hi = tbox[0]                       # cabinet shell = first and largest shell
    feet = [k for k in sorted(tbox) if tbox[k][1][1] < shell_lo[1] + 1.0 and tbox[k][1][1] - tbox[k][0][1] > 80.0]
    assert len(feet) == 2, "expected two floor feet, got %s" % feet
    y_floor = min(tbox[k][0][1] for k in feet)

    def to_b(p):                                       # STEP metres -> box metres
        return (p[0], -p[2], p[1] - y_floor / 1000.0)

    def to_bn(n):
        return (n[0], -n[2], n[1])

    def inside(lo, hi):                                # hidden inside the closed cabinet (fans, inner brackets)
        return all(shell_lo[i] + INNER_MARGIN_MM <= lo[i] and hi[i] <= shell_hi[i] - INNER_MARGIN_MM
                   for i in range(3))

    groups, skipped, parts = {}, [], []
    for k, it in enumerate(items):
        if k not in tess:
            skipped.append(dict(index=k, reason="no geometry / no triangles", faces=len(it["face_colours"])))
            continue
        lo, hi = tbox[k]
        if k not in feet and k != 0 and inside(lo, hi):
            skipped.append(dict(index=k, reason="hidden inside the cabinet", faces=len(it["face_colours"]),
                                triangles=len(tess[k]), bbox_step_mm=[rnd(lo, 1), rnd(hi, 1)]))
            continue
        grp = "feet" if k in feet else "body"
        mat = "feet" if k in feet else cb_material(lo, hi, k, shell_lo)
        tris = [(tuple(to_b(p) for p in t), tuple(to_bn(n) for n in nn)) for t, nn in tess[k]]
        groups.setdefault((grp, mat), []).extend(tris)
        parts.append(dict(index=k, group=grp, material=mat, faces=len(it["face_colours"]), triangles=len(tris),
                          bbox_step_mm=[rnd(lo, 1), rnd(hi, 1)]))
    decimation = fit_budget(groups)
    files = write_groups(out_dir, "urcb", "UR control box CB5.5/CB5.6 (707-209-01)", groups, CB_MATERIALS)

    body_tris = [t for (g, _), T in groups.items() if g == "body" for t in T]
    all_tris = [t for T in groups.values() for t in T]
    blo, bhi = bbox_of(body_tris)
    alo, ahi = bbox_of(all_tris)
    def box_of(lo, hi):                                # STEP mm box -> box-frame metres {x, y, z}
        return dict(x=[round(lo[0] / 1000, 4), round(hi[0] / 1000, 4)],
                    y=[round(-hi[2] / 1000, 4), round(-lo[2] / 1000, 4)],
                    z=[round((lo[1] - y_floor) / 1000, 4), round((hi[1] - y_floor) / 1000, 4)])
    cab = box_of(shell_lo, shell_hi)
    feet_boxes = sorted((box_of(*tbox[k]) for k in feet), key=lambda b: b["x"][0])
    return dict(
        source=os.path.basename(step), notice=NOTICE,
        frame="box frame: origin on the floor under the feet, x = width, y = depth (front door towards -y), z up; "
              "x = x_s, y = -z_s, z = y_s - y_floor (STEP metres), y_floor = %.1f mm" % y_floor,
        tessellation=dict(deflection_mm=defl, angle_rad=ang), decimation=decimation,
        groups={g: sorted(n for n, f in files.items() if f["group"] == g) for g in ("body", "feet")},
        files=files, parts=parts, skipped=skipped,
        key_positions=dict(
            cabinet_box=cab, feet_boxes=feet_boxes,
            overall_with_feet=dict(min=rnd(alo), max=rnd(ahi), size_mm=[round((ahi[i] - alo[i]) * 1000, 1)
                                                                       for i in range(3)]),
            overall_without_feet=dict(min=rnd(blo), max=rnd(bhi), size_mm=[round((bhi[i] - blo[i]) * 1000, 1)
                                                                          for i in range(3)]),
            feet_height=round(cab["z"][0], 4),
            datasheet_mm="460 x 449 x 254 (W x H x D, UR e-Series control box)"),
        total_triangles=sum(f["triangles"] for f in files.values()))


# ----------------------------------------------------------------------------------------------- teach pendant
def convert_tp(step, out_dir, defl, ang):
    items = collect_items(read_step(step))
    raw, dropped, colours = [], [], {}
    for k, it in enumerate(items):
        lo, hi = bbox_mm(it["shape"])
        if lo[2] > CABLE_CUT_MM:
            dropped.append(dict(index=k, reason="cable / connector (above the casing)", faces=len(it["face_colours"])))
            continue
        nkept = 0
        for T, fc in tessellate(it["shape"], defl, ang, face_colours=it["face_colours"], normals=True):
            if not T:
                continue
            if max(p[2] for t, _ in T for p in t) * 1000.0 > CABLE_CUT_MM:
                continue                               # cable face of the main shell
            c = fc or it["colour"]
            mat = tp_material(c)
            colours.setdefault(str(c), dict(material=mat, triangles=0))["triangles"] += len(T)
            raw.extend((mat, t, nn) for t, nn in T)
            nkept += len(T)
        if not nkept:
            dropped.append(dict(index=k, reason="only cable faces / no triangles", faces=len(it["face_colours"])))
    y_back = min(p[1] for _, t, _ in raw for p in t)     # back-most plane (STEP y min)
    z_bot = min(p[2] for _, t, _ in raw for p in t)

    groups = {}
    for mat, t, nn in raw:
        q = tuple((-p[0], -(p[1] - y_back), p[2] - z_bot) for p in t)
        m = tuple((-n[0], -n[1], n[2]) for n in nn)
        groups.setdefault(("pendant", mat), []).append((q, m))
    decimation = fit_budget(groups)
    files = write_groups(out_dir, "urtp", "UR e-Series teach pendant", groups, TP_MATERIALS)
    alo, ahi = bbox_of([t for T in groups.values() for t in T])
    casing = [t for (g, m), T in groups.items() if m in ("back", "bezel") for t in T]
    clo, chi = bbox_of(casing)
    scr = groups.get(("pendant", "screen"), [])
    slo, shi = bbox_of(scr) if scr else ([0] * 3, [0] * 3)
    return dict(
        source=os.path.basename(step), notice=NOTICE,
        frame="pendant frame: origin at the bottom of the casing on its back-most plane, centred in x; screen "
              "towards -y, z up; x = -x_s, y = -(y_s - y_back), z = z_s - z_bottom (STEP metres), y_back = %.1f mm, "
              "z_bottom = %.1f mm" % (y_back * 1000, z_bot * 1000),
        tessellation=dict(deflection_mm=defl, angle_rad=ang), decimation=decimation,
        groups={"pendant": sorted(files)}, files=files, cad_colours=colours, dropped=dropped,
        key_positions=dict(
            overall=dict(min=rnd(alo), max=rnd(ahi), size_mm=[round((ahi[i] - alo[i]) * 1000, 1) for i in range(3)]),
            casing=dict(min=rnd(clo), max=rnd(chi), size_mm=[round((chi[i] - clo[i]) * 1000, 1) for i in range(3)]),
            screen=dict(min=rnd(slo), max=rnd(shi), size_mm=[round((shi[i] - slo[i]) * 1000, 1) for i in range(3)]),
            cable_cut_z_step_mm=CABLE_CUT_MM,
            datasheet_mm="300 x 231 x 50 (W x H x D, e-Series teach pendant, 12 inch screen)"),
        total_triangles=sum(f["triangles"] for f in files.values()))


# ----------------------------------------------------------------------------------------------- PROTOs
HEADER = """#VRML_SIM R2025a utf8
# template language: javascript
# license: %(notice)s
# license url: https://www.universal-robots.com/legal/terms-and-conditions/terms_and_conditions_for_use_of_graphical_documentation.txt
# (terms copied in protos/meshes/ur_accessories/%(terms)s; keep that file with the meshes)
# Generated by tools/ur_accessories_to_meshes.py from the official Universal Robots STEP file (%(source)s);
# do not edit by hand.
"""


def shape_lines(files, names, indent):
    out = []
    for n in names:
        f = files[n]
        out.append('%sShape {\n%s  appearance PBRAppearance { baseColor %s roughness %g metalness %g }\n'
                   '%s  geometry Mesh { url "%s/%s" }\n%s  castShadows %s\n%s}'
                   % (indent, indent, " ".join("%g" % c for c in f["colour"]), f["roughness"], f["metalness"],
                      indent, MESH_DIR, n, indent, "TRUE" if f["cast_shadows"] else "FALSE", indent))
    return "\n".join(out)


def box_node(lo, hi, indent):
    c = [(lo[i] + hi[i]) / 2 for i in range(3)]
    s = [hi[i] - lo[i] for i in range(3)]
    return ("%sPose { translation %s children [ Box { size %s } ] }"
            % (indent, " ".join("%.4f" % v for v in c), " ".join("%.4f" % v for v in s)))


def proto_cb(meta, source):
    kp = meta["key_positions"]
    cab = kp["cabinet_box"]
    body = shape_lines(meta["files"], meta["groups"]["body"], "      ")
    feet = shape_lines(meta["files"], meta["groups"]["feet"], "      ")
    cab_box = box_node([cab["x"][0], cab["y"][0], cab["z"][0]], [cab["x"][1], cab["y"][1], cab["z"][1]], "        ")
    feet_boxes = "\n".join(box_node([b["x"][0], b["y"][0], b["z"][0]], [b["x"][1], b["y"][1], b["z"][1]],
                                    "        ") for b in kp["feet_boxes"])
    sz = kp["overall_with_feet"]["size_mm"]
    return (HEADER % dict(notice=NOTICE, terms=TERMS_NAME, source=source) + """\
# Universal Robots e-Series control box CB5.5 / CB5.6 (707-209-01, simplified model). Static, no devices.
# Frame: origin on the floor under the feet, centred on the cabinet; x = width, y = depth (front door with the key
# lock towards -y), z up. Overall %(w).0f x %(d).0f x %(h).0f mm (W x D x H with feet and handle).
# feet FALSE: the two floor feet are removed (wall mounting); the cabinet keeps its height, i.e. its bottom stays
# %(fh).0f mm above the origin: lower it with `translation` (z -= %(fhm).3f) to put the cabinet bottom on a surface.
# boundingObject: one box for the cabinet (+ one per foot); handle, connectors and studs are left out.

PROTO URControlBox [
  field SFVec3f    translation 0 0 0
  field SFRotation rotation    0 0 1 0
  field SFString   name        "UR control box"
  field SFBool     feet        TRUE     # CAD floor feet (FALSE: wall-mounted box, no feet)
]
{
  Solid {
    translation IS translation
    rotation IS rotation
    name IS name
    model "Universal Robots CB5 control box"
    children [
%(body)s
      %%< if (fields.feet.value) { >%%
%(feet)s
      %%< } >%%
    ]
    boundingObject Group {
      children [
%(cab_box)s
        %%< if (fields.feet.value) { >%%
%(feet_boxes)s
        %%< } >%%
      ]
    }
  }
}
""" % dict(w=sz[0], d=sz[1], h=sz[2], fh=kp["feet_height"] * 1000, fhm=kp["feet_height"], body=body, feet=feet, cab_box=cab_box,
           feet_boxes=feet_boxes))


def proto_tp(meta, source):
    kp = meta["key_positions"]
    c = kp["casing"]
    o = kp["overall"]
    W = o["max"][0] - o["min"][0]
    D = o["max"][1] - o["min"][1]                       # e-stop included (front)
    H = c["max"][2] - c["min"][2]
    shapes = shape_lines(meta["files"], meta["groups"]["pendant"], "          ")
    bc = [(c["min"][i] + c["max"][i]) / 2 for i in range(3)]
    bs = [c["max"][i] - c["min"][i] for i in range(3)]
    return (HEADER % dict(notice=NOTICE, terms=TERMS_NAME, source=source) + """\
# Universal Robots e-Series teach pendant (12 inch). Static, no devices; screen switched off; cable not modelled.
# Frame (holder FALSE): origin at the bottom of the casing, on its back-most plane, centred; screen towards -y, z up.
# Casing %(w).0f x %(h).0f mm, %(d).0f mm deep including the emergency stop.
# holder TRUE (default): simple procedural wall bracket (not UR CAD). The origin is then the bottom of the bracket on
# its mounting face (plane y = 0, the bracket and the pendant are on the -y side); the pendant leans back by `tilt`
# and rests on the bracket lip. Mount it on a post / the control box side with translation / rotation.

PROTO URTeachPendant [
  field SFVec3f    translation 0 0 0
  field SFRotation rotation    0 0 1 0
  field SFString   name        "UR teach pendant"
  field SFBool     holder      TRUE     # procedural wall bracket
  field SFFloat    tilt        0.26     # holder TRUE: backward lean of the pendant, rad
  field SFColor    holderColor 0.18 0.19 0.2
]
{
  %%<
    const W = %(W).5f, D = %(D).5f, H = %(H).5f;
    const BC = [%(bcx).5f, %(bcy).5f, %(bcz).5f];      // casing box centre (pendant frame)
    const f5 = v => (v + 0).toFixed(5);
    const hold = fields.holder.value;
    const t = hold ? Math.min(Math.max(fields.tilt.value, 0), 0.8) : 0;
    const PT = 0.006, LIP = 0.008;                    // bracket plate thickness, lip thickness
    const d = H * Math.sin(t);                        // pendant bottom-back edge distance from the plate
    const depth = d + D * Math.cos(t) + 0.012;        // lip depth (towards -y)
    const bw = Math.min(W * 0.6, 0.2);                // bracket width
    const ph = Math.max(H * Math.cos(t) * 0.55, 0.08); // plate height
  >%%
  Solid {
    translation IS translation
    rotation IS rotation
    name IS name
    model "Universal Robots e-Series teach pendant"
    children [
      Pose {
        translation 0 %%<= f5(hold ? -d : 0) >%% %%<= f5(hold ? LIP : 0) >%%
        rotation 1 0 0 %%<= f5(-t) >%%
        children [
%(shapes)s
        ]
      }
      %%< if (hold) { >%%
      Pose {
        translation 0 %%<= f5(PT / 2) >%% %%<= f5(ph / 2) >%%
        children [
          Shape {
            appearance DEF URTP_HOLDER PBRAppearance { baseColor IS holderColor roughness 0.5 metalness 0.4 }
            geometry Box { size %%<= f5(bw) >%% %%<= f5(PT) >%% %%<= f5(ph) >%% }
          }
        ]
      }
      Pose {
        translation 0 %%<= f5((PT - depth) / 2) >%% %%<= f5(LIP / 2) >%%
        children [
          Shape { appearance USE URTP_HOLDER geometry Box { size %%<= f5(bw) >%% %%<= f5(depth + PT) >%% %%<= f5(LIP) >%% } }
        ]
      }
      Pose {
        translation 0 %%<= f5(-depth + 0.003) >%% %%<= f5(LIP + 0.009) >%%
        children [
          Shape { appearance USE URTP_HOLDER geometry Box { size %%<= f5(bw) >%% 0.006 0.018 } }
        ]
      }
      %%< } >%%
    ]
    boundingObject Pose {                             # casing box, in the leaning pendant frame
      translation %(bcx).5f %%<= f5((hold ? -d : 0) + BC[1] * Math.cos(t) + BC[2] * Math.sin(t)) >%% %%<= f5((hold ? LIP : 0) - BC[1] * Math.sin(t) + BC[2] * Math.cos(t)) >%%
      rotation 1 0 0 %%<= f5(-t) >%%
      children [ Box { size %(bsx).5f %(bsy).5f %(bsz).5f } ]
    }
  }
}
""" % dict(w=W * 1000, h=H * 1000, d=D * 1000, W=W, D=D, H=H, shapes=shapes, bcx=bc[0], bcy=bc[1], bcz=bc[2],
           bsx=bs[0], bsy=bs[1], bsz=bs[2]))


# ----------------------------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("control_box_step")
    ap.add_argument("teach_pendant_step")
    ap.add_argument("out_dir")
    ap.add_argument("--proto-dir", help="write URControlBox.proto and URTeachPendant.proto here")
    ap.add_argument("--terms", help="UR terms file, copied next to the meshes")
    ap.add_argument("--cb-deflection", type=float, default=1.0)
    ap.add_argument("--tp-deflection", type=float, default=0.8)
    ap.add_argument("--angle", type=float, default=0.6)
    a = ap.parse_args()
    os.makedirs(a.out_dir, exist_ok=True)
    for f in os.listdir(a.out_dir):
        if f.startswith(("urcb_", "urtp_")) and f.endswith(".obj"):
            os.remove(os.path.join(a.out_dir, f))
    cb = convert_cb(a.control_box_step, a.out_dir, a.cb_deflection, a.angle)
    tp = convert_tp(a.teach_pendant_step, a.out_dir, a.tp_deflection, a.angle)
    meta = dict(notice=NOTICE, terms_file=TERMS_NAME,
                licence="Universal Robots Terms and Conditions for Use of Graphical Documentation v1.01 "
                        "(simulation use permitted; public redistribution only in a package including the terms; "
                        "keep the notice)",
                control_box=cb, teach_pendant=tp)
    with open(os.path.join(a.out_dir, "ur_accessories.json"), "w") as fh:
        json.dump(meta, fh, indent=1, sort_keys=True)
        fh.write("\n")
    if a.terms:
        shutil.copyfile(a.terms, os.path.join(a.out_dir, TERMS_NAME))
    if a.proto_dir:
        with open(os.path.join(a.proto_dir, "URControlBox.proto"), "w") as fh:
            fh.write(proto_cb(cb, cb["source"]))
        with open(os.path.join(a.proto_dir, "URTeachPendant.proto"), "w") as fh:
            fh.write(proto_tp(tp, tp["source"]))
    for k, m in (("control box", cb), ("teach pendant", tp)):
        print("%s: %d triangles in %d files" % (k, m["total_triangles"], len(m["files"])))
        for n, f in sorted(m["files"].items()):
            print("   %-40s %6d tri" % (n, f["triangles"]))
        print("   key positions:", json.dumps(m["key_positions"]))


if __name__ == "__main__":
    main()
