#!/usr/bin/env python3
"""SICK microScan3 safety laser scanner (MICS3-AAAZ..AZ1P.., Core I/O, 4 m): STEP -> OBJ meshes + JSON + Webots PROTO.

    uv run --no-project --python 3.12 --with cadquery-ocp --with numpy --with fast-simplification \
        python -I tools/sick_microscan3_to_meshes.py cad/sick_microscan3/MICS3-AAAZXXAZ1PXX.stp \
        protos/meshes/sick_microscan3 --proto-dir protos

Source: SICK AG STEP export (Creo Elements/Direct, AP214, mm), read with OCP only. The meshes are a format conversion of
the vendor model (re-tessellation, change of frame, colours mapped to a small palette; no change of shape). Manufacturer
CAD model: do not redistribute the derived meshes publicly without the user's agreement.

Content of the STEP (7 shells, no assembly names for the housing):
  * 6 shells "required-Viewing-slit-dimensons_mS3-*": the clearance volumes of the scan field (up to 9 m wide). They are
    not hardware: never meshed. Those of the 4 m / 5.5 m variant (two cone shells, one above and one below the scan
    plane) give the scan origin: the cone apexes are at y_s = +-19 mm around the plane, and the angular extent of the
    slit gives the field of view and its centre direction.
  * 1 shell "MICS3-AAAZXXAZ1P01": the whole device as ONE fused solid (1335 faces, per-face colours). Every drop rule
    below is therefore per face, not per shell.
STEP frame (mm): y_s = axis of the optical head (head and window on +y, orange mounting base at the lowest y), the scan
  field is centred on +x_s (275 deg sector), the system plug (rear) is on -x_s; z_s = depth.
Written frame (metres): origin at the centre of the mounting base (underside of the housing, the face screwed to the
  stand), z up, optical window / scan direction towards -y, x = width (right-handed):
  x = -(z_s - cz), y = -(x_s - cx), z = y_s - y_base   (a proper rotation, det = +1: winding kept; normals use the same map).
  y_base = lowest plane of the housing (the base face, fitted from the geometry), (cx, cz) = centre of that face.
Dropped per face (see the JSON "dropped"):
  * cable / connector beyond the housing side: every face whose tessellation reaches x_s < CABLE_X_MM (a 6 mm ribbon,
    ~200 mm long, and its connector, sticking out of the rear of the base);
  * hidden behind the optical window: faces entirely inside the head cylinder (r < HEAD_CORE_R_MM);
  * shells whose bounding diagonal is below TINY_SHELL_MM (none in this file).
Colours (the CAD carries per-face colours; faces without colour fall back to the solid colour, near black):
  orange (0.871 0.509 0.0) = lower housing (base)  -> `base`;  near black (< 0.08 on all channels) -> `dark`
  (housing, head, top cover; brightened so that it reads as black plastic);  surface of revolution of the optical head
  (y_s -20.3..25, r ~ 49.7, same dark CAD colour)  -> `window` (smoked dark red, glossy);  light > 0.8 -> `light`
  (marks);  mid greys -> `grey` (screws, threads, label);  red / green / blue CAD faces -> `red` / `green` / `blue`.
Budget: coarse tessellation (deflection DEFL_MM, angle ANGLE_RAD) gives ~23 k triangles for the whole object. The object
  must stay <= BUDGET (30 000) triangles: above that the (group, material) meshes bigger than DECIMATE_MIN would be
  welded and decimated (quadric, fast-simplification; not needed for this model, flat panels crack when decimated).
Shadows: Webots casts shadows only for meshes up to 21 845 triangles: bigger materials are split in chunks.
Deterministic: same input -> byte-identical output (no parallel meshing, sorted JSON, no timestamps).
"""
import argparse
import json
import math
import os
import re

from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.Bnd import Bnd_Box
from OCP.GeomAbs import GeomAbs_Cone, GeomAbs_SurfaceOfRevolution
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.Quantity import Quantity_Color
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label
try:
    from OCP.TDF import TDF_LabelSequence
except ImportError:                       # recent OCP: NCollection sequences live in OCP.collections
    from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool

DIGITS = 6
SHADOW_MAX_TRIANGLES = 21845
NOTICE = ("SICK AG manufacturer CAD model (STEP MICS3-AAAZXXAZ1PXX): do not redistribute the derived meshes publicly "
          "without the user's agreement.")
MESH_DIR = "meshes/sick_microscan3"
PREFIX = "sms3"
SLIT_RE = r"Viewing-slit"                  # scan-field clearance volumes (not hardware)
SLIT_4M_RE = r"conical-error-only_4m"      # the two cone shells of the 4 m / 5.5 m variant (this device)
CABLE_X_MM = -57.0                         # faces reaching beyond the rear wall (the housing is x_s >= -56.0)
HEAD_CORE_R_MM = 47.0                      # the optical head is a cylinder of r ~ 49.7
HEAD_Y_MM = (-21.0, 25.5)                  # y_s extent of the optical head
TINY_SHELL_MM = 2.0
DEFL_MM = 0.5
ANGLE_RAD = 0.5
BUDGET = 30000
DECIMATE_MIN = 1500
CREASE_DEG = 35.0

# material -> (rgb, roughness, metalness)
MATERIALS = {
    "base": ((0.87, 0.51, 0.0), 0.5, 0.0),        # CAD orange lower housing
    "dark": ((0.07, 0.07, 0.075), 0.55, 0.0),     # black plastic housing / head / cover (CAD 0.014)
    "window": ((0.16, 0.015, 0.02), 0.12, 0.0),   # optical window: smoked dark red, glossy
    "light": ((0.85, 0.85, 0.88), 0.5, 0.0),      # white marks
    "grey": ((0.34, 0.34, 0.35), 0.45, 0.4),      # screws, threads, label
    "red": ((0.6, 0.05, 0.03), 0.4, 0.0),
    "green": ((0.04, 0.4, 0.1), 0.4, 0.0),
    "blue": ((0.02, 0.22, 0.5), 0.4, 0.0),
}


# ----------------------------------------------------------------------------------------------- STEP reading
def read_step(path):
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    rd = STEPCAFControl_Reader()
    rd.SetColorMode(True)
    rd.SetNameMode(True)
    assert rd.ReadFile(path) == IFSelect_RetDone, "cannot read " + path
    rd.Transfer(doc)
    return doc


def colour_tuple(c):
    return (round(c.Red(), 3), round(c.Green(), 3), round(c.Blue(), 3))


def collect_items(doc):
    """Walk the XCAF tree; return [dict(path, shape (located solid/shell), colour, face_colours, surface)]."""
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    def name_of(lab):
        a = TDataStd_Name()
        return a.Get().ToExtString() if lab.FindAttribute(TDataStd_Name.GetID_s(), a) else "part"

    def lab_colour(lab):
        c = Quantity_Color()
        for t in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
            if ct.GetColor_s(lab, t, c):
                return colour_tuple(c)
        return None

    def shape_colour(s):
        c = Quantity_Color()
        for t in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
            try:
                if ct.GetColor(s, t, c):
                    return colour_tuple(c)
            except (TypeError, AttributeError):
                pass
        return None

    items = []

    def walk(lab, loc, col, path):
        col = lab_colour(lab) or col
        if st.IsReference_s(lab):
            ref = TDF_Label()
            st.GetReferredShape_s(lab, ref)
            walk(ref, loc.Multiplied(st.GetLocation_s(lab)), col, path)
            return
        nm = name_of(lab)
        if st.IsAssembly_s(lab):
            seq = TDF_LabelSequence()
            st.GetComponents_s(lab, seq)
            for i in range(1, seq.Length() + 1):
                walk(seq.Value(i), loc, col, path + [nm])
            return
        shape = st.GetShape_s(lab)
        subs = []
        for kind in (TopAbs_SOLID, TopAbs_SHELL):
            e = TopExp_Explorer(shape, kind)
            while e.More():
                subs.append(e.Current())
                e.Next()
            if subs:
                break
        for s in subs:
            fcols = []
            f = TopExp_Explorer(s, TopAbs_FACE)
            while f.More():
                fcols.append(shape_colour(f.Current()))
                f.Next()
            items.append(dict(path=" / ".join(path[1:] + [nm]), shape=s.Moved(loc),
                              colour=shape_colour(s) or col, face_colours=fcols))

    roots = TDF_LabelSequence()
    st.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location(), None, [])
    return items


# ----------------------------------------------------------------------------------------------- geometry helpers
def bbox_mm(shape):
    """B-rep bounding box (may be loose: untrimmed surfaces); use the tessellation box for decisions."""
    b = Bnd_Box()
    BRepBndLib.Add_s(shape, b, False)
    lo, hi = b.CornerMin(), b.CornerMax()               # Bnd_Box.Get() is broken in this OCP
    return [lo.X(), lo.Y(), lo.Z()], [hi.X(), hi.Y(), hi.Z()]


def faces_of(shape):
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        yield TopoDS.Face(e.Current())
        e.Next()


def _unit(v):
    n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    return (v[0] / n, v[1] / n, v[2] / n) if n > 1e-15 else (0.0, 0.0, 1.0)


def tessellate(shape, defl, ang):
    """Mesh (not in parallel: deterministic) and return, per face in explorer order, the list of triangles
    ((p0,p1,p2), (n0,n1,n2)) in STEP metres (None for a face without triangulation). Vertex normals are smoothed
    inside the face only (area weighted), so that edges between faces stay crisp."""
    BRepMesh_IncrementalMesh(shape, defl, False, ang, False)
    out = []
    for face in faces_of(shape):
        lc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, lc)
        if tri is None:
            out.append(None)
            continue
        tr = lc.Transformation()
        P = []
        for i in range(1, tri.NbNodes() + 1):
            p = tri.Node(i).Transformed(tr)
            P.append((p.X() / 1000.0, p.Y() / 1000.0, p.Z() / 1000.0))
        rev = face.Orientation() == TopAbs_REVERSED
        I = []
        for i in range(1, tri.NbTriangles() + 1):
            a, b, c = tri.Triangle(i).Get()
            I.append((a - 1, c - 1, b - 1) if rev else (a - 1, b - 1, c - 1))
        N = [[0.0, 0.0, 0.0] for _ in P]
        for ix in I:
            p0, p1, p2 = (P[k] for k in ix)
            u = [p1[j] - p0[j] for j in range(3)]
            v = [p2[j] - p0[j] for j in range(3)]
            n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
            for q in ix:
                for j in range(3):
                    N[q][j] += n[j]
        N = [_unit(n) for n in N]
        out.append([(tuple(P[k] for k in ix), tuple(N[k] for k in ix)) for ix in I])
    return out


def tris_box_mm(tris):
    lo = [min(p[i] for t, _ in tris for p in t) * 1000.0 for i in range(3)]
    hi = [max(p[i] for t, _ in tris for p in t) * 1000.0 for i in range(3)]
    return lo, hi


def num(x, digits):
    """Compact fixed-point text: no trailing zeros, no '-0' (smaller OBJ files)."""
    t = ("%.*f" % (digits, x)).rstrip("0").rstrip(".")
    return "0" if t in ("-0", "") else t


def rnd(v, n=4):
    return [round(x, n) for x in v]


# ----------------------------------------------------------------------------------------------- scan field
def scan_field(items, slit_idx, tol_deg=1.0):
    """Scan origin, plane and sector from the viewing-slit shells of the 4 m / 5.5 m variant (STEP mm / degrees)."""
    cones = []                                          # apex of the first cone face of each 4 m "conical error only" shell
    for k in slit_idx:
        if not re.search(SLIT_4M_RE, items[k]["path"]):
            continue
        for f in faces_of(items[k]["shape"]):
            s = BRepAdaptor_Surface(f)
            if s.GetType() == GeomAbs_Cone:
                a = s.Cone().Apex()
                cones.append((a.X(), a.Y(), a.Z()))
                break
    assert len(cones) == 2, "expected the 2 cone shells of the 4 m slit, got %d" % len(cones)
    assert max(abs(c[0]) for c in cones) < 1e-3 and max(abs(c[2]) for c in cones) < 1e-3, cones
    origin_y = sum(c[1] for c in cones) / 2.0
    # sector: coarse tessellation of the slit shell that is symmetric about the plane (the one with the plane faces)
    angles, rmax = [], 0.0
    for k in slit_idx:
        if re.search(r"conical_and_tilt-error_4m", items[k]["path"]):
            for tl in tessellate(items[k]["shape"], 50.0, 0.5):
                for t, _ in tl or []:
                    for p in t:
                        r = math.hypot(p[0], p[2]) * 1000.0
                        rmax = max(rmax, r)
                        if r > 100.0:
                            angles.append(math.degrees(math.atan2(p[2], p[0])))
    assert angles, "slit shell not found"
    a0, a1 = min(angles), max(angles)
    assert abs(a0 + a1) / 2 < tol_deg, "slit sector is not centred on +x_s: %.2f..%.2f" % (a0, a1)
    return dict(apex_step_mm=[[round(v, 3) for v in c] for c in cones], origin_step_mm=[0.0, round(origin_y, 3), 0.0],
                sector_deg=[round(a0, 2), round(a1, 2)], sector_centre_deg=round((a0 + a1) / 2, 2),
                slit_radius_mm=round(rmax, 0))


# ----------------------------------------------------------------------------------------------- materials
def material_of(c, window):
    """CAD face colour (or the near-black solid colour) -> palette material."""
    if window:
        return "window"
    r, g, b = c
    if abs(r - 0.871) < 0.03 and abs(g - 0.509) < 0.03 and b < 0.05:
        return "base"
    if max(c) < 0.08:
        return "dark"
    if min(c) > 0.8:
        return "light"
    if r > 0.3 and g < 0.1 and b < 0.1:
        return "red"
    if g > 0.12 and r < 0.05 and b < 0.08:
        return "green"
    if b > 0.4 and r < 0.1:
        return "blue"
    return "grey"


# ----------------------------------------------------------------------------------------------- decimation (only if over budget)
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
    fn = np.cross(V2[F2[:, 1]] - V2[F2[:, 0]], V2[F2[:, 2]] - V2[F2[:, 0]])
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
    """Decimate the big meshes in place if the object exceeds BUDGET triangles; -> report."""
    total = sum(len(T) for T in groups.values())
    big = sum(len(T) for T in groups.values() if len(T) > DECIMATE_MIN)
    report = dict(before=total, budget=BUDGET)
    if total > BUDGET and big:
        keep = (BUDGET - (total - big)) / big
        assert keep > 0.05, "budget too small"
        report["kept_fraction"] = round(keep, 4)
        for key in sorted(groups):
            if len(groups[key]) > DECIMATE_MIN:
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


def write_groups(out_dir, groups):
    """groups = {material: [tris]} -> chunked OBJ files; returns the file table."""
    files = {}
    for mat in sorted(groups):
        tris = groups[mat]
        chunks = [tris[i:i + SHADOW_MAX_TRIANGLES] for i in range(0, len(tris), SHADOW_MAX_TRIANGLES)]
        for ci, ch in enumerate(chunks):
            name = "%s_%s%s.obj" % (PREFIX, mat, "_%d" % (ci + 1) if len(chunks) > 1 else "")
            nt, nv, lo, hi = write_obj(os.path.join(out_dir, name),
                                       [NOTICE, "SICK microScan3 Core I/O - material %s; metres" % mat], ch)
            rgb, rough, metal = MATERIALS[mat]
            files[name] = dict(material=mat, colour=list(rgb), roughness=rough, metalness=metal, triangles=nt,
                               vertices=nv, bbox=[rnd(lo), rnd(hi)], cast_shadows=nt <= SHADOW_MAX_TRIANGLES,
                               bytes=os.path.getsize(os.path.join(out_dir, name)))
    return files


# ----------------------------------------------------------------------------------------------- conversion
def convert(step, out_dir, defl, ang):
    items = collect_items(read_step(step))
    slit_idx = [k for k, it in enumerate(items) if re.search(SLIT_RE, it["path"])]
    dev_idx = [k for k in range(len(items)) if k not in slit_idx]
    assert len(dev_idx) == 1, "expected one device solid, got %d" % len(dev_idx)
    field = scan_field(items, slit_idx)

    dev = items[dev_idx[0]]
    per_face = tessellate(dev["shape"], defl, ang)
    faces = list(faces_of(dev["shape"]))
    assert len(per_face) == len(dev["face_colours"]) == len(faces)
    lo_all, hi_all = tris_box_mm([t for tl in per_face if tl for t in tl])
    dropped = dict(cable=dict(faces=0, triangles=0), hidden_in_head=dict(faces=0, triangles=0), no_triangles=0)
    kept = []                                           # (material, tris, face_index)
    cad_colours = {}
    for k, (face, tl) in enumerate(zip(faces, per_face)):
        if not tl:
            dropped["no_triangles"] += 1
            continue
        lo, hi = tris_box_mm(tl)
        if lo[0] < CABLE_X_MM:
            dropped["cable"]["faces"] += 1
            dropped["cable"]["triangles"] += len(tl)
            continue
        rmax = max(math.hypot(x, z) for x in (lo[0], hi[0]) for z in (lo[2], hi[2]))
        if HEAD_Y_MM[0] <= lo[1] and hi[1] <= HEAD_Y_MM[1] and rmax < HEAD_CORE_R_MM:
            dropped["hidden_in_head"]["faces"] += 1
            dropped["hidden_in_head"]["triangles"] += len(tl)
            continue
        window = (BRepAdaptor_Surface(face).GetType() == GeomAbs_SurfaceOfRevolution and lo[1] > -21.0
                  and hi[1] < 26.0 and rmax > 49.0)
        c = dev["face_colours"][k] or dev["colour"]
        mat = material_of(c, window)
        e = cad_colours.setdefault(str(dev["face_colours"][k]), dict(material={}, faces=0, triangles=0))
        e["material"][mat] = e["material"].get(mat, 0) + 1
        e["faces"] += 1
        e["triangles"] += len(tl)
        kept.append((mat, tl, k))
    ktris = [t for _, tl, _ in kept for t in tl]
    klo, khi = tris_box_mm(ktris)
    diag = math.sqrt(sum((khi[i] - klo[i]) ** 2 for i in range(3)))
    assert diag > TINY_SHELL_MM

    # base: lowest plane of the kept geometry, and the centre of the faces lying on it
    y_base = klo[1]
    base_faces = [tl for _, tl, _ in kept if tris_box_mm(tl)[1][1] < y_base + 0.01]
    blo, bhi = tris_box_mm([t for tl in base_faces for t in tl])
    cx, cz = (blo[0] + bhi[0]) / 2.0, (blo[2] + bhi[2]) / 2.0
    assert abs(cx) < 0.5 and abs(cz) < 0.5, "base face not centred on the head axis: %s %s" % (cx, cz)
    cx, cz = round(cx, 3), round(cz, 3)
    y_base = round(y_base, 3)

    def to_w(p):                                        # STEP metres -> written metres
        return (-(p[2] - cz / 1000.0), -(p[0] - cx / 1000.0), p[1] - y_base / 1000.0)

    def to_wn(n):
        return (-n[2], -n[0], n[1])

    groups = {}
    for mat, tl, _ in kept:
        groups.setdefault(mat, []).extend((tuple(to_w(p) for p in t), tuple(to_wn(q) for q in nn)) for t, nn in tl)
    decimation = fit_budget(groups)
    assert sum(len(T) for T in groups.values()) <= BUDGET
    files = write_groups(out_dir, groups)

    wl = [min(p[i] for T in groups.values() for t, _ in T for p in t) for i in range(3)]
    wh = [max(p[i] for T in groups.values() for t, _ in T for p in t) for i in range(3)]
    origin_w = [round(-(field["origin_step_mm"][2] - cz) / 1000.0, 5), round(-(field["origin_step_mm"][0] - cx) / 1000.0, 5),
                round((field["origin_step_mm"][1] - y_base) / 1000.0, 5)]
    return dict(
        source=os.path.basename(step), notice=NOTICE,
        frame="written frame (metres): origin at the centre of the mounting base (underside of the housing), z up, "
              "window / scan direction towards -y, x = width; x = -(z_s - cz), y = -(x_s - cx), z = y_s - y_base "
              "(STEP mm; cx = %.3f, cz = %.3f, y_base = %.3f)" % (cx, cz, y_base),
        step_frame="y_s up (optical head on +y_s, mounting base at the lowest y_s), scan field centred on +x_s, "
                   "system plug on -x_s",
        tessellation=dict(deflection_mm=defl, angle_rad=ang), decimation=decimation,
        step_shells=[dict(index=k, path=it["path"], faces=len(it["face_colours"]),
                          role="scan-field clearance volume (not meshed)" if k in slit_idx else "device (meshed)",
                          bbox_brep_mm=[rnd(v, 1) for v in bbox_mm(it["shape"])]) for k, it in enumerate(items)],
        scan_field=field, base=dict(y_base_step_mm=y_base, centre_step_mm=[cx, cz],
                                    base_face_bbox_step_mm=[rnd(blo, 2), rnd(bhi, 2)]),
        dropped=dict(dropped, viewing_slit_shells=len(slit_idx), tiny_shell_threshold_mm=TINY_SHELL_MM,
                     cable_threshold_x_step_mm=CABLE_X_MM, head_core_r_mm=HEAD_CORE_R_MM,
                     reason=dict(cable="faces reaching x_s < %.0f mm: ribbon cable + connector beyond the rear wall"
                                       % CABLE_X_MM,
                                 hidden_in_head="faces entirely inside the head cylinder (behind the optical window)",
                                 viewing_slit="scan-field clearance volumes, up to 9 m wide: not hardware")),
        cad_colours=cad_colours, files=files,
        key_positions=dict(
            device_step_tess_bbox_mm_with_cable=[rnd(lo_all, 2), rnd(hi_all, 2)],
            device_step_tess_bbox_mm_without_cable=[rnd(klo, 2), rnd(khi, 2)],
            written_bbox_mm=dict(min=[round(v * 1000, 2) for v in wl], max=[round(v * 1000, 2) for v in wh],
                                 size=[round((wh[i] - wl[i]) * 1000, 2) for i in range(3)]),
            scan_origin_written_m=origin_w, scan_plane_height_m=origin_w[2],
            scan_direction_written=[0, -1, 0]),
        total_triangles=sum(f["triangles"] for f in files.values()))


# ----------------------------------------------------------------------------------------------- PROTO
def shape_lines(files, indent):
    out = []
    for n in sorted(files):
        f = files[n]
        out.append('%sShape {\n%s  appearance PBRAppearance { baseColor %s roughness %g metalness %g }\n'
                   '%s  geometry Mesh { url "%s/%s" }\n%s  castShadows %s\n%s}'
                   % (indent, indent, " ".join("%g" % c for c in f["colour"]), f["roughness"], f["metalness"],
                      indent, MESH_DIR, n, indent, "TRUE" if f["cast_shadows"] else "FALSE", indent))
    return "\n".join(out)


def proto(meta):
    kp = meta["key_positions"]
    lo, hi = kp["written_bbox_mm"]["min"], kp["written_bbox_mm"]["max"]
    size = kp["written_bbox_mm"]["size"]
    c = [(lo[i] + hi[i]) / 2000.0 for i in range(3)]
    s = [(hi[i] - lo[i]) / 1000.0 for i in range(3)]
    o = kp["scan_origin_written_m"]
    def f4(v):
        t = "%.4f" % v
        return "0.0000" if t == "-0.0000" else t
    return """\
#VRML_SIM R2025a utf8
# Manufacturer CAD model: do not redistribute the derived meshes publicly without the user's agreement.
# Source: SICK AG STEP MICS3-AAAZXXAZ1PXX (microScan3 Core I/O, 4 m protective field range).
# Generated by tools/sick_microscan3_to_meshes.py, do not edit by hand.
# Static safety laser scanner, visual meshes only (no beams / lidar device).
# Frame: origin at the centre of the mounting base (underside of the housing, the face screwed to the stand), z up,
# optical window and scan direction towards -y, x = width.
# Overall %(sx).1f x %(sy).1f x %(sz).1f mm (W x D x H). Scan origin (rotating mirror centre, from the CAD viewing-slit
# cones) at (%(ox)s, %(oy)s, %(oz)s) m, i.e. the scan plane is %(ozmm).1f mm above the origin (above the base).
# boundingObject: one box for the housing.

PROTO SickMicroScan3 [
  field SFVec3f    translation 0 0 0
  field SFRotation rotation    0 0 1 0
  field SFString   name        "SICK microScan3"
]
{
  Solid {
    translation IS translation
    rotation IS rotation
    name IS name
    model "SICK microScan3 Core I/O"
    children [
%(shapes)s
    ]
    boundingObject Pose {
      translation %(cx)s %(cy)s %(cz)s
      children [ Box { size %(bx)s %(by)s %(bz)s } ]
    }
  }
}
""" % dict(sx=size[0], sy=size[1], sz=size[2], ox=f4(o[0]), oy=f4(o[1]), oz=f4(o[2]), ozmm=o[2] * 1000.0,
           shapes=shape_lines(meta["files"], "      "), cx=f4(c[0]), cy=f4(c[1]), cz=f4(c[2]), bx=f4(s[0]), by=f4(s[1]),
           bz=f4(s[2]))


# ----------------------------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("step")
    ap.add_argument("out_dir")
    ap.add_argument("--proto-dir", help="write SickMicroScan3.proto here")
    ap.add_argument("--deflection", type=float, default=DEFL_MM)
    ap.add_argument("--angle", type=float, default=ANGLE_RAD)
    a = ap.parse_args()
    os.makedirs(a.out_dir, exist_ok=True)
    for f in os.listdir(a.out_dir):
        if f.startswith(PREFIX + "_") and f.endswith((".obj", ".json")):
            os.remove(os.path.join(a.out_dir, f))
    meta = convert(a.step, a.out_dir, a.deflection, a.angle)
    with open(os.path.join(a.out_dir, "sms3_microscan3.json"), "w") as fh:
        json.dump(meta, fh, indent=1, sort_keys=True)
        fh.write("\n")
    if a.proto_dir:
        with open(os.path.join(a.proto_dir, "SickMicroScan3.proto"), "w") as fh:
            fh.write(proto(meta))
    print("SICK microScan3: %d triangles in %d files" % (meta["total_triangles"], len(meta["files"])))
    for n, f in sorted(meta["files"].items()):
        print("   %-28s %6d tri" % (n, f["triangles"]))
    print("   dropped:", json.dumps(meta["dropped"]["cable"]), json.dumps(meta["dropped"]["hidden_in_head"]))
    print("   key positions:", json.dumps(meta["key_positions"]))
    print("   scan field:", json.dumps(meta["scan_field"]))


if __name__ == "__main__":
    main()
