#!/usr/bin/env python3
"""Werma KombiSIGN 71 signal tower (3 lights, 24 V, tube-mounted): STEP -> OBJ meshes + JSON + Webots PROTO.

    uv run --no-project --python 3.12 --with cadquery-ocp --with numpy --with fast-simplification \
        python -I tools/werma_kombisign71_to_meshes.py cad/werma_kombisign71/2181969.stp \
        protos/meshes/werma_kombisign71 --proto-dir protos --meta cad/werma_kombisign71/2181969.txt

Source: Werma KombiSIGN 71 series signal tower, red / yellow / green, 24 V, tube-mounted (Werma 649.240.05, RS stock
no. 2181969), TraceParts export (ST-Developer STEP, one solid of 4301 faces, millimetres). The TraceParts / RS
metadata file (`--meta`) is copied next to the meshes and cited in the PROTO header. The STEP file is downloaded
data: it is only read through OpenCASCADE (OCP), never executed. Manufacturer CAD model: the derived meshes must not
be redistributed publicly without the user's agreement.

STEP frame (read with OCP, mm): z = tower axis (up), x / y = horizontal; the foot sits on z = 0 and the tower is
centred on x = y = 0 (checked: the tessellation bounding box is centred within a tenth of a millimetre).
Written frame (metres): origin at the centre of the mounting foot (its bottom plane), z up, x = x_s - cx, y = y_s - cy,
z = z_s - z_min (a pure translation and mm -> m: winding kept). Overall 70.1 mm diameter (CAD, ribs included) x
298.6 mm high (298.7 mm with the 0.1 mm embossed lettering of the cap, which is dropped).

Stack, bottom to top (z in the STEP frame, mm; the pitch of the lamp elements is derived from the three lenses):
  foot    0 .. 15     mounting flange (disc with four slots)                      -> wks_foot.obj
  tube   15 .. 86.4   pipe stub (diameter 26) and its collar                      -> wks_tube.obj
  base   86.4 .. 113.3  connection element under the first lamp                  -> wks_base.obj
  rings  113.3 .. 282.6 three knurled lamp-element rings and their steps           -> wks_rings.obj
  lenses 41.5 mm tall cylinders (radius 33.1) of the three lamp elements          -> wks_lens_green / yellow / red.obj
  cap    282.6 .. 298.7 top cover                                                  -> wks_cap.obj
Colour rules: the CAD carries only two near-default colours (light grey on 1926 faces, dark grey on 45 small faces)
and no colour on the 2330 face-lettering faces, so colours come from rules: housing (foot, base, rings, cap) dark
grey, tube zinc-plated steel, lenses by stack position: the lowest lens is green, the middle one yellow (amber), the
top one red (usual Werma / EN 60073 order; the order is an assumption, the CAD does not name the lenses).
Lenses: the CAD lens is one cylindrical surface (radius 33.1 mm) with the Werma lettering cut into it (about 1000 tiny
faces per lens, 20 000 triangles in all). The lettering is dropped and each lens is rebuilt as a clean analytic
cylinder of the same radius and z range (smooth radial normals), as three separate meshes so that each lights up on its
own. The cap lettering (embossed 0.1 mm on the top plane) is dropped too, and the top plane is re-made without its
letter holes. The diagonal knurl of the three grip bands (12 mm tall, teeth 34.7 .. 35.1 mm, about 600 faces and
3500 triangles per ring) is replaced by a plain cylinder at the mean tooth radius (35 mm): the teeth are 0.4 mm deep
and the mesher cannot decimate such thin strips. Nothing else is removed (the hollow interior of the stack is kept
as in the CAD). BRepMesh adds no interior vertices to flat faces (IMeshTools_Parameters.InternalVerticesMode False).
Budget: BUDGET triangles for the whole tower and at most 21 845 per file (Webots casts shadows only for meshes up to
21 845 triangles): the dense meshes (flange, base, rings, cap) are welded and decimated (quadric, fast-simplification)
to the per-mesh targets in MESHES (decimation works in metres; it may move boundary vertices by up to ~0.2 mm, the
JSON gives the CAD bounding box and the written one), then normals are recomputed with a crease angle (CREASE_DEG).
Deterministic: same input -> byte-identical output.
"""
import argparse
import json
import math
import os
import shutil

from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.IMeshTools import IMeshTools_Parameters
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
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
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SHELL, TopAbs_SOLID, TopAbs_WIRE
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool

# ----------------------------------------------------------------------------------------------- configuration
UNIT = 0.001                                 # STEP mm -> m
DIGITS = 6                                   # vertex precision in the OBJ (m)
SHADOW_MAX_TRIANGLES = 21845
BUDGET = 15000                               # triangles, whole tower
DEFLECTION_MM = 0.3                          # tessellation: linear deflection (mm) and angular deflection (rad)
ANGLE_RAD = 0.5
CREASE_DEG = 35.0
LENS_SEGMENTS = 72                           # facets around a rebuilt lens
FILE_PREFIX = "wks_"                         # unique basenames: the HTML5 export flattens mesh URLs to meshes/<name>
MESH_DIR = "meshes/werma_kombisign71"
META_NAME = "2181969.txt"
NOTICE = ("Manufacturer CAD model (Werma KombiSIGN 71, 649.240.05 / RS 2181969; TraceParts / RS Components export): "
          "do not redistribute the derived meshes publicly without the user's agreement.")

# zones along the axis (STEP z, mm, relative to the foot bottom)
Z_FOOT_TOP = 15.0                            # foot / tube boundary (centroid z of a face)
Z_TUBE_TOP = 86.4                            # tube / base boundary
Z_BASE_TOP = 113.3                           # base / first ring boundary
CAP_ABOVE_LENS_TOP_MM = 2.38                 # cap starts this far above the top of the highest lens (282.58)
LETTER_BELOW_TOP_MM = 0.3                    # faces this close to the top plane are lettering
KNURL_BAND_MM = (12.5, 0.5)                  # grip band of a lamp element: from lens_bottom - 12.5 to lens_bottom - 0.5
KNURL_MIN_RADIUS_MM = 34.6                   # knurl faces lie entirely at or beyond this radius (teeth 34.7 .. 35.1)
LENS_RADIUS_RANGE = (33.0, 33.3)             # the three lens faces: cylinders of this radius ...
LENS_MIN_SPAN_MM = 30.0                      # ... at least this tall

# material -> (rgb, roughness, metalness, transparency)
MATERIALS = {
    "housing": ((0.14, 0.15, 0.16), 0.5, 0.1, 0.0),       # dark grey plastic housing (assumption, see docstring)
    "steel": ((0.66, 0.67, 0.69), 0.35, 0.85, 0.0),       # tube stub
    "green": ((0.05, 0.50, 0.10), 0.15, 0.0, 0.25),
    "yellow": ((0.85, 0.58, 0.04), 0.15, 0.0, 0.25),
    "red": ((0.62, 0.04, 0.04), 0.15, 0.0, 0.25),
}
# mesh name -> (material, target triangles or None = keep as tessellated)
MESHES = {
    "foot": ("housing", 2800), "tube": ("steel", None), "base": ("housing", 1500), "rings": ("housing", 7000),
    "cap": ("housing", 1300), "lens_green": ("green", None), "lens_yellow": ("yellow", None),
    "lens_red": ("red", None),
}
LENS_NAMES = ("lens_green", "lens_yellow", "lens_red")        # bottom -> top
LIGHT_FIELD = {"lens_green": "greenLight", "lens_yellow": "orangeLight", "lens_red": "redLight"}
BOUNDING_RADIUS_MARGIN = 0.0005              # m, added to the largest radius for the boundingObject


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
    """Walk the XCAF tree; return [dict(path, shape (located solid / shell), colour, face_colours)] in order."""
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


def faces_of(shape):
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        yield TopoDS.Face(e.Current())
        e.Next()


def tess_face(face):
    """Triangles [(p0, p1, p2)] (STEP mm, outward winding) of an already meshed face."""
    lc = TopLoc_Location()
    tri = BRep_Tool.Triangulation_s(face, lc)
    if tri is None:
        return []
    tr = lc.Transformation()
    P = []
    for i in range(1, tri.NbNodes() + 1):
        p = tri.Node(i).Transformed(tr)
        P.append((p.X(), p.Y(), p.Z()))
    rev = face.Orientation() == TopAbs_REVERSED
    out = []
    for i in range(1, tri.NbTriangles() + 1):
        a, b, c = tri.Triangle(i).Get()
        ix = (a - 1, c - 1, b - 1) if rev else (a - 1, b - 1, c - 1)
        out.append(tuple(P[k] for k in ix))
    return out


def normal_sum(tris):
    s = [0.0, 0.0, 0.0]
    for p0, p1, p2 in tris:
        u = [p1[j] - p0[j] for j in range(3)]
        v = [p2[j] - p0[j] for j in range(3)]
        s[0] += u[1] * v[2] - u[2] * v[1]
        s[1] += u[2] * v[0] - u[0] * v[2]
        s[2] += u[0] * v[1] - u[1] * v[0]
    return s


def bbox_of(tris):
    pts = [p for t in tris for p in t]
    return [min(p[i] for p in pts) for i in range(3)], [max(p[i] for p in pts) for i in range(3)]


def mesh_shape(shape):
    """Serial (deterministic) BRepMesh without the internal vertices that BRepMesh adds inside planar faces: flat
    faces are triangulated from their boundary only (the large annuli of this CAD would otherwise get 1600 triangles)."""
    prm = IMeshTools_Parameters()
    prm.Deflection = DEFLECTION_MM
    prm.Angle = ANGLE_RAD
    prm.Relative = False
    prm.InParallel = False
    prm.InternalVerticesMode = False
    BRepMesh_IncrementalMesh(shape, prm)


def read_faces(step):
    """Every face of the CAD as dict(idx, colour, kind, radius, tris (mm), lo, hi); holes of the top plane are removed
    by `remake_top_plane` later. Faces are meshed one by one (serial meshing: deterministic)."""
    items = collect_items(read_step(step))
    assert len(items) == 1, "expected one solid, got %d" % len(items)
    it = items[0]
    mesh_shape(it["shape"])
    faces = []
    for k, f in enumerate(faces_of(it["shape"])):
        tris = tess_face(f)
        if not tris:
            continue
        a = BRepAdaptor_Surface(f)
        t = a.GetType()
        kind = "cylinder" if t == GeomAbs_Cylinder else "plane" if t == GeomAbs_Plane else "other"
        radius = a.Cylinder().Radius() if kind == "cylinder" else None
        lo, hi = bbox_of(tris)
        faces.append(dict(idx=k, face=f, colour=it["face_colours"][k] if k < len(it["face_colours"]) else None,
                          kind=kind, radius=radius, tris=tris, lo=lo, hi=hi))
    return faces, it


def remake_top_plane(f):
    """Top plane without its inner wires (lettering holes): -> triangles (mm, same orientation as the original)."""
    face = f["face"]
    ow = BRepTools.OuterWire_s(face)
    new = BRepBuilderAPI_MakeFace(ow, True).Face()
    mesh_shape(new)
    tris = tess_face(new)
    ref, got = normal_sum(f["tris"]), normal_sum(tris)
    if sum(a * b for a, b in zip(ref, got)) < 0:                 # keep the orientation of the CAD face
        tris = [(t[0], t[2], t[1]) for t in tris]
    n_inner = sum(1 for _ in _wires(face)) - 1
    return tris, n_inner


def _wires(face):
    w = TopExp_Explorer(face, TopAbs_WIRE)
    while w.More():
        yield w.Current()
        w.Next()


# ----------------------------------------------------------------------------------------------- meshing helpers
def lens_mesh(radius, z0, z1, segments):
    """Open cylinder band of the given radius between z0 and z1 (mm), outward winding -> [(tri, normals)]."""
    out = []
    for i in range(segments):
        a0, a1 = 2 * math.pi * i / segments, 2 * math.pi * (i + 1) / segments
        c0, s0, c1, s1 = math.cos(a0), math.sin(a0), math.cos(a1), math.sin(a1)
        p = [(radius * c0, radius * s0, z0), (radius * c1, radius * s1, z0),
             (radius * c1, radius * s1, z1), (radius * c0, radius * s0, z1)]
        n = [(c0, s0, 0.0), (c1, s1, 0.0), (c1, s1, 0.0), (c0, s0, 0.0)]
        out.append(((p[0], p[1], p[2]), (n[0], n[1], n[2])))
        out.append(((p[0], p[2], p[3]), (n[0], n[2], n[3])))
    return out


def weld(tris):
    """[(p0, p1, p2)] (any unit) -> (vertices, faces) with equal points merged (rounded to 1e-7)."""
    vid, V, F = {}, [], []
    for t in tris:
        f = []
        for p in t:
            key = tuple(round(c, 7) for c in p)
            if key not in vid:
                vid[key] = len(V)
                V.append(key)
            f.append(vid[key])
        if len(set(f)) == 3:
            F.append(f)
    return V, F


def simplify(V, F, target):
    """Quadric decimation to at most `target` triangles (retries with a stronger reduction if needed)."""
    import numpy as np
    import fast_simplification
    Va, Fa = np.array(V, dtype=np.float64), np.array(F, dtype=np.int64)
    red = 1.0 - target / float(len(F))
    for _ in range(6):
        V2, F2 = fast_simplification.simplify(Va, Fa, target_reduction=min(red, 0.99))
        if len(F2) <= target:
            break
        red += 0.5 * (1.0 - red) * 0.2 + 0.01
    return np.asarray(V2, dtype=np.float64), np.asarray(F2, dtype=np.int64)


def crease_normals(V2, F2):
    """Per-corner normals with a crease angle -> [((p0,p1,p2), (n0,n1,n2))]."""
    import numpy as np
    V2 = np.asarray(V2, dtype=np.float64)
    F2 = np.asarray(F2, dtype=np.int64)
    fn = np.cross(V2[F2[:, 1]] - V2[F2[:, 0]], V2[F2[:, 2]] - V2[F2[:, 0]])      # area-weighted face normals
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


def num(x, digits):
    """Compact fixed-point text: no trailing zeros, no '-0' (smaller OBJ files)."""
    t = ("%.*f" % (digits, x)).rstrip("0").rstrip(".")
    return "0" if t in ("-0", "") else t


def rnd(v, n=4):
    return [round(x, n) for x in v]


def write_obj(path, header, tris):
    """tris = [((p0,p1,p2), (n0,n1,n2))] in metres -> OBJ with shared (vertex, normal) pairs."""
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


# ----------------------------------------------------------------------------------------------- conversion
def convert(step, out_dir):
    faces, item = read_faces(step)
    alo, ahi = bbox_of([t for f in faces for t in f["tris"]])
    cx, cy, z_min = (alo[0] + ahi[0]) / 2, (alo[1] + ahi[1]) / 2, alo[2]
    assert abs(cx) < 0.1 and abs(cy) < 0.1 and abs(z_min) < 0.1, "tower not centred on the STEP z axis / origin"

    def shift(p):                                     # STEP mm -> written frame, still mm
        return (p[0] - cx, p[1] - cy, p[2] - z_min)
    for f in faces:
        f["tris"] = [tuple(shift(p) for p in t) for t in f["tris"]]
        f["lo"], f["hi"] = bbox_of(f["tris"])
        f["zc"] = (f["lo"][2] + f["hi"][2]) / 2
        f["rmax"] = max(math.hypot(p[0], p[1]) for t in f["tris"] for p in t)

    # --- the three lenses: big cylindrical faces of radius ~33.1 mm
    lens = sorted((f for f in faces if f["kind"] == "cylinder" and LENS_RADIUS_RANGE[0] < f["radius"] < LENS_RADIUS_RANGE[1]
                   and f["hi"][2] - f["lo"][2] > LENS_MIN_SPAN_MM), key=lambda f: f["zc"])
    assert len(lens) == 3, "expected 3 lens faces, got %d" % len(lens)
    lens_ids = {id(f) for f in lens}
    lens_z = [(f["lo"][2], f["hi"][2]) for f in lens]
    lens_r = [f["radius"] for f in lens]
    pitch = [lens_z[1][0] - lens_z[0][0], lens_z[2][0] - lens_z[1][0]]
    assert abs(pitch[0] - pitch[1]) < 0.05, "lens pitch is not regular: %s" % pitch
    z_cap = lens_z[2][1] + CAP_ABOVE_LENS_TOP_MM

    # --- top plane (cap): largest planar face at the highest z; lettering = every other face close to that plane
    z_top = max(f["hi"][2] for f in faces)
    top_plane = max((f for f in faces if f["kind"] == "plane" and f["hi"][2] - f["lo"][2] < 0.01
                     and f["zc"] > z_top - 0.2), key=lambda f: len(f["tris"]))

    groups = {k: [] for k in MESHES}
    dropped = dict(lens_lettering=dict(faces=0, triangles=0), cap_lettering=dict(faces=0, triangles=0),
                   knurl_teeth=dict(faces=0, triangles=0))
    bands = [(a - KNURL_BAND_MM[0], a - KNURL_BAND_MM[1]) for a, _ in lens_z]
    knurl_r = []
    cad_colours = {}
    top_holes = 0
    margin = []
    for f in faces:
        c = cad_colours.setdefault(str(f["colour"]), dict(faces=0, triangles=0))
        c["faces"] += 1
        c["triangles"] += len(f["tris"])
        if id(f) in lens_ids:
            continue
        zc, z0, z1 = f["zc"], f["lo"][2], f["hi"][2]
        if any(a < zc < b for a, b in lens_z):                       # lettering cut into / printed on a lens
            assert f["rmax"] > 32.9, "unexpected inner face in a lens zone"
            dropped["lens_lettering"]["faces"] += 1
            dropped["lens_lettering"]["triangles"] += len(f["tris"])
            continue
        if (z1 - z0 > 0.01 and any(a - 0.01 <= z0 and z1 <= b + 0.01 for a, b in bands)
                and min(math.hypot(p[0], p[1]) for t in f["tris"] for p in t) >= KNURL_MIN_RADIUS_MM):
            dropped["knurl_teeth"]["faces"] += 1                    # diagonal knurl of the grip band
            dropped["knurl_teeth"]["triangles"] += len(f["tris"])
            knurl_r.extend(math.hypot(p[0], p[1]) for t in f["tris"] for p in t)
            continue
        if f is top_plane:
            tris, top_holes = remake_top_plane(f)
            tris = [tuple(shift(p) for p in t) for t in tris]
            groups["cap"].extend(tris)
            continue
        if z0 >= top_plane["zc"] - LETTER_BELOW_TOP_MM:                # lettering on the top plane
            dropped["cap_lettering"]["faces"] += 1
            dropped["cap_lettering"]["triangles"] += len(f["tris"])
            continue
        if zc >= z_cap:
            name = "cap"
        elif zc < Z_FOOT_TOP:
            name = "foot"
        elif zc < Z_TUBE_TOP:
            name = "tube"
        elif zc < Z_BASE_TOP:
            name = "base"
        else:
            name = "rings"
        margin.append(min(abs(zc - Z_FOOT_TOP), abs(zc - Z_TUBE_TOP), abs(zc - Z_BASE_TOP), abs(zc - z_cap)))
        groups[name].extend(f["tris"])

    # --- knurled grip bands -> plain cylinders at the mean tooth radius
    knurl_r.sort()
    r_knurl = sum(knurl_r) / len(knurl_r)
    for a, b in bands:
        groups["rings"].extend(t for t, _ in lens_mesh(r_knurl, a, b, LENS_SEGMENTS))
    dropped["knurl_teeth"]["replaced_by_cylinder_radius_mm"] = round(r_knurl, 3)

    # --- lens meshes: rebuilt cylinders (tri, normals) already
    lens_tris = {}
    for name, (z0, z1), r in zip(LENS_NAMES, lens_z, lens_r):
        lens_tris[name] = lens_mesh(r, z0, z1, LENS_SEGMENTS)

    # --- decimation, normals, metres
    decim = {}
    final = {}
    for name, (mat, target) in MESHES.items():
        if name in lens_tris:
            final[name] = lens_tris[name]
            decim[name] = dict(before=len(final[name]), after=len(final[name]), method="analytic cylinder")
            continue
        # weld and decimate in metres: the quadric error threshold of fast-simplification is not scale invariant
        # (in millimetres nothing collapses and the rings stay at 20 000 triangles)
        V, F = weld([tuple(tuple(c * UNIT for c in p) for p in t) for t in groups[name]])
        before = len(F)
        if target is not None and before > target:
            V2, F2 = simplify(V, F, target)
            method = "quadric decimation to <= %d" % target
        else:
            V2, F2, method = V, F, "as tessellated"
        final[name] = crease_normals(V2, F2)
        decim[name] = dict(before=before, after=len(final[name]), method=method)
    unit = UNIT
    for n in lens_tris:                                   # the rebuilt lenses are still in mm
        final[n] = [(tuple(tuple(c * unit for c in p) for p in t), nn) for t, nn in final[n]]

    files = {}
    for name, (mat, _) in MESHES.items():
        fname = "%s%s.obj" % (FILE_PREFIX, name)
        rgb, rough, metal, transp = MATERIALS[mat]
        nt, nv, lo, hi = write_obj(os.path.join(out_dir, fname),
                                   ["Werma KombiSIGN 71 (649.240.05, RS 2181969) - %s, material %s; metres; origin "
                                    "at the centre of the foot bottom, z up" % (name, mat), NOTICE], final[name])
        files[fname] = dict(part=name, material=mat, colour=list(rgb), roughness=rough, metalness=metal,
                            transparency=transp, triangles=nt, vertices=nv, bbox_m=[rnd(lo, 5), rnd(hi, 5)],
                            cast_shadows=(nt <= SHADOW_MAX_TRIANGLES and transp == 0.0),
                            light_field=LIGHT_FIELD.get(name), bytes=os.path.getsize(os.path.join(out_dir, fname)))
    total = sum(f["triangles"] for f in files.values())
    assert total <= BUDGET, "budget exceeded: %d > %d" % (total, BUDGET)
    assert all(f["triangles"] <= SHADOW_MAX_TRIANGLES for f in files.values())

    all_tris = [t for n in final for t, _ in final[n]]
    glo, ghi = bbox_of(all_tris)
    lens_info = []
    for name, (z0, z1), r in zip(LENS_NAMES, lens_z, lens_r):
        lens_info.append(dict(mesh="%s%s.obj" % (FILE_PREFIX, name), field=LIGHT_FIELD[name], radius_m=round(r * unit, 5),
                              z_min_m=round(z0 * unit, 5), z_max_m=round(z1 * unit, 5),
                              z_centre_m=round((z0 + z1) / 2 * unit, 5)))
    return dict(
        source=os.path.basename(step), notice=NOTICE,
        frame="origin at the centre of the mounting foot (bottom plane), z up (tower axis); x = x_s - %.3f, y = y_s - %.3f, "
              "z = z_s - %.3f (STEP mm), then mm -> m; winding kept" % (cx, cy, z_min),
        tessellation=dict(deflection_mm=DEFLECTION_MM, angle_rad=ANGLE_RAD, crease_deg=CREASE_DEG,
                          lens_segments=LENS_SEGMENTS),
        decimation=decim, files=files, total_triangles=total, budget=BUDGET, cad_colours=cad_colours,
        dropped=dropped, top_plane_letter_holes_filled=top_holes,
        zone_limits_mm=dict(foot_top=Z_FOOT_TOP, tube_top=Z_TUBE_TOP, base_top=Z_BASE_TOP, cap_bottom=round(z_cap, 3),
                            smallest_centroid_margin_to_a_limit=round(min(margin), 3)),
        lenses=lens_info,
        key_positions=dict(
            min_m=rnd(glo, 5), max_m=rnd(ghi, 5),
            size_mm=[round((ghi[i] - glo[i]) / unit, 2) for i in range(3)],
            overall_height_m=round(ghi[2] - glo[2], 5),
            max_radius_m=round(max(math.hypot(p[0], p[1]) for t in all_tris for p in t), 5),
            cad_tessellation_bbox_mm=dict(min=rnd(alo, 3), max=rnd(ahi, 3),
                                          size=[round(ahi[i] - alo[i], 3) for i in range(3)]),
            lens_pitch_mm=round(pitch[0], 3),
            datasheet="Werma KombiSIGN 71 tube-mounted: about 70 mm diameter (3 elements + base + cap)"))


# ----------------------------------------------------------------------------------------------- PROTO
def proto_text(meta):
    kp = meta["key_positions"]
    height = kp["overall_height_m"]
    radius = kp["max_radius_m"] + BOUNDING_RADIUS_MARGIN
    lens_by_mesh = {l["mesh"]: l for l in meta["lenses"]}
    shapes = []
    for fname, f in sorted(meta["files"].items(), key=lambda kv: list(MESHES).index(kv[1]["part"])):
        light = f["light_field"]
        app = "baseColor %s roughness %g metalness %g" % (" ".join("%g" % c for c in f["colour"]), f["roughness"],
                                                        f["metalness"])
        if light:
            app += " transparency %g emissiveColor IS %s" % (f["transparency"], light)
        shapes.append("      Shape {\n        appearance PBRAppearance { %s }\n"
                      "        geometry Mesh { url \"%s/%s\" }\n        castShadows %s\n      }"
                      % (app, MESH_DIR, fname, "TRUE" if f["cast_shadows"] else "FALSE"))
    zs = ", ".join("%s %.1f mm" % (l["field"], l["z_centre_m"] * 1000) for l in meta["lenses"])
    return """#VRML_SIM R2025a utf8
# license: Manufacturer CAD model (TraceParts / RS Components export): do not redistribute the derived meshes publicly
# without the user's agreement.
# Source: Werma KombiSIGN 71 signal tower, red / yellow / green, 24 V, tube-mounted (Werma 649.240.05, RS stock no.
# 2181969), TraceParts STEP export (%(source)s); metadata copied in protos/meshes/werma_kombisign71/%(meta)s.
# Generated by tools/werma_kombisign71_to_meshes.py from that STEP file; do not edit by hand.
# Static (no physics). Frame: origin at the centre of the mounting foot (bottom of the base), z up along the tower axis.
# Overall height %(h).1f mm, diameter %(d).1f mm. Lens centres (z above the origin): %(zs)s.
# Light fields (same as HaasST20: plain IS links, supervisor driven): emissive colour of the lens, 0 0 0 = lamp off
# (dim translucent lens), a colour such as 0 1 0 = lamp glowing. Stack order, bottom to top: green, orange (yellow),
# red (assumption: the CAD does not name the lenses). Lettering of the CAD is not modelled.
# boundingObject: one cylinder (radius %(r).4f m) around the whole tower.

PROTO WermaKombiSign71 [
  field SFVec3f    translation 0 0 0
  field SFRotation rotation    0 0 1 0
  field SFString   name        "Werma KombiSIGN 71"
  field SFColor    greenLight  0 0 0   # emissive colour of the green lens (lowest)
  field SFColor    orangeLight 0 0 0   # emissive colour of the yellow / amber lens (middle)
  field SFColor    redLight    0 0 0   # emissive colour of the red lens (top)
]
{
  Solid {
    translation IS translation
    rotation IS rotation
    name IS name
    model "Werma KombiSIGN 71"
    children [
%(shapes)s
    ]
    boundingObject Pose {
      translation 0 0 %(hc).5f
      children [ Cylinder { radius %(r).4f height %(h_m).5f } ]
    }
  }
}
""" % dict(source=meta["source"], meta=META_NAME, h=height * 1000, d=kp["cad_tessellation_bbox_mm"]["size"][0], zs=zs, r=radius,
           shapes="\n".join(shapes), hc=height / 2, h_m=height)


# ----------------------------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("step")
    ap.add_argument("out_dir")
    ap.add_argument("--proto-dir", help="write WermaKombiSign71.proto here")
    ap.add_argument("--meta", help="TraceParts / RS metadata txt, copied next to the meshes (%s)" % META_NAME)
    a = ap.parse_args()
    os.makedirs(a.out_dir, exist_ok=True)
    for f in os.listdir(a.out_dir):
        if f.startswith(FILE_PREFIX) and f.endswith(".obj"):
            os.remove(os.path.join(a.out_dir, f))
    meta = convert(a.step, a.out_dir)
    with open(os.path.join(a.out_dir, "werma_kombisign71.json"), "w") as fh:
        json.dump(meta, fh, indent=1, sort_keys=True)
        fh.write("\n")
    if a.meta:
        shutil.copyfile(a.meta, os.path.join(a.out_dir, META_NAME))
    if a.proto_dir:
        with open(os.path.join(a.proto_dir, "WermaKombiSign71.proto"), "w") as fh:
            fh.write(proto_text(meta))
    print("total: %d triangles in %d files (budget %d)" % (meta["total_triangles"], len(meta["files"]), BUDGET))
    for n, f in sorted(meta["files"].items()):
        print("   %-24s %6d tri" % (n, f["triangles"]))
    print("key positions:", json.dumps(meta["key_positions"]))
    print("lenses:", json.dumps(meta["lenses"]))
    print("dropped:", json.dumps(meta["dropped"]))


if __name__ == "__main__":
    main()
