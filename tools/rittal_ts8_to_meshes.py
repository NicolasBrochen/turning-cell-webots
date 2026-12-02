#!/usr/bin/env python3
"""Rittal TS 8 enclosure 8806.500 (800 W x 2000 H x 600 D): STEP -> OBJ meshes + JSON + Webots PROTO.

    uv run --no-project --python 3.12 --with cadquery-ocp --with numpy --with fast-simplification \
        python -I tools/rittal_ts8_to_meshes.py \
        "cad/rittal_ts8/TS8 8806.500 (1).stp" protos/meshes/rittal_ts8 \
        --proto-dir protos --terms cad/rittal_ts8/readme-and-terms-of-use-3d-cad-models.txt

Source: CADENAS PARTcommunity / 3DfindIT download (PARTsolutions, STEP AP214, 43 solids, one colour per solid, no
face colours). The STEP header carries 'License CC BY-ND 4.0' and the CADENAS terms of use apply
(https://www.cadenas.de/terms-of-use-3d-cad-models). The terms file is copied next to the meshes (`--terms`).
The meshes are a format conversion (re-tessellation, change of frame, colours re-mapped to a small palette, small
holes filled and their walls dropped): do not redistribute them publicly without agreement.

STEP frame (read with OCP, mm): x_s = width (+-399), y_s = up (0 .. 2000; four lifting parts reach 2064),
z_s = depth (rear panel at z_s = -303, door at z_s = +280 .. +302, door handle / lock up to +320).
The front is the door side: the door is the solid with the most faces (a flanged panel with hundreds of holes),
the rear panel is a plain sheet, and exactly one part (the lock / handle) protrudes beyond the door face; both
are found by rule below and asserted to be on the same side (`front_sign`).
Written frame (metres): origin on the floor (lowest tessellated point) at the centre of the footprint of the frame
profiles (the 4 uprights + base and roof frames), z up, x = width (0.8 m), y = depth (0.6 m), the door towards -y:
x = fs * (x_s - cx), y = -fs * (z_s - cz), z = y_s - y_floor with fs = front_sign (+1 here: a rotation of +90 deg
about x, det +1, winding kept).
The CAD has NO side panels (the 8806.500 set is frame + door + rear panel + roof / base plates + mounting plate)
and NO plinth: the interior is visible from the sides and nothing is hidden as "internal" on that account.
Colour rules (the CAD only carries one colour per solid): CAD 0.523 / (0.546, 0.584, 0.552) -> RAL 7035 light
grey (0.77 0.78 0.76) for the sheet metal; CAD 0.434 -> mid grey (hinges, brackets, floor gland plates);
CAD 0.216 -> dark (lifting parts, rails); CAD 0.098 -> black (mounting plate); the door handle / lock, which the
CAD paints like the door, is forced to dark (assumption). Door and handle are separate meshes (group `door`).
Budget: BUDGET triangles in total (25 000 max), each file under SHADOW_MAX_TRIANGLES. The CAD faces are punched with
hundreds of small holes (cable-entry / fixing grids), which would give ~355 k triangles at 2 mm; so, per solid:
  1. planar faces: inner wires whose bounding diagonal is under HOLE_SHEET_MM (sheet-like solids) or HOLE_PART_MM
     (hardware) are filled, and the faces forming the walls of those holes are dropped; big openings are kept;
  2. the kept faces are meshed together (shared edges); sheet-like solids use a deflection taken from DEFL_LADDER:
     they start at the finest step and, while the total is over BUDGET, the solid with the most triangles moves one
     step down the ladder (coarser);
  3. hardware (hinges, fasteners, brackets, lifting parts, handle: small solids with curved details) is meshed at
     DEFL_LADDER[1] and then quadric-decimated (fast-simplification) to HW_CAP[role] triangles;
  4. if the coarsest ladder is not enough, the hardware roles are dropped, whole roles at a time, in DROP_ORDER
     (listed in the JSON).
Normals: smoothed inside each CAD face only (crisp edges between faces); the decimated hardware gets crease-angle
(CREASE_DEG) normals. Deterministic: same input -> byte-identical output.
"""
import argparse
import json
import math
import os
import shutil

from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.Bnd import Bnd_Box
from OCP.GeomAbs import GeomAbs_Plane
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
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_FORWARD, TopAbs_REVERSED, TopAbs_SHELL, TopAbs_SOLID, TopAbs_WIRE
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.collections import (IndexedDataMap_TopoDS_Shape_List_TopoDS_Shape_TopTools_ShapeMapHasher as EdgeFaceMap,
                             IndexedMap_TopoDS_Shape_TopTools_ShapeMapHasher as ShapeMap)
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool

DIGITS = 6
SHADOW_MAX_TRIANGLES = 21845
BUDGET = 23500                                       # triangles in total (hard limit of the task: 25 000)
NOTICE = ("Rittal TS 8 8806.500 - manufacturer CAD model downloaded from CADENAS PARTcommunity (CADENAS terms of "
          "use, STEP licence field: CC BY-ND 4.0). Do not redistribute the derived meshes publicly without agreement.")
TERMS_SRC_NAME = "readme-and-terms-of-use-3d-cad-models.txt"
TERMS_NAME = "ts8_" + TERMS_SRC_NAME
JSON_NAME = "ts8_rittal_ts8.json"
MESH_DIR = "meshes/rittal_ts8"
PREFIX = "ts8"

HOLE_SHEET_MM = 40.0        # sheet-like solids (largest extent >= SHEET_MIN_MM): fill inner wires below this diagonal
HOLE_PART_MM = 8.0          # hardware: fill inner wires below this diagonal
SHEET_MIN_MM = 400.0
DEFL_LADDER = ((1.0, 0.6), (2.0, 0.8), (4.0, 1.0), (8.0, 1.2))     # (linear deflection mm, angular deflection rad)

# material -> (rgb, roughness, metalness)
MATERIALS = {
    "ral7035": ((0.77, 0.78, 0.76), 0.55, 0.15),     # RAL 7035 light grey, powder coat
    "grey": ((0.43, 0.43, 0.44), 0.5, 0.4),           # hinges, brackets, floor gland plates (CAD 0.434)
    "dark": ((0.16, 0.16, 0.17), 0.5, 0.25),          # lifting parts, rails (CAD 0.216), door handle / lock
    "black": ((0.07, 0.07, 0.075), 0.55, 0.2),        # mounting plate (CAD 0.098)
}
# Hardware: triangles kept per solid after decimation; whole roles are dropped (in this order) only if the coarsest
# tessellation of the sheet-like solids still exceeds BUDGET.
HW_CAP = {"rear_fastener": 150, "hinge": 300, "bracket": 300, "lifting_part": 250, "handle": 500}
DROP_ORDER = ("rear_fastener", "bracket", "hinge", "lifting_part")
CREASE_DEG = 35.0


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
    """Walk the XCAF tree; return [{path, shape (located), colour}] in deterministic order."""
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
            walk(ref, loc.Multiplied(st.GetLocation_s(lab)), col, path)     # instance names are NAUO ids: skip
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
        for kind in (TopAbs_SOLID, TopAbs_SHELL):        # solids, or shells of surface models
            e = TopExp_Explorer(shape, kind)
            while e.More():
                subs.append(e.Current())
                e.Next()
            if subs:
                break
        for s in subs:
            items.append(dict(path=" / ".join(path[1:] + [nm]), shape=s.Moved(loc), colour=shape_colour(s) or col))

    roots = TDF_LabelSequence()
    st.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location(), None, [])
    return items


# ----------------------------------------------------------------------------------------------- geometry helpers
def bbox_mm(shape):
    b = Bnd_Box()
    BRepBndLib.Add_s(shape, b, False)
    lo, hi = b.CornerMin(), b.CornerMax()                 # Bnd_Box.Get() is broken in this OCP
    return [lo.X(), lo.Y(), lo.Z()], [hi.X(), hi.Y(), hi.Z()]


def diag_mm(shape):
    lo, hi = bbox_mm(shape)
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(lo, hi)))


def faces_of(shape):
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        yield TopoDS.Face(e.Current())
        e.Next()


def wires_of(face):
    e = TopExp_Explorer(face, TopAbs_WIRE)
    while e.More():
        yield TopoDS.Wire(e.Current())
        e.Next()


def edges_of(shape):
    e = TopExp_Explorer(shape, TopAbs_EDGE)
    while e.More():
        yield e.Current()
        e.Next()


def face_area(f):
    g = GProp_GProps()
    BRepGProp.SurfaceProperties_s(f, g)
    return g.Mass()


def num(x, digits):
    """Compact fixed-point text: no trailing zeros, no '-0' (smaller OBJ files)."""
    t = ("%.*f" % (digits, x)).rstrip("0").rstrip(".")
    return "0" if t in ("-0", "") else t


def rnd(v, n=4):
    return [round(x, n) for x in v]


def _unit(v):
    n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    return (v[0] / n, v[1] / n, v[2] / n) if n > 1e-15 else (0.0, 0.0, 1.0)


# ----------------------------------------------------------------------------------------------- hole filling
def simplify_solid(shape, hole_mm):
    """Fill the small holes of the planar faces and drop the walls of those holes.
    -> (faces to mesh [(face, planar normal or None)], dict(filled=n, dropped=n, faces=n)).
    A planar face keeps its biggest wire as outer wire (OuterWire_s is not reliable on ring-shaped faces) and the
    inner wires whose bounding diagonal reaches hole_mm; the others are removed. The wires are read on the FORWARD
    face and the rebuilt face gets the original orientation back."""
    ancestors = EdgeFaceMap()
    TopExp.MapShapesAndAncestors_s(shape, TopAbs_EDGE, TopAbs_FACE, ancestors)
    fmap = ShapeMap()
    TopExp.MapShapes_s(shape, TopAbs_FACE, fmap)
    faces = [TopoDS.Face(fmap.FindKey(i)) for i in range(1, fmap.Extent() + 1)]
    planar = {}
    for i, f in enumerate(faces):
        a = BRepAdaptor_Surface(f)
        if a.GetType() == GeomAbs_Plane:
            d = a.Plane().Axis().Direction()
            n = (d.X(), d.Y(), d.Z())
            planar[i] = n if f.Orientation() != TopAbs_REVERSED else (-n[0], -n[1], -n[2])
    new, drop, filled = {}, set(), 0
    for i in sorted(planar):
        f = faces[i]
        f0 = TopoDS.Face(f.Oriented(TopAbs_FORWARD))
        ws = list(wires_of(f0))
        if len(ws) < 2:
            continue
        outer = max(ws, key=diag_mm)
        small = [w for w in ws if w is not outer and not w.IsSame(outer) and diag_mm(w) < hole_mm]
        if not small:
            continue
        mk = BRepBuilderAPI_MakeFace(BRepAdaptor_Surface(f).Plane(), outer, True)
        for w in ws:
            if not w.IsSame(outer) and diag_mm(w) >= hole_mm:
                mk.Add(w)
        nf = mk.Face()
        nf.Orientation(f.Orientation())
        new[i] = nf
        filled += len(small)
        for w in small:                                   # the faces on the other side of the hole edges are walls
            for e in edges_of(w):
                if not ancestors.Contains(e):
                    continue
                for g in ancestors.FindFromKey(e):
                    j = fmap.FindIndex(g) - 1
                    if j < 0 or j == i:
                        continue
                    nj = planar.get(j)
                    if nj is not None and abs(sum(a * b for a, b in zip(nj, planar[i]))) > 0.999:
                        continue                          # coplanar neighbour: not a wall
                    drop.add(j)
    out = []
    for i, f in enumerate(faces):
        if i in drop:
            continue
        out.append((new.get(i, f), planar.get(i)))
    return out, dict(filled=filled, dropped=len(drop), faces=len(faces))


def tessellate_faces(faces, defl, ang):
    """[(face, planar normal)] meshed together (shared edges) -> triangles ((p0,p1,p2), (n0,n1,n2)) in STEP metres."""
    comp = TopoDS_Compound()
    bld = BRep_Builder()
    bld.MakeCompound(comp)
    for f, _ in faces:
        bld.Add(comp, f)
    BRepTools.Clean_s(comp)
    BRepMesh_IncrementalMesh(comp, defl, False, ang, True)
    out = []
    for f, pn in faces:
        lc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, lc)
        if tri is None:
            continue
        tr = lc.Transformation()
        P = []
        for i in range(1, tri.NbNodes() + 1):
            p = tri.Node(i).Transformed(tr)
            P.append((p.X() / 1000.0, p.Y() / 1000.0, p.Z() / 1000.0))
        rev = f.Orientation() == TopAbs_REVERSED
        I = []
        for i in range(1, tri.NbTriangles() + 1):
            a, b, c = tri.Triangle(i).Get()
            ix = (a - 1, c - 1, b - 1) if rev else (a - 1, b - 1, c - 1)
            if pn is not None:                            # planar: the winding must agree with the face normal
                p0, p1, p2 = (P[k] for k in ix)
                u = [p1[j] - p0[j] for j in range(3)]
                v = [p2[j] - p0[j] for j in range(3)]
                cr = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
                if cr[0] * pn[0] + cr[1] * pn[1] + cr[2] * pn[2] < 0:
                    ix = (ix[0], ix[2], ix[1])
            I.append(ix)
        if pn is not None:
            N = [pn] * len(P)
        else:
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
        for ix in I:
            if len(set(ix)) == 3:
                out.append((tuple(P[k] for k in ix), tuple(tuple(N[k]) for k in ix)))
    return out


# ----------------------------------------------------------------------------------------------- decimation
def decimate(tris, target):
    """Weld, quadric-decimate to about `target` triangles and recompute crease-angle normals.
    tris = [((p0,p1,p2), (n0,n1,n2))] -> same format."""
    import numpy as np
    import fast_simplification
    if len(tris) <= target:
        return tris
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
                                          target_reduction=1.0 - target / float(len(F)))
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


# ----------------------------------------------------------------------------------------------- roles and colours
def classify(items, tbox):
    """Role of every solid from its tessellated bounding box (mm, STEP frame) and name.
    -> (roles {k: role}, front_sign, frame_items, info)"""
    ext = {k: [tbox[k][1][i] - tbox[k][0][i] for i in range(3)] for k in tbox}
    ral = {k for k in tbox if items[k]["colour"] is not None and max(abs(c - 0.523) for c in items[k]["colour"]) < 0.01}
    frame = sorted(k for k in ral if max(ext[k]) > 500.0)            # 4 uprights + base and roof frames
    assert len(frame) == 6, "expected 4 uprights + 2 plates in RAL 7035, got %s" % frame
    fb = [[min(tbox[k][0][i] for k in frame), max(tbox[k][1][i] for k in frame)] for i in range(3)]
    cx, cz = (fb[0][0] + fb[0][1]) / 2, (fb[2][0] + fb[2][1]) / 2
    nfaces = {k: items[k]["nfaces"] for k in tbox}
    door = max(sorted(tbox), key=lambda k: nfaces[k])
    assert ext[door][0] > 700 and ext[door][1] > 1800 and ext[door][2] < 40, "door is not a large thin panel"
    door_c = (tbox[door][0][2] + tbox[door][1][2]) / 2 - cz
    fs = 1 if door_c > 0 else -1
    # handle / lock: the solids protruding beyond the outer face of the door
    def beyond(k):
        return (tbox[k][0][2] - tbox[door][1][2] >= -2.0) if fs > 0 else (tbox[k][1][2] - tbox[door][0][2] <= 2.0)
    handle = [k for k in sorted(tbox) if k != door and beyond(k)]
    assert len(handle) == 1, "expected one handle / lock beyond the door face, got %s" % handle
    rear = [k for k in sorted(tbox) if k not in (door,) and ext[k][0] > 700 and ext[k][1] > 1800 and ext[k][2] < 40
            and ((tbox[k][1][2] + tbox[k][0][2]) / 2 - cz) * fs < 0]
    assert len(rear) == 1, "expected one rear panel, got %s" % rear
    roles = {}
    for k in sorted(tbox):
        e, lo, hi = ext[k], tbox[k][0], tbox[k][1]
        if k in frame:
            roles[k] = "frame"
        elif k == door:
            roles[k] = "door"
        elif k == handle[0]:
            roles[k] = "handle"
        elif k == rear[0]:
            roles[k] = "rear_panel"
        elif e[1] < 30 and e[0] > 600 and e[2] > 400 and (lo[1] <= fb[1][0] + 5 or hi[1] >= fb[1][1] - 5):
            roles[k] = "cap_plate"                         # sheet closing the base / roof frame
        elif hi[1] > fb[1][1] + 20:
            roles[k] = "lifting_part"                      # rises above the roof corners (up to y_s = 2064)
        elif max(e) >= SHEET_MIN_MM and lo[1] > fb[1][0] + 20:
            roles[k] = "interior_panel"                    # mounting plate, rails
        elif hi[1] < fb[1][0] + 60 and max(e) >= SHEET_MIN_MM:
            roles[k] = "gland_plate"
        elif abs(((lo[2] + hi[2]) / 2 - cz)) > 250 and abs((lo[0] + hi[0]) / 2 - cx) > 360 and fs * ((lo[2] + hi[2]) / 2 - cz) < 0:
            roles[k] = "rear_fastener"
        elif abs((lo[0] + hi[0]) / 2 - cx) > 360:
            roles[k] = "hinge"                             # door hinges / catches on the side posts
        else:
            roles[k] = "bracket"
    info = dict(frame_items=frame, door=door, handle=handle[0], rear_panel=rear[0], front_sign=fs, frame_box_step_mm=fb)
    return roles, fs, frame, info


def material_of(item, role):
    c = item["colour"]
    if role == "handle":
        return "dark"                                       # assumption: the CAD paints the handle like the door
    if c is None or min(c) > 0.5:
        return "ral7035"
    if max(c) <= 0.12:
        return "black"
    if max(c) <= 0.25:
        return "dark"
    if max(c) <= 0.45:
        return "grey"
    return "ral7035"


def group_of(role):
    return "door" if role in ("door", "handle") else "body"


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
    """groups = {(group, material): [tris]} -> OBJ files (chunked above SHADOW_MAX_TRIANGLES); the file table."""
    files = {}
    for (grp, mat) in sorted(groups):
        tris = groups[(grp, mat)]
        chunks = [tris[i:i + SHADOW_MAX_TRIANGLES] for i in range(0, len(tris), SHADOW_MAX_TRIANGLES)]
        for ci, ch in enumerate(chunks):
            name = "%s_%s_%s%s.obj" % (PREFIX, grp, mat, "_%d" % (ci + 1) if len(chunks) > 1 else "")
            nt, nv, lo, hi = write_obj(os.path.join(out_dir, name),
                                       [NOTICE, "Rittal TS 8 8806.500 - group %s, material %s; metres, z up, door "
                                        "towards -y" % (grp, mat)], ch)
            rgb, rough, metal = MATERIALS[mat]
            files[name] = dict(group=grp, material=mat, colour=list(rgb), roughness=rough, metalness=metal,
                               triangles=nt, vertices=nv, bbox=[rnd(lo), rnd(hi)],
                               cast_shadows=nt <= SHADOW_MAX_TRIANGLES,
                               bytes=os.path.getsize(os.path.join(out_dir, name)))
    return files


def bbox_of(tris):
    lo = [min(p[i] for t, _ in tris for p in t) for i in range(3)]
    hi = [max(p[i] for t, _ in tris for p in t) for i in range(3)]
    return lo, hi


# ----------------------------------------------------------------------------------------------- conversion
def convert(step, out_dir):
    items = collect_items(read_step(step))
    for it in items:
        it["nfaces"] = sum(1 for _ in faces_of(it["shape"]))
    # classification box: from a coarse tessellation (B-rep boxes can be loose)
    tbox, simp = {}, {}
    for k, it in enumerate(items):
        lo, hi = bbox_mm(it["shape"])
        e = max(h - l for l, h in zip(lo, hi))
        it["hole_mm"] = HOLE_SHEET_MM if e >= SHEET_MIN_MM else HOLE_PART_MM
        simp[k] = simplify_solid(it["shape"], it["hole_mm"])
        tris = tessellate_faces(simp[k][0], 4.0, 1.0)
        if tris:
            tbox[k] = [[min(p[i] for t, _ in tris for p in t) * 1000 for i in range(3)],
                       [max(p[i] for t, _ in tris for p in t) * 1000 for i in range(3)]]
    roles, fs, frame, info = classify(items, tbox)
    fb = info["frame_box_step_mm"]
    cx, cz = (fb[0][0] + fb[0][1]) / 2, (fb[2][0] + fb[2][1]) / 2

    # budget: sheet-like solids start at DEFL_LADDER[0] and are coarsened (biggest first) until the total fits;
    # hardware is meshed once at DEFL_LADDER[1] and decimated to HW_CAP[role]
    cache = {}

    def tess(k, lev):
        if roles[k] in HW_CAP:
            lev = 1
        if (k, lev) not in cache:
            tris = tessellate_faces(simp[k][0], *DEFL_LADDER[lev])
            cache[(k, lev)] = decimate(tris, HW_CAP[roles[k]]) if roles[k] in HW_CAP else tris
        return cache[(k, lev)]

    level = {k: 0 for k in sorted(tbox)}
    kept = set(level)
    dropped = []

    def total():
        return sum(len(tess(k, level[k])) for k in sorted(kept))

    while total() > BUDGET:
        cand = [k for k in sorted(kept) if roles[k] not in HW_CAP and level[k] < len(DEFL_LADDER) - 1]
        if cand:
            k = max(cand, key=lambda q: (len(tess(q, level[q])), -q))
            level[k] += 1
            continue
        victims = [r for r in DROP_ORDER if any(roles[k] == r for k in kept)]
        assert victims, "budget cannot be met"
        for k in sorted(kept):
            if roles[k] == victims[0]:
                kept.discard(k)
                dropped.append(k)

    y_floor = min(p[1] for k in kept for t, _ in tess(k, level[k]) for p in t)

    def to_w(p):                                          # STEP metres -> written metres
        return (fs * (p[0] - cx / 1000.0), -fs * (p[2] - cz / 1000.0), p[1] - y_floor)

    def to_wn(n):
        return (fs * n[0], -fs * n[2], n[1])

    groups, parts = {}, []
    for k in sorted(kept):
        mat = material_of(items[k], roles[k])
        grp = group_of(roles[k])
        tris = [(tuple(to_w(p) for p in t), tuple(to_wn(n) for n in nn)) for t, nn in tess(k, level[k])]
        groups.setdefault((grp, mat), []).extend(tris)
        parts.append(dict(index=k, name=items[k]["path"], role=roles[k], group=grp, material=mat,
                          cad_colour=items[k]["colour"], cad_faces=items[k]["nfaces"],
                          holes_filled=simp[k][1]["filled"], faces_dropped=simp[k][1]["dropped"],
                          deflection_mm=DEFL_LADDER[1 if roles[k] in HW_CAP else level[k]][0],
                          decimated_to=HW_CAP.get(roles[k]), triangles=len(tris),
                          bbox_step_mm=[rnd(tbox[k][0], 1), rnd(tbox[k][1], 1)]))
    files = write_groups(out_dir, groups)

    def box_w(ks):                                        # written-frame box (m) of the kept solids `ks`
        pts = [p for k in ks for t, _ in tess(k, level[k]) for p in t]
        w = [to_w(p) for p in pts]
        return [rnd([min(q[i] for q in w) for i in range(3)]), rnd([max(q[i] for q in w) for i in range(3)])]

    all_tris = [t for T in groups.values() for t in T]
    alo, ahi = bbox_of(all_tris)
    flo, fhi = box_w([k for k in frame if k in kept])
    assert len(kept & set(frame)) == 6
    shell = [k for k in kept if roles[k] in ("frame", "cap_plate", "door", "rear_panel")]
    slo, shi = box_w(shell)
    return dict(
        source=os.path.basename(step), notice=NOTICE, terms_file=TERMS_NAME,
        step_licence_field="License CC BY-ND 4.0 (STEP FILE_NAME author); CADENAS terms of use apply",
        frame="written frame: origin on the floor at the centre of the frame footprint, z up, x = width, y = depth, "
              "door towards -y; x = fs*(x_s - cx), y = -fs*(z_s - cz), z = y_s - y_floor (STEP metres), fs = %d, "
              "cx = %.2f mm, cz = %.2f mm, y_floor = %.2f mm" % (fs, cx, cz, y_floor * 1000),
        step_axes=dict(width="x_s", up="y_s", depth="z_s", front="+z_s" if fs > 0 else "-z_s"),
        classification=info, budget=BUDGET, deflection_ladder_mm_rad=[list(d) for d in DEFL_LADDER],
        hole_fill_diagonal_mm=dict(sheet=HOLE_SHEET_MM, hardware=HOLE_PART_MM),
        groups={g: sorted(n for n, f in files.items() if f["group"] == g) for g in ("body", "door")},
        files=files, parts=parts,
        dropped=[dict(index=k, name=items[k]["path"], role=roles[k], reason="over budget at the coarsest deflection")
                 for k in dropped],
        key_positions=dict(
            frame_box=dict(min=flo, max=fhi, size_mm=[round((fhi[i] - flo[i]) * 1000, 1) for i in range(3)]),
            shell_box=dict(min=slo, max=shi, size_mm=[round((shi[i] - slo[i]) * 1000, 1) for i in range(3)]),
            overall=dict(min=rnd(alo), max=rnd(ahi), size_mm=[round((ahi[i] - alo[i]) * 1000, 1) for i in range(3)]),
            nominal_mm="800 x 600 x 2000 (W x D x H, Rittal TS 8 8806.500)"),
        total_triangles=sum(f["triangles"] for f in files.values()))


# ----------------------------------------------------------------------------------------------- PROTO
def shape_lines(files, names, indent):
    out = []
    for n in names:
        f = files[n]
        out.append('%sShape {\n%s  appearance PBRAppearance { baseColor %s roughness %g metalness %g }\n'
                   '%s  geometry Mesh { url "%s/%s" }\n%s  castShadows %s\n%s}'
                   % (indent, indent, " ".join("%g" % c for c in f["colour"]), f["roughness"], f["metalness"],
                      indent, MESH_DIR, n, indent, "TRUE" if f["cast_shadows"] else "FALSE", indent))
    return "\n".join(out)


def proto(meta):
    kp = meta["key_positions"]
    lo, hi = kp["shell_box"]["min"], kp["shell_box"]["max"]
    c = [(lo[i] + hi[i]) / 2 for i in range(3)]
    s = [hi[i] - lo[i] for i in range(3)]
    ov = kp["overall"]["size_mm"]
    order = sorted(meta["files"])
    body = shape_lines(meta["files"], [n for n in order if meta["files"][n]["group"] == "body"], "      ")
    door = shape_lines(meta["files"], [n for n in order if meta["files"][n]["group"] == "door"], "      ")
    return """\
#VRML_SIM R2025a utf8
# license: Manufacturer CAD model (CADENAS terms of use): do not redistribute the derived meshes publicly without the user's agreement
# license url: https://www.cadenas.de/terms-of-use-3d-cad-models
# Source: %(source)s (CADENAS PARTcommunity STEP download, 43 solids; STEP header: License CC BY-ND 4.0).
# Terms copied in protos/%(mdir)s/%(terms)s: keep that file with the meshes.
# generated by tools/rittal_ts8_to_meshes.py, do not edit by hand
# Rittal TS 8 enclosure 8806.500 (800 W x 2000 H x 600 D mm): frame, base and roof plates, door with handle / lock,
# rear panel, mounting plate. No side panels and no plinth in the CAD (the interior is visible from the sides).
# Static, no devices.
# Frame: origin on the floor at the centre of the footprint, z up, x = width (0.8 m), y = depth (0.6 m), the door
# (front, with the handle / lock) towards -y; the handle is at x < 0 (left when facing the door).
# Size: shell (frame + door + rear panel + roof / base plates) %(fx).0f x %(fy).0f x %(fz).0f mm (W x D x H); overall
# %(ox).0f x %(oy).0f x %(oz).0f mm with the handle / lock and the lifting parts on the roof.
# boundingObject: one box for the shell; the handle and the lifting parts protrude beyond it.

PROTO RittalTS8 [
  field SFVec3f    translation 0 0 0
  field SFRotation rotation    0 0 1 0
  field SFString   name        "Rittal TS 8"
]
{
  Solid {
    translation IS translation
    rotation IS rotation
    name IS name
    model "Rittal TS 8 8806.500"
    children [
%(body)s
%(door)s
    ]
    boundingObject Pose {
      translation %(cx).4f %(cy).4f %(cz).4f
      children [ Box { size %(sx).4f %(sy).4f %(sz).4f } ]
    }
  }
}
""" % dict(mdir=MESH_DIR, terms=TERMS_NAME, source=meta["source"], body=body, door=door,
           fx=s[0] * 1000, fy=s[1] * 1000, fz=s[2] * 1000, ox=ov[0], oy=ov[1], oz=ov[2],
           cx=c[0], cy=c[1], cz=c[2], sx=s[0], sy=s[1], sz=s[2])


# ----------------------------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("step")
    ap.add_argument("out_dir")
    ap.add_argument("--proto-dir", help="write RittalTS8.proto here")
    ap.add_argument("--terms", help="CADENAS terms file, copied next to the meshes")
    a = ap.parse_args()
    os.makedirs(a.out_dir, exist_ok=True)
    for f in os.listdir(a.out_dir):
        if f.startswith(PREFIX + "_") and f.endswith(".obj"):
            os.remove(os.path.join(a.out_dir, f))
    meta = convert(a.step, a.out_dir)
    with open(os.path.join(a.out_dir, JSON_NAME), "w") as fh:
        json.dump(meta, fh, indent=1, sort_keys=True)
        fh.write("\n")
    if a.terms:
        shutil.copyfile(a.terms, os.path.join(a.out_dir, TERMS_NAME))
    if a.proto_dir:
        with open(os.path.join(a.proto_dir, "RittalTS8.proto"), "w") as fh:
            fh.write(proto(meta))
    print("total %d triangles in %d files" % (meta["total_triangles"], len(meta["files"])))
    for n, f in sorted(meta["files"].items()):
        print("   %-34s %6d tri" % (n, f["triangles"]))
    for p in meta["parts"]:
        print("   part %2d %-14s %-9s %-8s defl %.0f  %5d tri  holes %4d dropped %4d" % (
            p["index"], p["role"], p["group"], p["material"], p["deflection_mm"], p["triangles"],
            p["holes_filled"], p["faces_dropped"]))
    print("dropped:", [d["index"] for d in meta["dropped"]])
    print("key positions:", json.dumps(meta["key_positions"]))


if __name__ == "__main__":
    main()
