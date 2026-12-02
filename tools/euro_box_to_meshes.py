#!/usr/bin/env python3
"""Euro stacking container 600 x 400 x 220 mm: STEP -> OBJ mesh + JSON + Webots PROTO (EuroBox600).

    uv run --no-project --python 3.12 --with cadquery-ocp python -I tools/euro_box_to_meshes.py \
        "cad/euro_box/Euro Box 600x400x220.stp" protos/meshes/euro_box --proto protos/EuroBox600.proto

Source: vendor STEP file (one closed solid named "Rako Box 600x400x220", 172 faces, 124 planes + 48 cylinders, no
colours, no names), read with OCP in mm. It is untrusted downloaded data: it is only parsed by OCC, never executed.
Vendor CAD model: do not redistribute the derived meshes publicly without the user's agreement.

Source frame (STEP, mm): x = long side 0..600, y = short side 0..400, z = up 0..220, opening on +z. The box is a thin
shell: a 3 mm skin everywhere (floor z 0..3, walls 18..21 mm from the outer envelope), hollow double-skin bands with
ribs on the outer side between z = 11 and 170, a 3 mm top lip at z = 217..220, handle pockets in the two short sides.
Written frame (metres): origin on the floor-contact plane (z = 0) at the centre of the footprint (the 600 x 400
envelope and the 564 x 364 contact patch share the centre), x = long side, y = short side, z up:
x = x_s - 300 mm, y = y_s - 200 mm, z = z_s (a pure translation: winding and normals kept).
Colours: none in the CAD -> a single plastic body mesh; the PROTO field `color` is applied through the appearance
baseColor (default blue 0.1 0.3 0.65) so that the cell can colour the blank crate blue and the finished crate green.
Collision (PROTO boundingObject, no lid): the floor and the four walls as five separate boxes of the structural skin
measured on the CAD by ray casting on the mesh (wall and floor thickness, inner clear dimensions and floor height are
measured, not typed in; the script asserts that all samples agree). The outer ribs / lip (up to 18 mm beyond the
structural wall) are left out of the collision: inflate the boxes where a safety margin is needed.
Budget: <= BUDGET triangles in total (the CAD is small: no decimation), each file <= SHADOW_MAX_TRIANGLES (Webots casts
shadows only for meshes up to 21 845 triangles; bigger files are split in chunks). Deterministic: same input ->
byte-identical output (tessellation is run single-threaded).
"""
import argparse
import hashlib
import json
import os
import sys

from OCP.BRep import BRep_Tool
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.Bnd import Bnd_Box
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_Label
try:
    from OCP.TDF import TDF_LabelSequence
except ImportError:                       # recent OCP: NCollection sequences live in OCP.collections
    from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool

DEFLECTION_MM = 0.1                    # linear deflection of the tessellation (corner radius is only 2 mm)
ANGLE_RAD = 0.3                        # angular deflection
DIGITS = 6
BUDGET = 15000                         # triangles for the whole object
SHADOW_MAX_TRIANGLES = 21845
MESH_DIR = "meshes/euro_box"
PREFIX = "eb600"
EXPECTED_BBOX_MM = (600.0, 400.0, 220.0)
BODY = ("plastic", (0.1, 0.3, 0.65), 0.55, 0.0)          # name, default colour, roughness, metalness
NOTICE = "Vendor CAD model: do not redistribute the derived meshes publicly without the user's agreement."


# ----------------------------------------------------------------------------------------------- STEP reading
def read_step(path):
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    rd = STEPCAFControl_Reader()
    rd.SetColorMode(True)
    rd.SetNameMode(True)
    assert rd.ReadFile(path) == IFSelect_RetDone, "cannot read " + path
    rd.Transfer(doc)
    return doc


def collect_solids(doc):
    """Walk the XCAF tree; return the located solids [shape] in deterministic order."""
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    out = []

    def walk(lab, loc):
        if st.IsReference_s(lab):
            ref = TDF_Label()
            st.GetReferredShape_s(lab, ref)
            walk(ref, loc.Multiplied(st.GetLocation_s(lab)))
            return
        if st.IsAssembly_s(lab):
            seq = TDF_LabelSequence()
            st.GetComponents_s(lab, seq)
            for i in range(1, seq.Length() + 1):
                walk(seq.Value(i), loc)
            return
        e = TopExp_Explorer(st.GetShape_s(lab), TopAbs_SOLID)
        while e.More():
            out.append(e.Current().Moved(loc))
            e.Next()

    roots = TDF_LabelSequence()
    st.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location())
    return out


def bbox_mm(shape):
    b = Bnd_Box()
    BRepBndLib.Add_s(shape, b, False)
    lo, hi = b.CornerMin(), b.CornerMax()                 # Bnd_Box.Get() is broken in this OCP
    return [lo.X(), lo.Y(), lo.Z()], [hi.X(), hi.Y(), hi.Z()]


def faces_of(shape):
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        yield TopoDS.Face(e.Current())
        e.Next()


def volume_mm3(shape):
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, g)
    return g.Mass()


def _unit(v):
    n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) ** 0.5
    return (v[0] / n, v[1] / n, v[2] / n) if n > 1e-15 else (0.0, 0.0, 1.0)


def tessellate(shape, defl, ang):
    """-> [((p0, p1, p2), (n0, n1, n2))] in STEP mm, faces in B-rep order. Vertex normals are smoothed inside each
    face only (area weighted), so that edges between faces stay crisp whatever the importer does."""
    BRepMesh_IncrementalMesh(shape, defl, False, ang, False)      # not in parallel: deterministic
    out = []
    for face in faces_of(shape):
        lc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, lc)
        if tri is None:
            continue
        tr = lc.Transformation()
        P = []
        for i in range(1, tri.NbNodes() + 1):
            p = tri.Node(i).Transformed(tr)
            P.append((p.X(), p.Y(), p.Z()))
        rev = face.Orientation() == TopAbs_REVERSED
        I = []
        for i in range(1, tri.NbTriangles() + 1):
            a, b, c = tri.Triangle(i).Get()              # 1-based per face
            I.append((a - 1, c - 1, b - 1) if rev else (a - 1, b - 1, c - 1))
        N = [[0.0, 0.0, 0.0] for _ in P]
        for ix in I:
            p0, p1, p2 = (P[q] for q in ix)
            u = [p1[j] - p0[j] for j in range(3)]
            v = [p2[j] - p0[j] for j in range(3)]
            n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
            for q in ix:
                for j in range(3):
                    N[q][j] += n[j]
        N = [_unit(n) for n in N]
        out.extend((tuple(P[q] for q in ix), tuple(N[q] for q in ix)) for ix in I)
    return out


# ----------------------------------------------------------------------------------------------- measuring
def ray_hits(tris, axis, origin, eps=1e-9):
    """Sorted, de-duplicated coordinates (along `axis`) where the line through `origin` parallel to `axis` crosses the
    triangle mesh (mm). The origin component along `axis` is ignored."""
    u, v = [i for i in range(3) if i != axis]
    ou, ov = origin[u], origin[v]
    hits = []
    for (p0, p1, p2), _ in tris:
        d = (p1[u] - p0[u]) * (p2[v] - p0[v]) - (p1[v] - p0[v]) * (p2[u] - p0[u])
        if abs(d) < eps:
            continue
        l1 = ((ou - p0[u]) * (p2[v] - p0[v]) - (ov - p0[v]) * (p2[u] - p0[u])) / d
        l2 = ((p1[u] - p0[u]) * (ov - p0[v]) - (p1[v] - p0[v]) * (ou - p0[u])) / d
        l0 = 1.0 - l1 - l2
        if min(l0, l1, l2) >= -1e-9:
            hits.append(l0 * p0[axis] + l1 * p1[axis] + l2 * p2[axis])
    out = []
    for h in sorted(hits):
        if not out or abs(h - out[-1]) > 1e-4:
            out.append(h)
    return out


def measure(tris):
    """Structural walls, floor and inner clear volume by ray casting (mm, STEP frame). Samples avoid the handle
    pockets (short sides, z 134..167, |y - 200| < 55). Every sample must give the same numbers."""
    xs, ys, fl = [], [], []
    for z in (20.0, 60.0, 100.0, 200.0, 210.0):
        for y in (100.3, 200.3, 300.3):
            h = ray_hits(tris, 0, (0, y, z))
            assert len(h) == 4, ("x ray", z, y, h)
            xs.append(h)
        for x in (150.3, 300.3, 450.3):
            h = ray_hits(tris, 1, (x, 0, z))
            assert len(h) == 4, ("y ray", z, x, h)
            ys.append(h)
    for x in (60.3, 150.3, 300.3, 450.3, 540.3):
        for y in (60.3, 200.3, 340.3):
            h = ray_hits(tris, 2, (x, y, 0))
            assert len(h) == 2, ("z ray", x, y, h)
            fl.append(h)

    def agree(rows, k):
        vals = [r[k] for r in rows]
        assert max(vals) - min(vals) < 0.01, "ray samples disagree: %s" % vals
        return round(sum(vals) / len(vals), 3)

    return dict(
        x_wall_lo=(agree(xs, 0), agree(xs, 1)), x_wall_hi=(agree(xs, 2), agree(xs, 3)),
        y_wall_lo=(agree(ys, 0), agree(ys, 1)), y_wall_hi=(agree(ys, 2), agree(ys, 3)),
        floor=(agree(fl, 0), agree(fl, 1)), samples=len(xs) + len(ys) + len(fl))


# ----------------------------------------------------------------------------------------------- writing
def num(x, digits):
    """Compact fixed-point text: no trailing zeros, no '-0' (smaller OBJ files)."""
    t = ("%.*f" % (digits, x)).rstrip("0").rstrip(".")
    return "0" if t in ("-0", "") else t


def rnd(v, n=4):
    return [round(x, n) for x in v]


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


def sha256(path):
    with open(path, "rb") as fh:
        return hashlib.sha256(fh.read()).hexdigest()


# ----------------------------------------------------------------------------------------------- conversion
def convert(step, out_dir, defl, ang):
    solids = collect_solids(read_step(step))
    assert len(solids) == 1, "expected one solid, got %d" % len(solids)
    shape = solids[0]
    lo, hi = bbox_mm(shape)
    size = [hi[i] - lo[i] for i in range(3)]
    assert all(abs(a - b) < 0.05 for a, b in zip(size, EXPECTED_BBOX_MM)), "unexpected bbox %s" % size
    cx, cy, z0 = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]       # STEP mm -> written frame origin

    tris_mm = tessellate(shape, defl, ang)
    m = measure(tris_mm)                                                # measured in the STEP frame
    tris = [(tuple(((p[0] - cx) / 1000.0, (p[1] - cy) / 1000.0, (p[2] - z0) / 1000.0) for p in t), nn)
            for t, nn in tris_mm]
    assert len(tris) <= BUDGET, "over budget: %d triangles" % len(tris)

    chunks = [tris[i:i + SHADOW_MAX_TRIANGLES] for i in range(0, len(tris), SHADOW_MAX_TRIANGLES)]
    mat, rgb, rough, metal = BODY
    files = {}
    for ci, ch in enumerate(chunks):
        name = "%s_body_%s%s.obj" % (PREFIX, mat, "_%d" % (ci + 1) if len(chunks) > 1 else "")
        path = os.path.join(out_dir, name)
        nt, nv, flo, fhi = write_obj(path, ["Euro stacking container 600 x 400 x 220 - body (plastic); metres",
                                            NOTICE], ch)
        files[name] = dict(group="body", material=mat, colour=list(rgb), roughness=rough, metalness=metal,
                           triangles=nt, vertices=nv, bbox=[rnd(flo), rnd(fhi)], cast_shadows=nt <= SHADOW_MAX_TRIANGLES,
                           bytes=os.path.getsize(path), sha256=sha256(path))

    # --- written-frame key positions (mm), from the measurements
    def cw(v, c):                                                       # STEP mm -> written mm
        return round(v - c, 3)

    x_in = (cw(m["x_wall_lo"][1], cx), cw(m["x_wall_hi"][0], cx))
    y_in = (cw(m["y_wall_lo"][1], cy), cw(m["y_wall_hi"][0], cy))
    x_out = (cw(m["x_wall_lo"][0], cx), cw(m["x_wall_hi"][1], cx))
    y_out = (cw(m["y_wall_lo"][0], cy), cw(m["y_wall_hi"][1], cy))
    wall_x = round(m["x_wall_lo"][1] - m["x_wall_lo"][0], 3)
    wall_y = round(m["y_wall_lo"][1] - m["y_wall_lo"][0], 3)
    assert abs(wall_x - wall_y) < 0.01 and abs((m["x_wall_hi"][1] - m["x_wall_hi"][0]) - wall_x) < 0.01
    floor_t = round(m["floor"][1] - m["floor"][0], 3)
    assert abs(m["floor"][0] - z0) < 0.01
    top = round(hi[2] - z0, 2)
    inner = dict(x=round(x_in[1] - x_in[0], 3), y=round(y_in[1] - y_in[0], 3), z=round(top - floor_t, 3))
    wh = top - floor_t                                                  # walls stand on the floor
    boxes_mm = dict(                                                    # written frame, mm: (centre, size)
        floor=((0.0, 0.0, floor_t / 2), (x_out[1] - x_out[0], y_out[1] - y_out[0], floor_t)),
        wall_xm=(((x_out[0] + x_in[0]) / 2, 0.0, floor_t + wh / 2), (wall_x, y_out[1] - y_out[0], wh)),
        wall_xp=(((x_out[1] + x_in[1]) / 2, 0.0, floor_t + wh / 2), (wall_x, y_out[1] - y_out[0], wh)),
        wall_ym=((0.0, (y_out[0] + y_in[0]) / 2, floor_t + wh / 2), (inner["x"], wall_y, wh)),
        wall_yp=((0.0, (y_out[1] + y_in[1]) / 2, floor_t + wh / 2), (inner["x"], wall_y, wh)))
    boxes = {k: dict(centre=[round(v / 1000.0, 5) for v in c], size=[round(v / 1000.0, 5) for v in s])
             for k, (c, s) in boxes_mm.items()}

    alo = [min(p[i] for t, _ in tris for p in t) for i in range(3)]
    ahi = [max(p[i] for t, _ in tris for p in t) for i in range(3)]
    return dict(
        source=os.path.basename(step), source_sha256=sha256(step), notice=NOTICE, cad_name="Rako Box 600x400x220",
        frame="written frame (m): origin on the floor-contact plane at the centre of the footprint, x = long side "
              "(0.6), y = short side (0.4), z up (0.22); x = (x_s - %.1f) / 1000, y = (y_s - %.1f) / 1000, "
              "z = (z_s - %.1f) / 1000 (STEP mm); winding kept" % (cx, cy, z0),
        tessellation=dict(deflection_mm=defl, angle_rad=ang), budget=BUDGET, faces=sum(1 for _ in faces_of(shape)),
        volume_cm3=round(volume_mm3(shape) / 1000.0, 1),
        files=files, total_triangles=sum(f["triangles"] for f in files.values()),
        measured_mm_step_frame={k: list(v) if isinstance(v, tuple) else v for k, v in m.items()},
        key_positions=dict(
            bbox_step_mm=[rnd(lo, 2), rnd(hi, 2)], size_mm=rnd(size, 2),   # OCC bbox is padded by ~1 um
            bbox_written_m=[rnd(alo), rnd(ahi)],
            contact_patch_mm=[round(x_out[1] - x_out[0], 3), round(y_out[1] - y_out[0], 3)],
            wall_thickness_mm=wall_x, floor_thickness_mm=floor_t, floor_top_z_mm=floor_t, height_mm=top,
            inner_clear_mm=inner, inner_x_mm=list(x_in), inner_y_mm=list(y_in),
            outer_structural_x_mm=list(x_out), outer_structural_y_mm=list(y_out)),
        collision_boxes=boxes)


# ----------------------------------------------------------------------------------------------- PROTO
def proto(meta):
    kp = meta["key_positions"]
    (name, f), = meta["files"].items() if len(meta["files"]) == 1 else (None, None)
    assert name, "one body file expected (the model is far below the shadow limit)"
    ic = kp["inner_clear_mm"]
    sz = kp["size_mm"]
    rgb = " ".join("%g" % c for c in BODY[1])

    def pose(b):
        return "      Pose { translation %s children [ Box { size %s } ] }" % (
            " ".join("%.5f" % v for v in b["centre"]), " ".join("%.5f" % v for v in b["size"]))

    cb = meta["collision_boxes"]
    return """#VRML_SIM R2025a utf8
# Euro stacking container 600 x 400 x 220 mm (vendor CAD "%(cad)s", file %(source)s).
# Generated by tools/euro_box_to_meshes.py from that STEP file, do not edit by hand.
# %(notice)s
# Frame (m): origin on the floor-contact plane at the centre of the footprint; x = long side, y = short side, z up.
# Size: %(sx).1f x %(sy).1f x %(sz).1f mm (L x W x H, STEP bounding box), contact patch %(px).0f x %(py).0f mm.
# Wall thickness %(wt).1f mm, floor thickness %(ft).1f mm (structural skin measured on the CAD).
# Inner clear dimensions %(ix).1f x %(iy).1f mm, floor surface at z = %(ftm).4f m, rim at z = %(h).4f m (no lid).
# Static: no physics. `color` is applied to the plastic body through the appearance baseColor.
# boundingObject: the floor and the four walls as separate boxes (wall thickness above): parts sit inside, handle
# pockets, outer ribs and the 3 mm top lip (up to 18 mm beyond the walls) are not part of the collision shape.

PROTO EuroBox600 [
  field SFVec3f    translation 0 0 0
  field SFRotation rotation    0 0 1 0
  field SFString   name        "Euro box 600x400x220"
  field SFColor    color       %(rgb)s    # plastic body colour (blue: blank crate; green: finished-part crate)
]
{
  Solid {
    translation IS translation
    rotation IS rotation
    name IS name
    model "Euro stacking container 600 x 400 x 220"
    children [
      Shape {
        appearance PBRAppearance { baseColor IS color roughness %(rough)g metalness %(metal)g }
        geometry Mesh { url "%(dir)s/%(file)s" }
        castShadows %(shadow)s
      }
    ]
    boundingObject Group {
      children [
%(floor)s
%(wxm)s
%(wxp)s
%(wym)s
%(wyp)s
      ]
    }
  }
}
""" % dict(cad=meta["cad_name"], source=meta["source"], notice=NOTICE, sx=sz[0], sy=sz[1], sz=sz[2],
           px=kp["contact_patch_mm"][0], py=kp["contact_patch_mm"][1], wt=kp["wall_thickness_mm"],
           ft=kp["floor_thickness_mm"], ftm=kp["floor_top_z_mm"] / 1000.0,
           ix=ic["x"], iy=ic["y"], h=kp["height_mm"] / 1000.0, rgb=rgb, rough=BODY[2], metal=BODY[3], dir=MESH_DIR,
           file=name, shadow="TRUE" if f["cast_shadows"] else "FALSE",
           floor=pose(cb["floor"]), wxm=pose(cb["wall_xm"]), wxp=pose(cb["wall_xp"]), wym=pose(cb["wall_ym"]),
           wyp=pose(cb["wall_yp"]))


# ----------------------------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("step")
    ap.add_argument("out_dir")
    ap.add_argument("--proto", help="write EuroBox600.proto to this path")
    ap.add_argument("--deflection", type=float, default=DEFLECTION_MM)
    ap.add_argument("--angle", type=float, default=ANGLE_RAD)
    a = ap.parse_args()
    os.makedirs(a.out_dir, exist_ok=True)
    for f in os.listdir(a.out_dir):
        if f.startswith(PREFIX + "_") and f.endswith(".obj"):
            os.remove(os.path.join(a.out_dir, f))
    meta = convert(a.step, a.out_dir, a.deflection, a.angle)
    with open(os.path.join(a.out_dir, "euro_box.json"), "w") as fh:
        json.dump(meta, fh, indent=1, sort_keys=True)
        fh.write("\n")
    if a.proto:
        with open(a.proto, "w") as fh:
            fh.write(proto(meta))
    print("euro box: %d triangles in %d file(s)" % (meta["total_triangles"], len(meta["files"])))
    for n, f in sorted(meta["files"].items()):
        print("   %-32s %6d tri %6d vertices %8d bytes" % (n, f["triangles"], f["vertices"], f["bytes"]))
    print("   key positions:", json.dumps(meta["key_positions"]))


if __name__ == "__main__":
    main()
