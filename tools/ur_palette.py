"""Universal Robots colours shared by the UR CAD converters (ur_small/medium/large_to_proto.py, ur_accessories).

The UR STEP files carry no usable colour (a single default colour on every solid), so the converters split each
segment per zone (by part and by face geometry) and give each zone one of the materials below. Values are Webots
PBRAppearance parameters (baseColor in sRGB, as in the Webots UR PROTOs) chosen to match, side by side, the
Webots R2025a UR3e/UR5e/UR10e PROTOs used elsewhere in the cell.

Sources
  [1] UR colour chart:
      https://www.universal-robots.com/articles/ur/robot-care-maintenance/color-chart-for-some-components/
      joint housing RAL 9007 (grey aluminium, metallic), joint lids "RAL 2407020" = RAL Design 240 70 20
      (CIELCh 70/20/240 -> sRGB 0.51 0.70 0.79), control box RAL 9007.
  [2] Webots R2025a projects/robots/universal_robots/protos/UR10e.proto (same in UR3e/UR5e): housings
      METAL_APPEARANCE baseColor 0.6 roughness 0.7 metalness 1; tubes METAL_APPEARANCE_LIGHT baseColor 1
      roughness 0.7 metalness 1; lids baseColor 0.490196 0.678431 0.8 roughness 0.97 metalness 0; seal rings
      JOINT_APPEARANCE baseColor 0 roughness 1 metalness 0.
  [3] UniversalRobots/Universal_Robots_ROS2_Description meshes/ur*e/visual/*.dae: materials LinkGrey (tubes,
      lighter), JointGrey (housings), URBlue 0.4902 0.6784 0.8 (lids), Black (seal rings, base ring); UR20/UR30:
      UR20_DIFF_8bit_2K.png texture sampled: housings ~0.64, tubes ~0.82, lids 0.486 0.686 0.843, rings ~0.18.
  [4] UR inspection plan (e-Series and UR20/UR30): "inspect the blue lids on all joints".
  [5] universal-robots.com product photos: e-Series family (e-series-cobot-family-universal-robots.png): grey
      housings, bright aluminium tubes, base and wrist 3, large blue lids, black bands at the tube ends and between
      the housings; UR20 (ur20-2022-warm50-1x1-68pct-13/15.png): same, plus a grey lid with an embossed UR logo
      and a light-blue status ring on the base.
"""

UR_BLUE = (0.49, 0.678, 0.8)          # RAL Design 240 70 20 [1], Webots / ROS "URBlue" [2][3]

PALETTE = {
    # joint housings, base, wrist 3: RAL 9007 grey aluminium (metallic paint) [1][2]
    "body": dict(rgb=(0.6, 0.6, 0.6), roughness=0.7, metalness=1.0),
    # link tubes (upper arm, forearm): clear anodised aluminium, lighter than the housings [2][3]
    "tube": dict(rgb=(0.95, 0.95, 0.95), roughness=0.7, metalness=1.0),
    # base housing (e-Series and UR20/UR30): bare / polished aluminium, like the tubes [5]
    "base": dict(rgb=(0.9, 0.9, 0.9), roughness=0.55, metalness=1.0),
    # joint lids (end caps with the UR logo) [1][2][3][4]
    "cap": dict(rgb=UR_BLUE, roughness=0.85, metalness=0.0),
    # dark seal rings between rotating housings, base ring [2][3]
    "seal": dict(rgb=(0.05, 0.05, 0.05), roughness=0.85, metalness=0.0),
    # wrist 3 and tool flange: bare aluminium [5]
    "flange": dict(rgb=(0.82, 0.82, 0.83), roughness=0.45, metalness=1.0),
    # base cable and its plug, connectors
    "cable": dict(rgb=(0.04, 0.04, 0.045), roughness=0.75, metalness=0.0),
    "connector": dict(rgb=(0.04, 0.04, 0.045), roughness=0.6, metalness=0.1),
}


def look(is_base, mat):
    """Palette entry of a mesh: its zone, except the base housing (zone "body", bare aluminium)."""
    return "base" if is_base and mat == "body" else mat


def appearance(mat):
    """(rgb, roughness, metalness) of a palette material."""
    p = PALETTE[mat]
    return p["rgb"], p["roughness"], p["metalness"]


# ----------------------------------------------------------------------------------------------- zones of the arms
def _axis_of(f):
    """(kind, point, direction, radius) of a face of revolution (cylinder, cone, torus), else None (STEP mm)."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cone, GeomAbs_Cylinder, GeomAbs_Torus
    import numpy as np
    a = BRepAdaptor_Surface(f)
    t = a.GetType()
    if t == GeomAbs_Cylinder:
        ax, r = a.Cylinder().Axis(), a.Cylinder().Radius()
    elif t == GeomAbs_Cone:
        ax, r = a.Cone().Axis(), a.Cone().RefRadius()
    elif t == GeomAbs_Torus:
        ax, r = a.Torus().Axis(), a.Torus().MajorRadius()
    else:
        return None
    return ("cyl" if t == GeomAbs_Cylinder else "rev",
            np.array((ax.Location().X(), ax.Location().Y(), ax.Location().Z())),
            np.array((ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z())), r)


def _on_line(p, d, p0, u, tol=0.5):
    import numpy as np
    c = p - p0
    return abs(float(d @ u)) > 0.9999 and float(np.linalg.norm(c - (c @ u) * u)) < tol


def classify_faces(shapes, segs, part_mats, nodes, seg_axes, tube_segs=(), no_cap_segs=(), lid_depth=0.3,
                   lid_margin=0.0, grey_lids=()):
    """Zone (palette material) of every face of every solid, in faces_of order, for the UR arms (STEP mm).

    shapes / segs / part_mats: the solids, their segment and their solid-level material; only "body" solids are
    split per face, the others keep their material. nodes: per solid, per face, the mesh nodes (STEP mm).
    seg_axes: segment -> [(point, unit direction)] of the joint axes it turns about (STEP pose, STEP mm).
    Rules, for the faces of the body solids of a segment:
    - housing of a joint = coaxial cylinders of radius >= 20 mm, R = the radius of largest area;
    - seal (dark ring): cylinder less than 8 mm wide, 0.2..2.5 mm under a main radius (>= 800 mm^2) of the cylinders
      sharing its axis (the grooves / gaps between two rotating housings, at the tube ends);
    - cap (blue lid): at a free end of a housing (planar disc nearly normal to the axis, > 20 % of pi R^2, centred,
      within 8 mm of the end, no mesh node of the other segments from 0.5 mm behind to 20 mm in front of it), every
      face lying within R (1 + lid_margin) + 0.5 mm of the axis and at most lid_depth * R behind the disc plane
      (domed lid, its skirt and the logo); with no such disc (B-spline domed lid), the plane normal to the axis at
      a free end of the housing (nothing of the other segments from 1 mm behind to 20 mm in front of it); none on
      no_cap_segs (base); the lids listed in grey_lids ((segment, index in seg_axes[segment])) keep the housing
      colour (UR20/UR30 grey logo lids);
    - tube (anodised link tube with its end sleeves): in tube_segs, faces of revolution about an axis perpendicular
      to the joint axes of the segment whose cylinders total > 5000 mm^2, lying within the largest main radius
      + 0.5 mm of that axis; on it, cylinders more than 1 mm over the tube radius (radius of largest area) and less
      than 12 mm wide are the dark bands between the tube sleeves and the housings (seal); for B-spline tubes
      (UR20/UR30): faces not of revolution spanning > 30 % of the joint-to-joint distance with every node more than
      2 mm outside both joint housings (tube); any cylinder about the link direction (> 20 mm radius, < 25 mm
      wide): dark band (seal);
    - body: everything else (painted housings, castings, base)."""
    import math
    import numpy as np
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepGProp import BRepGProp
    from OCP.GeomAbs import GeomAbs_Plane
    from OCP.GProp import GProp_GProps
    from haas_to_meshes import face_area, faces_of

    faces = [list(faces_of(s)) for s in shapes]
    revs = [[_axis_of(f) for f in fs] for fs in faces]
    areas = [[face_area(f) for f in fs] for fs in faces]
    seg_pts = {}
    for k in sorted(set(segs), key=str):
        # mesh nodes + the mean node of each face (a planar disc is meshed from its rim only)
        P = [p for nn, sg, mt in zip(nodes, segs, part_mats) if sg == k and mt != "cable" for p in nn if len(p)]
        seg_pts[k] = np.vstack(P + [np.array([p.mean(axis=0) for p in P])])
    out = []
    for k in sorted(set(segs), key=str):
        idx = [i for i, (sg, mt) in enumerate(zip(segs, part_mats)) if sg == k and mt == "body"]
        if not idx:
            continue
        # axis groups of the segment's cylinders: [p, d, {radius: area}]
        groups = []
        for i in idx:
            for rv, ar in zip(revs[i], areas[i]):
                if rv is None or rv[0] != "cyl":
                    continue
                for g in groups:
                    if _on_line(rv[1], rv[2], g[0], g[1]):
                        g[2][round(rv[3], 2)] = g[2].get(round(rv[3], 2), 0.0) + ar
                        break
                else:
                    groups.append([rv[1], rv[2], {round(rv[3], 2): ar}])
        housings = []
        for ai, (p0, u) in enumerate(seg_axes.get(k, [])):
            radii = {r: a for g in groups if _on_line(g[0], g[1], p0, u) for r, a in g[2].items() if r >= 20.0}
            if not radii:
                continue
            R = max(sorted(radii), key=lambda r: radii[r])
            v = seg_pts[k] - p0
            t = v @ u
            rad = np.linalg.norm(v - np.outer(t, u), axis=1)
            inside = t[rad <= R + 1.5]
            housings.append((ai, p0, u, R, float(inside.min()), float(inside.max())))
        tubes = []
        if k in tube_segs:
            for g in groups:
                if all(abs(float(g[1] @ u)) < 0.01 for _, u in seg_axes.get(k, [])) and sum(g[2].values()) > 5000.0:
                    tubes.append((g[0], g[1] / np.linalg.norm(g[1]),
                                  max(r for r, a in g[2].items() if a >= 800.0),
                                  max(sorted(g[2]), key=lambda r: g[2][r])))
        link = None                              # tube segment: (unit direction joint -> joint, length, housings)
        if k in tube_segs and len(housings) == 2:
            (_, pa, ua, Ra, _, _), (_, pb, ub, Rb, _, _) = housings
            dv = (pb - pa) - ((pb - pa) @ ua) * ua
            link = (dv / np.linalg.norm(dv), float(np.linalg.norm(dv)), ((pa, ua, Ra), (pb, ub, Rb)))
        others = np.vstack([seg_pts[o] for o in seg_pts if o != k])
        caps = []
        if k not in no_cap_segs:
            for ai, p0, u, R, t0, t1 in housings:
                found = len(caps)
                for i in idx:
                    for f in faces[i]:
                        a = BRepAdaptor_Surface(f)
                        if a.GetType() != GeomAbs_Plane:
                            continue
                        nd = a.Plane().Axis().Direction()
                        n = np.array((nd.X(), nd.Y(), nd.Z()))
                        if abs(n @ u) < 0.98:              # e-Series lids are tilted by up to ~7.5 deg
                            continue
                        g = GProp_GProps()
                        BRepGProp.SurfaceProperties_s(f, g)
                        cm = g.CentreOfMass()
                        c = np.array((cm.X(), cm.Y(), cm.Z()))
                        v = c - p0
                        t = float(v @ u)
                        if g.Mass() < 0.2 * math.pi * R * R or np.linalg.norm(v - t * u) > 0.4 * R:
                            continue
                        side = 1 if abs(t - t1) < 8.0 else -1 if abs(t - t0) < 8.0 else 0
                        if not side:
                            continue
                        n_out = n if n @ u * side > 0 else -n
                        w = others - c
                        wn = w @ n_out
                        ahead = (wn > -0.5) & (wn < 20.0) & (np.linalg.norm(w - np.outer(w @ u, u), axis=1) < R)
                        if not ahead.any():
                            caps.append((ai, p0, u, R, c, n_out))
                if len(caps) == found:
                    # domed (B-spline) lid: the plane normal to the axis at a free end of the housing
                    for side, te in ((1, t1), (-1, t0)):
                        c = p0 + te * u
                        n_out = side * u
                        w = others - c
                        wn = w @ n_out
                        ahead = (wn > -1.0) & (wn < 20.0) & (np.linalg.norm(w - np.outer(w @ u, u), axis=1) < R)
                        if not ahead.any():
                            caps.append((ai, p0, u, R, c, n_out))
        caps.sort(key=lambda cp: (k, cp[0]) not in grey_lids)     # a face of a grey lid stays grey
        res = {}
        for i in idx:
            mats = []
            for f, rv, ar, P in zip(faces[i], revs[i], areas[i], nodes[i]):
                mat = "body"
                if rv is not None and rv[0] == "cyl" and ar / (2 * math.pi * rv[3]) < 8.0:
                    for g in groups:
                        if _on_line(rv[1], rv[2], g[0], g[1]) and any(
                                0.2 < r - rv[3] < 2.5 and a >= 800.0 for r, a in g[2].items()):
                            mat = "seal"
                            break
                if mat == "body" and rv is not None and len(P):
                    for p0, u, Rt, Rm in tubes:
                        if _on_line(rv[1], rv[2], p0, u):
                            v = P - p0
                            if np.linalg.norm(v - np.outer(v @ u, u), axis=1).max() <= Rt + 0.5:
                                mat = "tube"
                                if rv[0] == "cyl" and rv[3] > Rm + 1.0 and ar / (2 * math.pi * rv[3]) < 12.0:
                                    mat = "seal"            # dark band between the tube sleeve and the housing
                                break
                if mat in ("body", "tube") and link is not None and len(P):
                    ldir, L, hh = link
                    if (rv is not None and rv[0] == "cyl" and abs(float(rv[2] @ ldir)) > 0.9999
                            and ar / (2 * math.pi * rv[3]) < 25.0 and rv[3] > 20.0):
                        mat = "seal"                        # dark band around the link (tube ends)
                    elif (mat == "body" and rv is None and np.ptp(P @ ldir) > 0.3 * L
                          and all((np.linalg.norm((P - pa) - np.outer((P - pa) @ ua, ua), axis=1) > Ra + 2.0).all()
                                  for pa, ua, Ra in hh)):
                        mat = "tube"                        # long B-spline tube, clear of both joint housings
                if mat == "body" and caps and len(P):
                    for ai, p0, u, R, c, n_out in caps:
                        v = P - p0
                        rad = np.linalg.norm(v - np.outer(v @ u, u), axis=1)
                        if rad.max() <= R * (1.0 + lid_margin) + 0.5 and ((P - c) @ n_out).min() >= -lid_depth * R:
                            mat = "body" if (k, ai) in grey_lids else "cap"
                            break
                mats.append(mat)
            res[i] = mats
        out.append(res)
    merged = {}
    for r in out:
        merged.update(r)
    return [merged.get(i, [mt] * len(faces[i])) for i, mt in enumerate(part_mats)]
