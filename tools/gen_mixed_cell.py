#!/usr/bin/env python3
"""Génère worlds/mixed_cell.wbt et worlds/mixed_obstacles.json : cellule robotisée mixte tour + fraiseuse.

Un UR12e (PROTO UR12eCad) sur le 7e axe Rollon CTU (PROTO RollonCTU) charge un tour Haas ST-20 (PROTO HaasST20,
DEF TOUR_A) puis un centre d'usinage Haas VF-1 (PROTO HaasVF1, DEF VF1, étau SCHUNK KSP3-F 100 à mors en V, palpeur
OMP40, OTS, soufflette) à partir d'une caisse de bruts, et dépose les pièces finies dans une seconde caisse.

Implantation (m, repère monde, z vers le haut) : controllers/mixed_plc/mixed_layout.py (source unique, importée ici,
par l'automate, le contrôleur du robot, celui de la VF-1 et le vérificateur hors ligne).
  - Rail le long de x, centré à l'origine (tête motrice + armoire Rollon côté -x, chaîne porte-câbles côté +y).
  - Côté +y : VF-1 (à gauche) et ST-20 (à droite, tourné de -π/2 : façade vers le rail, broche selon x, poupée côté
    VF-1), portes face au rail.
  - Côté -y : table à caisses en face de la VF-1 (même arrêt du rail), coffret UR + pupitre près de la tête motrice,
    accès opérateur aux caisses surveillé par un scrutateur laser ; carters périphériques (GuardBay).

Géométrie du tour (volumes de collision, constantes) : reprise sans copie de tools/gen_world.py (lecture sélective
de ses définitions par ast, sans exécuter ses écritures de fichiers). Double pince : même code que la cellule de
tournage (bloc « capteur d'effort ... TOOL_COL » de gen_world.py), avec les doigts étagés de la pince 1
(controllers/mixed_robot/mixed_gripper.py).

Étiquettes des volumes de collision (mixed_obstacles.json, lues par tools/check_mixed_collisions.py) :
  tour (propriétaires TOUR_A*) : bati, door_open, door_closed, chuck, jaws, turret (comme obstacles.json) ;
  VF-1 (propriétaires VF1*)    : vf1_bati (bâti fixe : volumes du PROTO + détails de façade relevés sur les maillages),
                                 vf1_door_open / vf1_door_closed (portes), vf1_table (table + selle + OTS, position
                                 de chargement X/Y = VF1_LOAD), vf1_head (tête, broche, outil, changeur ; Z = 0),
                                 vise (étau : semelle, corps, mors de base et mors rapportés ouverts) ;
  rail (RAIL) : profilé, têtes, chaîne fixe, armoire ; carriage (CHARIOT, suit le robot : champ "rides") ;
  autres : table, crate_floor, crate, divider, part (pièces dans les caisses, champ "cell"), misc (coffret, pupitre),
           guard (carters), pedestal (embase du bras, champ "rides").
"""
import ast
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "controllers", "mixed_plc"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "mixed_robot"))
import wbtgen  # noqa: E402
from wbtgen import ALU, BLK, DARK, RED, STEEL, YEL, YELLOW, app, box, cyl, f, profile, render, solid, w  # noqa: E402
import mixed_gripper as MG  # noqa: E402
import mixed_layout as ML  # noqa: E402

OUT = os.path.join(ROOT, "worlds", "mixed_cell.wbt")
OBST_OUT = os.path.join(ROOT, "worlds", "mixed_obstacles.json")
R = "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/"


# =============================================================== reprise de tools/gen_world.py (source unique)
def load_gen_world():
    """Exécute les définitions de tools/gen_world.py (imports, fonctions, constantes) et le bloc de la double pince,
    sans ses écritures (appels w() de premier niveau, boucles de construction, fichiers). La pince est construite avec
    mixed_gripper (doigts étagés de la pince 1) à la place de dual_gripper."""
    src_path = os.path.join(HERE, "gen_world.py")
    tree = ast.parse(open(src_path).read(), src_path)
    ns = {"__file__": src_path, "__name__": "gen_world_defs"}
    body = tree.body
    first = next(i for i, n in enumerate(body) if isinstance(n, ast.Assign)
                 and any(getattr(t, "id", "") == "BRK" for t in n.targets))
    last = next(i for i, n in enumerate(body) if isinstance(n, ast.Assign)
                and any(getattr(t, "id", "") == "TOOL_COL" for t in n.targets))
    for i, node in enumerate(body):
        if isinstance(node, ast.Expr) and not first <= i <= last:
            continue                                        # w(...), sys.path.insert(...) : ignorés
        if isinstance(node, (ast.For, ast.With, ast.If, ast.While)) and not first <= i <= last:
            continue
        if first <= i <= last:
            ns["DG"] = MG                                   # doigts étagés (pince 1)
        try:
            exec(compile(ast.Module(body=[node], type_ignores=[]), src_path, "exec"), ns)
        except Exception:                                   # constantes de mise en page de la cellule de tournage
            if first <= i <= last or isinstance(node, (ast.FunctionDef, ast.Import, ast.ImportFrom)):
                raise
    return ns


GW = load_gen_world()
assert not wbtgen.out, "gen_world a écrit dans le monde"
frame, bo, bx = GW["frame"], GW["bo"], GW["bx"]
RX90 = GW["RX90"]

# ---------------------------------------------------------------- registre des volumes de collision
OBST = []


def register(owner, items, fr, tag="", **extra):
    for kind, dims, pos, rot in items:
        c, Rm = frame(pos, rot, fr)
        OBST.append(dict(owner=owner, tag=tag, kind=kind, dims=list(dims), c=c, R=Rm, **extra))


GW["OBST"] = OBST                                          # crate() de gen_world enregistre ici
GW["register"] = register

# =============================================================== en-tête
w("#VRML_SIM R2025a utf8")
for p in ("objects/backgrounds/protos/TexturedBackground.proto", "appearances/protos/RoughConcrete.proto",
          "appearances/protos/CorrugatedMetal.proto", "objects/factory/fire_extinguisher/protos/FireExtinguisher.proto"):
    w('EXTERNPROTO "%s%s"' % (R, p))
w('IMPORTABLE EXTERNPROTO "%shumans/pedestrian/protos/Pedestrian.proto"' % R)
for p in ("GuardBay", "HaasST20", "HaasVF1", "SchunkKSP3", "RenishawOTS", "RollonCTU", "UR12eCad", "URControlBox",
          "URTeachPendant", "EuroBox600", "SickMicroScan3", "WermaKombiSign71", "RittalTS8"):
    w('EXTERNPROTO "../protos/%s.proto"' % p)
w("""WorldInfo {
  info [ "Cellule robotisee mixte : UR12e sur 7e axe Rollon CTU, tour Haas ST-20 + centre d'usinage Haas VF-1"
         "Keys (3D view focused): E = emergency stop, R = reset, P = operator walks in, S = end-of-cycle stop" ]
  title "Mixed turning + milling cell"
  basicTimeStep 8
  contactProperties [ ContactProperties { material1 "doigt" coulombFriction [ 1.2 ] } ]
}
Viewpoint {
  orientation -0.1981 0.1981 0.9600 1.6116
  position 0.2 -4.9 3.4
  fieldOfView 1.1
  near 0.05
}
TexturedBackground { texture "factory" skybox FALSE skyColor [ 0.2 0.21 0.23 ] luminosity 0.9 }
DirectionalLight { direction -0.3 0.45 -1 intensity 1.7 castShadows TRUE }
DirectionalLight { direction 0.5 -0.4 -1 intensity 0.7 castShadows FALSE }
""")

# =============================================================== atelier (sol, murs, éclairage)
BX0, BX1, BY0, BY1, BH = -7.0, 7.5, -6.0, 6.5, 6.0
W_, D_ = BX1 - BX0, BY1 - BY0
cxb, cyb = (BX0 + BX1) / 2, (BY0 + BY1) / 2
w('DEF SOL Solid { translation %s name "sol atelier" children [ %s ] boundingObject Pose { translation 0 0 -0.05 '
  'children [ Box { size %g %g 0.1 } ] } locked TRUE }' % (
      f((cxb, cyb, 0)), box((W_, D_, 0.1), 'RoughConcrete { colorOverride 0.72 0.76 0.74 textureTransform '
                             'TextureTransform { scale 8 7 } }', (0, 0, -0.05)), W_, D_))
bld = []
clad = 'CorrugatedMetal { colorOverride 0.8 0.82 0.85 textureTransform TextureTransform { scale %g 2 } }'
for (p, s) in (((cxb, BY0), (W_, 0.2)), ((cxb, BY1), (W_, 0.2)), ((BX0, cyb), (0.2, D_)), ((BX1, cyb), (0.2, D_))):
    bld.append(box((s[0], s[1], 1.2), app("0.6 0.6 0.58", 0.9), (p[0], p[1], 0.6)))
    bld.append(box((s[0], s[1], BH - 1.2), clad % (max(s) / 2), (p[0], p[1], 1.2 + (BH - 1.2) / 2)))
COL = app("0.28 0.35 0.45", 0.5, 0.4)
for x in (BX0 + 0.3, BX1 - 0.3):
    for y in (BY0 + 0.3, BY1 - 0.3):
        bld.append(box((0.3, 0.3, BH), COL, (x, y, BH / 2)))
        bld.append(box((0.4, 0.4, 1.0), YEL, (x, y, 0.5)))
lamp = app("1 0.98 0.92", 0.3, 0, emissive="1 0.97 0.9")
for x in (-4.0, 0.0, 4.0):
    for y in (-3.5, 0.5, 4.0):
        bld.append(box((1.2, 0.25, 0.08), DARK, (x, y, BH - 1.05)))
        bld.append(box((1.15, 0.2, 0.01), lamp, (x, y, BH - 1.095)))
w(solid("batiment atelier", (0, 0, 0), bld))

# =============================================================== tour Haas ST-20 (DEF TOUR_A)
LX, LY, LYAW = ML.LATHE
DOOR_CLOSED, DOOR_TRAVEL = GW["DOOR_CLOSED"], GW["DOOR_TRAVEL"]
CX, CZ, CHUCK_FACE = GW["CX"], GW["CZ"], GW["CHUCK_FACE"]
TUR0, TUR_PARK, X_DIR = GW["TUR0"], GW["TUR_PARK"], GW["X_DIR"]


def lathe(prefix, pos, yaw):
    """Tour Haas ST-20 actif : instance du PROTO + volumes de collision de gen_world.py (même découpage que
    gen_world.lathe(), mêmes étiquettes et propriétaires)."""
    fr = frame(pos, (0, 0, 1, yaw))
    dcol = GW["door_col"]()
    dopen = (DOOR_CLOSED[0], DOOR_CLOSED[1] - DOOR_TRAVEL, DOOR_CLOSED[2])
    register(prefix + "_DOOR", dcol, frame(dopen, None, fr), "door_open")
    register(prefix + "_DOOR", dcol, frame(DOOR_CLOSED, None, fr), "door_closed")
    chuck_fr = frame((CX, CHUCK_FACE, CZ), None, fr)
    register(prefix + "_CHUCK", [("cyl", (0.105, 0.042), (0, 0.021, 0), RX90)], chuck_fr, "jaws")
    register(prefix + "_CHUCK", [("cyl", (0.105, 0.117), (0, -0.0585, 0), RX90),
                                 ("cyl", (0.127, 0.042), (0, -0.138, 0), RX90)], chuck_fr, "chuck")
    park_c = (TUR0[0], TUR0[1] + TUR_PARK[0], TUR0[2])
    park_t = tuple(TUR_PARK[1] * v for v in X_DIR)
    sb = GW["slide_box"]
    kcol = [sb(-0.64, 0.665, -0.046, 0.747, -0.06, 0.865)]
    tcol = [("cyl", (0.241, 0.109), (0, -0.0545, 0), RX90), sb(-0.21, 0.641, -0.013, 0.59, -0.18, 0.305),
            sb(-0.11, 0.255, 0.59, 0.731, -0.126, 0.208)] + GW["tool_col"](0.0)
    cfr = frame(park_c, None, fr)
    register(prefix + "_TURRET", kcol, cfr, "turret")
    register(prefix + "_TURRET", tcol, frame(park_t, None, cfr), "turret")
    register(prefix, GW["lathe_bati"](), fr, "bati")
    register(prefix + "_CATCHER", GW["catcher_col"](), frame(GW["CATCH_PIVOT"], (0, 1, 0, GW["CATCH_STOW"]), fr), "bati")
    w('DEF %s HaasST20 { translation %s rotation 0 0 1 %.6f name "tour %s" }' % (prefix, f(pos), yaw, prefix))


lathe("TOUR_A", (LX, LY, 0), LYAW)

# =============================================================== centre d'usinage Haas VF-1 (DEF VF1) + étau + OTS
VX, VY, VYAW = ML.VF1
VFR = frame((VX, VY, 0), (0, 0, 1, VYAW))
LX_, LY_, LZ_ = ML.VF1_LOAD
KP = ML.ksp3()
V = ML.VISE
SEAT = ML.vise_seat_z()
FLAT = ("box", (2.3395, 1.7033, 0.6039), (0.0042, -0.1638, 0.3019), None)
# bâti : volumes du PROTO (ceux que voit le moteur physique) + détails de façade relevés sur les maillages
# (vf1_static_*.obj échantillonnés : seuil de porte, avancée basse gauche, pupitre et panneau droit, linteau)
register("VF1", [FLAT,
                 ("box", (0.5073, 1.7033, 1.1505), (-0.9119, -0.1638, 1.1791), None),
                 ("box", (0.5325, 1.7033, 1.1505), (0.9077, -0.1638, 1.1791), None),
                 ("box", (1.2997, 1.7033, 0.0800), (-0.0084, -0.1638, 1.7944), None),
                 ("box", (1.2997, 0.5272, 1.1505), (-0.0084, 0.4243, 1.1791), None),
                 bx(-0.66, 0.66, -1.03, -0.94, 0.0, 0.835),          # seuil de porte (tôle avant)
                 bx(-1.17, -0.55, -1.30, -1.0, 0.55, 0.96),          # avancée basse gauche
                 bx(-1.12, -0.58, -1.28, -1.0, 1.35, 1.56),          # coffret gauche
                 bx(0.58, 1.17, -1.20, -1.0, 1.0, 1.90),             # panneau avant droit + pupitre
                 bx(-0.66, 0.66, -0.76, -0.58, 1.66, 1.85),          # linteau / toit avant
                 bx(-0.66, 0.66, -0.94, 0.20, 0.0, 0.565)], VFR, "vf1_bati")   # bac à copeaux
DOORS = {"left": ((-0.3273, -0.8136, 1.1921), (0.6617, 0.3837, 1.1245), -1),
         "right": ((0.3225, -0.8134, 1.1792), (0.6380, 0.3837, 1.1505), 1)}
for side, (c, s, sg) in DOORS.items():
    register("VF1_DOOR", [("box", s, (c[0] + sg * ML.DOOR_OPEN, c[1], c[2]), None)], VFR, "vf1_door_open")
    register("VF1_DOOR", [("box", s, c, None)], VFR, "vf1_door_closed")
# table + selle à la position de chargement, tête en haut (Z = 0) avec l'outil T1, changeur d'outils
register("VF1_TABLE", [("box", (0.6604, 0.3887, 0.208), (-0.0015 + LX_, -0.2937 + LY_, 0.8655 - 0.104), None),
                       ("box", (1.2192, 0.4073, 0.2669), (-0.0095, -0.2968 + LY_, 0.4749 + 0.1334), None)],
         VFR, "vf1_table")
HEAD_O = (-0.0004, -0.2893, 1.4788 + LZ_)
register("VF1_HEAD", [("box", (0.4094, 0.8794, 1.3407), (0.0004, 0.2560, 0.6967), None),
                      ("cyl", (0.0651, 0.4354), (0, 0, 0.2177), None),
                      ("cyl", (0.032, 0.16), (0, 0, -0.08), None)], frame(HEAD_O, None, VFR), "vf1_head")
register("VF1_HEAD", [("box", (0.6456, 0.6617, 0.4013), (-0.522 - 0.0062, -0.289, 1.3453 + 0.1951), None)],
         VFR, "vf1_head")
# étau et OTS (repère table à la position de chargement)
TFR = frame(ML.table_top_world(LX_, LY_), (0, 0, 1, VYAW))
VIFR = frame((V["x"], V["y"], 0), (0, 0, 1, V["yaw"]), TFR)
L_, W2 = KP["body_size_xy"]
st_open = ML.VISE_CLAMP_W / 2 + ML.VISE_CLAMP_AT                   # faces des mors rapportés, ouverts
vise_col = [bx(-(L_ + 0.01) / 2, (L_ + 0.01) / 2, -(W2 + 0.08) / 2, (W2 + 0.08) / 2, 0.0, ML.VISE_PLATE),
            bx(-0.05, 0.05, -0.05, 0.05, ML.VISE_PLATE, ML.VISE_PLATE + KP["body_top_in_gap_z"])]
for s in (-1, 1):
    jb = KP["jaw_inner_faces_open_x"]
    xin = jb[0] if s < 0 else jb[1]
    vise_col.append(bx(min(s * 0.05, xin), max(s * 0.05, xin), -0.027, 0.027, ML.VISE_PLATE + 0.0392,
                       ML.VISE_PLATE + KP["base_jaw_top_z"]))                      # mors de base
    zv, vd = SEAT + ML.VISE_JAW_H - ML.VISE_VEE_DEPTH, ML.VISE_VEE_DEPTH            # mors rapporté à vé horizontal :
    xo, xa = s * (st_open + ML.VISE_JAW_T), s * (st_open + vd)
    vise_col.append(bx(min(s * st_open, xo), max(s * st_open, xo), -0.027, 0.027, SEAT, zv - vd))   # bloc sous le vé
    vise_col.append(bx(min(xa, xo), max(xa, xo), -0.027, 0.027, zv - vd, zv + vd))  # derrière le fond du vé
    for sz in (-1, 1):                                                              # flancs du vé (boîtes inclinées)
        xc, zc = s * (st_open + vd / 2), zv + sz * vd / 2
        vise_col.append(("box", (vd * 2 ** 0.5, 0.054, 0.004), (xc, 0.0, zc),
                         (0, 1, 0, s * sz * math.pi / 4)))
register("VISE", vise_col, VIFR, "vise")
register("VF1_TABLE", [("cyl", (0.035, 0.098), (ML.OTS["x"], ML.OTS["y"], 0.049), None)], TFR, "vf1_table")
w("""DEF VF1 HaasVF1 {
  translation %s
  rotation 0 0 1 %g
  name "VF-1"
  controller "mixed_vf1"
  supervisor TRUE
  xPosition %g
  yPosition %g
  doorLeftPosition %g
  doorRightPosition %g
  tools [ 1 3 5 10 18 ]
  spindleTool 1
  probeTool 18
  probeReceiver TRUE
  airGun TRUE
  tableSlot [
    DEF VISE SchunkKSP3 {
      translation %g %g 0
      rotation 0 0 1 %g
      name "%s"
      size "%s"
      deviceName "%s"
      plateThickness %g
      jawType "%s"
      clampWidth %g
      clampAt %g
      jawHeight %g
      jawThickness %g
      veeDepth %g
    }
    DEF OTS RenishawOTS {
      translation %g %g 0
    }
    Emitter { name "vf1_tx" channel 6 }
    Receiver { name "vf1_rx" channel 5 }
  ]
}""" % (f((VX, VY, 0)), VYAW, LX_, LY_, ML.DOOR_OPEN, ML.DOOR_OPEN, V["x"], V["y"], V["yaw"], V["name"], V["size"],
        V["prefix"], ML.VISE_PLATE, ML.VISE_JAW_TYPE, ML.VISE_CLAMP_W, ML.VISE_CLAMP_AT, ML.VISE_JAW_H,
        ML.VISE_JAW_T, ML.VISE_VEE_DEPTH, ML.OTS["x"], ML.OTS["y"]))

# =============================================================== 7e axe Rollon CTU + UR12e + double pince
gripper = GW["gripper"]                                      # bloc de gen_world (Emitter robot_tx / Receiver plc_rx)
TOOL_COL = GW["TOOL_COL"]
gripper = gripper.replace('Receiver { name "plc_rx" channel 1 }',
                          'Receiver { name "plc_rx" channel 1 }\n    Emitter { name "rail_tx" channel 3 }\n'
                          '    Receiver { name "rail_rx" channel 4 }')
register("RAIL", [bx(-2.66, 2.66, -0.16, 0.35, 0.0, 0.165),            # profilé, têtes, goulotte de chaîne
                  bx(-2.30, 2.30, 0.17, 0.27, 0.165, 0.30)], frame(), "rail")   # brin supérieur de la chaîne
register("RAIL", [bx(-3.15, -2.644, 0.398, 0.706, 0.0, 0.604)], frame(), "rail")   # armoire Rollon
register("CHARIOT", [bx(-0.215, 0.215, -0.11, 0.30, 0.10, ML.MOUNT_Z)], frame(), "carriage", rides=True)
register("UR12E_BASE", [("cyl", (0.095, 0.0993), (0, 0, ML.MOUNT_Z + 0.04965), None)], frame(), "pedestal", rides=True)
w("""DEF RAIL RollonCTU {
  name "Rollon CTU"
  controller "mixed_rail"
  supervisor TRUE
  railPosition %g
  robotSlot [
    Emitter { name "rail_tx" channel 4 }
    Receiver { name "rail_rx" channel 3 }
    DEF UR12E UR12eCad {
      rotation 0 0 1 %.6f
      name "UR12e"
      controller "mixed_robot"
      supervisor TRUE
      selfCollision TRUE
      toolSlot [ %s ]
    }
  ]
}""" % (ML.Q_VF1, ML.SLOT_YAW, gripper))

# =============================================================== table à caisses, caisses, pièces
tx, ty, tz = ML.TABLE
TL, TW = ML.TABLE_SIZE
tb = [box((TL, TW, 0.02), app("0.55 0.57 0.6", 0.4, 0.7), (tx, ty, tz - 0.01))]
for sx in (-1, 1):
    for sy in (-1, 1):
        tb += profile((0.045, 0.045, tz - 0.02), (tx + sx * (TL / 2 - 0.03), ty + sy * (TW / 2 - 0.03), (tz - 0.02) / 2))
for sy in (-1, 1):
    tb += profile((TL - 0.1, 0.045, 0.045), (tx, ty + sy * (TW / 2 - 0.03), 0.12))
for cx_ in [c[0] for c in ML.CRATES.values()]:
    tb.append(box((0.62, 0.02, 0.03), YEL, (cx_, ty + TW / 2 - 0.01, tz + 0.015)))   # butées côté robot
tcol = [("box", (TL, TW, 0.02), (tx, ty, tz - 0.01), None)]
w(solid("table a caisses", (0, 0, 0), tb, def_="TABLE", bo=bo(tcol)))
register("TABLE", tcol, frame(), "table")


def crate(cx_, cy_, z0, col, name):
    """Bac Euro 600 x 400 x 220 (PROTO EuroBox600, modèle CAO du fabricant), grand côté le long du rail : le PROTO porte
    le maillage et sa collision physique ; ici, les volumes de collision du vérificateur hors ligne, à l'enveloppe
    réelle (parois 3 mm + double peau nervurée jusqu'à 18 mm : face intérieure à 279 / 179 mm du centre, extérieur à
    300 / 200 mm), et le plancher intérieur à z0 + 3 mm."""
    L, W, H = 0.6, 0.4, 0.22
    xi, yi = 0.279, 0.179                                    # faces intérieures des parois (depuis le centre)
    w('DEF CAISSE_%s EuroBox600 { translation %s name "caisse %s" color %s }' % (name, f((cx_, cy_, z0)), name, col))
    ccol = [("box", (2 * xi, 2 * yi, 0.003), (cx_, cy_, z0 + 0.0015), None)]
    for sx in (-1, 1):
        ccol.append(("box", (L / 2 - xi, W, H), (cx_ + sx * (L / 2 + xi) / 2, cy_, z0 + H / 2), None))
    for sy in (-1, 1):
        ccol.append(("box", (2 * xi, W / 2 - yi, H), (cx_, cy_ + sy * (W / 2 + yi) / 2, z0 + H / 2), None))
    register("CAISSE_" + name, ccol[:1], frame(), "crate_floor")
    register("CAISSE_" + name, ccol[1:], frame(), "crate")


for name, (cx_, cy_) in ML.CRATES.items():
    col = "0.1 0.3 0.75" if name == "BRUTS" else "0.25 0.55 0.3"
    crate(cx_, cy_, tz, col, name)
    DXS = [(a + b) / 2 for a, b in zip(ML.CELL_X, ML.CELL_X[1:])]                 # cloisons entre les alvéoles
    DYS = [(a + b) / 2 for a, b in zip(ML.CELL_Y, ML.CELL_Y[1:])]
    dv = [box((0.004, 0.358, 0.05), app(col, 0.6), (cx_ + xx, cy_, tz + 0.028)) for xx in DXS]
    dv += [box((0.558, 0.004, 0.05), app(col, 0.6), (cx_, cy_ + yy, tz + 0.028)) for yy in DYS]
    dcol = [("box", (0.004, 0.358, 0.05), (cx_ + xx, cy_, tz + 0.028), None) for xx in DXS]
    dcol += [("box", (0.558, 0.004, 0.05), (cx_, cy_ + yy, tz + 0.028), None) for yy in DYS]
    w(solid("alveoles %s" % name.lower(), (0, 0, 0), dv, def_="ALVEOLES_" + name, bo=bo(dcol)))
    register("ALVEOLES_" + name, dcol, frame(), "divider")

RAW, MACH = GW["RAW"], GW["MACH"]
PART_L, PART_R = ML.PART_L, ML.PART_R
N_PARTS = 12


def part(k, pos):
    """Pièce (comme gen_world.part) + marquages de fraisage masqués (échelle 0.001) : méplat (MFL_k, sur le brut Ø50,
    côté +x pièce) et perçage transversal Ø8.5 (MHO_k, selon x pièce), montrés par l'automate après l'usinage."""
    dark = app("0.15 0.15 0.17", 0.6, 0.5)
    flat = app("0.86 0.88 0.9", 0.12, 1.0)
    return """DEF PART_%d Solid {
  translation %s
  name "piece %d"
  children [
    %s
    DEF SLV_%d Transform { translation 0 0 0.0225 scale 1 1 0.9999 children [ %s ] }
    DEF MFL_%d Transform { translation 0.0230 0 -0.0225 scale 0.001 0.001 0.001 children [ %s ] }
    DEF MHO_%d Transform { translation 0 0 -0.0225 rotation 0 1 0 1.5708 scale 0.001 0.001 0.001 children [ %s ] }
  ]
  boundingObject Group { children [
    Pose { translation 0 0 -0.0225 children [ DEF PBA_%d Cylinder { radius 0.025 height 0.045 } ] }
    Pose { translation 0 0 0.0225 children [ DEF PBO_%d Cylinder { radius %g height 0.045 } ] } ] }
}""" % (k, f(pos), k,
        render([cyl(PART_R, 0.045, RAW, (0, 0, -0.0225)), cyl(0.0185, 0.025, MACH, (0, 0, 0.0125)),
                cyl(0.0125, 0.02, MACH, (0, 0, 0.035)), cyl(0.008, 0.0015, app("0.6 0.62 0.65", 0.3, 1), (0, 0, 0.045))]),
        k, render([cyl(0.0251, 0.045, RAW, (0, 0, 0))]),
        k, 'Shape { appearance %s geometry Box { size 0.0045 0.0196 0.040 } }' % flat,
        k, 'Shape { appearance %s geometry Cylinder { radius 0.00425 height 0.0502 subdivision 16 } }' % dark,
        k, k, PART_R)


cell_pos = ML.cell_xyz


for k in range(1, N_PARTS + 1):
    w(part(k, cell_pos("BRUTS", k - 1)))

# =============================================================== carters, accès opérateur, coffret UR, pupitre
GY0 = ML.GUARD_Y                     # ligne des carters côté opérateur
GXL, GXR = ML.GUARD_X                # carters latéraux
ACC = ML.ACCESS_X                    # accès opérateur aux caisses (x), sans carter, surveillé par le scrutateur
guards = []                          # (x0, y0, x1, y1)
guards.append((GXL, GY0, ACC[0], GY0))
guards.append((ACC[1], GY0, GXR, GY0))
guards.append((GXL, GY0, GXL, 0.30))                        # côté tête motrice ...
guards.append((GXL, 0.30, VX - 1.19, 0.30))                 # ... jusqu'au flanc de la VF-1
guards.append((GXR, GY0, GXR, 1.20))                        # côté contre-pointe du tour, jusqu'au convoyeur
guards.append((GXR, 1.20, LX + 2.40, 1.20))
guards.append((VX + 1.20, 0.35, LX - 1.66, 0.35))           # entre la VF-1 et le tour
gcount = 0
for (x0, y0, x1, y1) in guards:
    L = math.hypot(x1 - x0, y1 - y0)
    n = max(1, int(math.ceil(L / 1.4)))
    yaw = math.atan2(y1 - y0, x1 - x0)
    for k in range(n):
        px, py = x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n
        w('GuardBay { translation %s rotation 0 0 1 %.6f name "carter %d" width %.4f height 2.0%s }' % (
            f((px, py, 0)), yaw, gcount, L / n, " rightPost TRUE" if k == n - 1 else ""))
        gcount += 1
    c = ((x0 + x1) / 2, (y0 + y1) / 2, 1.0)
    register("CARTERS", [("box", (L, 0.05, 2.0), (0, 0, 0), None)], frame(c, (0, 0, 1, yaw)), "guard")
# poteaux de l'accès opérateur (bandes jaunes) et marquage au sol des champs du scrutateur
marks = []


def floor_line(p0, p1, width, color):
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    marks.append(box((math.hypot(dx, dy), width, 0.004), app(color, 0.7),
                     ((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2, 0.002), (0, 0, 1, math.atan2(dy, dx)), cs=False))


SCAN_POS, SCAN_PROT, SCAN_WARN = ML.SCAN_POS, ML.SCAN_PROT, ML.SCAN_WARN
for (x0, x1, y0, y1), col in ((SCAN_PROT[:4], "0.85 0.1 0.1"), (SCAN_WARN[:4], "1 0.55 0")):
    for a, b in (((x0, y0), (x1, y0)), ((x0, y1), (x1, y1)), ((x0, y0), (x0, y1)), ((x1, y0), (x1, y1))):
        floor_line(a, b, 0.05, col)
for (x0, y0, x1, y1) in ((GXL, GY0, GXR, GY0),):
    for k in range(int((x1 - x0) / 0.55)):
        floor_line((x0 + 0.55 * k, y0 - 0.06), (x0 + 0.55 * k + 0.25, y0 - 0.06), 0.08, YELLOW)
w('Solid { name "marquage sol" children [ %s ] locked TRUE }' % render(marks))
for x in ACC:
    w(solid("poteau acces %g" % x, (x, GY0, 0), [box((0.06, 0.06, 1.6), YEL, (0, 0, 0.8)),
                                                  box((0.062, 0.062, 0.1), BLK, (0, 0, 1.2))]))
# coffret UR (CB5) au sol près de la tête motrice, pupitre UR sur un poteau, arrêt d'urgence
CBX, CBY, CBYAW = ML.CONTROL_BOX
w('URControlBox { translation %s rotation 0 0 1 %.6f name "coffret UR" }' % (f((CBX, CBY, 0)), CBYAW))
register("CONTROL_BOX", [("box", (0.47, 0.26, 0.45), (0, 0, 0.225), None)], frame((CBX, CBY, 0), (0, 0, 1, CBYAW)), "misc")
PP = (CBX + 0.45, -1.30)
w(solid("poteau pupitre", (PP[0], PP[1], 0), [profile((0.045, 0.045, 1.25), (0, 0, 0.625)),
                                               box((0.25, 0.25, 0.012), ALU, (0, 0, 0.006))]))
w('URTeachPendant { translation %s rotation 0 0 1 3.14159 name "pupitre UR" }' % f((PP[0], PP[1] + 0.03, 1.05)))
register("CONTROL_BOX", [bx(PP[0] - 0.17, PP[0] + 0.17, PP[1] - 0.05, PP[1] + 0.12, 0.0, 1.35)], frame(), "misc")
w(solid("AU caisses", (ACC[1] + 0.1, GY0 + 0.05, 1.10), [box((0.08, 0.08, 0.08), YEL),
                                                         cyl(0.03, 0.04, RED, (0, -0.05, 0), (1, 0, 0, 1.5708))]))
# armoire de commande Rittal TS 8 8806.500 (PROTO RittalTS8, modèle CAO du fabricant) à l'extérieur du carter côté tête
# motrice, porte (-y du PROTO) tournée vers l'extérieur (-x)
CABX, CABY, CABYAW = ML.CABINET
w('DEF ARMOIRE RittalTS8 { translation %s rotation 0 0 1 %.6f name "armoire de commande" }' % (f((CABX, CABY, 0)), CABYAW))
register("CABINET", [("box", (0.797, 0.605, 2.002), (0, 0, 1.001), None)], frame((CABX, CABY, 0), (0, 0, 1, CABYAW)), "misc")
# le modèle du fabricant n'a pas de panneaux latéraux (accessoire Rittal) : deux tôles RAL 7035 de 3 mm les remplacent
PANEL = app("0.77 0.78 0.76", 0.5, 0.2)
w(solid("panneaux armoire", (CABX, CABY, 0), [box((0.003, 0.605, 1.994), PANEL, (sx * 0.4, 0, 1.0)) for sx in (-1, 1)],
        rot=(0, 0, 1, CABYAW)))
# colonne lumineuse Werma KombiSIGN 71 (PROTO WermaKombiSign71, modèle CAO du fabricant) sur un mât tubulaire au bord du
# carter côté tête motrice, hors des champs du scrutateur ; feux pilotés par l'automate (greenLight / orangeLight / redLight)
TWX, TWY, TWZ = ML.TOWER
w(solid("mat colonne lumineuse", (TWX, TWY, 0), [box((0.2, 0.2, 0.012), ALU, (0, 0, 0.006)),
                                                  cyl(0.0125, TWZ, ALU, (0, 0, TWZ / 2))]))
w('DEF TOWER WermaKombiSign71 { translation %s name "colonne lumineuse" }' % f((TWX, TWY, TWZ)))
register("TOWER", [bx(TWX - 0.1, TWX + 0.1, TWY - 0.1, TWY + 0.1, 0.0, TWZ + 0.3)], frame(), "misc")
w('FireExtinguisher { translation %s name "extincteur" }' % f((GXL + 0.4, GY0 - 0.4, 0)))
OPERATOR_HOME = ML.OPERATOR_HOME
w('DEF OPERATEUR Pedestrian { translation %s rotation 0 0 1 3.14159 name "operateur" controller "<none>" '
  'shirtColor 0.1 0.3 0.7 pantsColor 0.15 0.15 0.18 enableBoundingObject TRUE }' % f((OPERATOR_HOME[0], OPERATOR_HOME[1], 1.27)))


# =============================================================== automate de cellule (scrutateur = faisceaux)
def dsensor(name, pos, yaw, rng):
    return ('DistanceSensor { translation %s rotation 0 0 1 %g name "%s" lookupTable [ 0 0 0, %g %g 0 ] type "generic" }'
            % (f(pos), yaw, name, rng, rng))


dev = [dsensor("scrutateur_%02d" % kk, SCAN_POS, math.pi + math.pi * kk / 30, 4.0) for kk in range(31)]
# SICK microScan3 (PROTO SickMicroScan3, modèle CAO du fabricant) : plan de balayage à 94,88 mm au-dessus de sa base,
# direction de balayage -y (les 31 faisceaux couvrent le demi-plan y < y_scrutateur) ; support en tôle sous la base
SCAN_BASE_Z = SCAN_POS[2] - 0.09488
dev.append(solid("support scrutateur", (SCAN_POS[0], SCAN_POS[1], 0), [box((0.11, 0.11, SCAN_BASE_Z), ALU, (0, 0, SCAN_BASE_Z / 2))]))
dev.append('SickMicroScan3 { translation %s name "scrutateur SICK microScan3" }' % f((SCAN_POS[0], SCAN_POS[1], SCAN_BASE_Z)))
register("SCANNER", [bx(SCAN_POS[0] - 0.056, SCAN_POS[0] + 0.056, SCAN_POS[1] - 0.056, SCAN_POS[1] + 0.056, 0.0,
                        SCAN_BASE_Z + 0.135)], frame(), "misc")
dev += ['Emitter { name "plc_tx" channel 1 }', 'Receiver { name "robot_rx" channel 2 }',
        'Emitter { name "vf1_cmd" channel 5 }', 'Receiver { name "vf1_evt" channel 6 }']
w("""DEF API Robot {
  name "automate cellule"
  controller "mixed_plc"
  supervisor TRUE
  children [
    %s
  ]
}""" % "\n    ".join(dev))
for k in range(8):
    w('DEF COLL_%d Pose { translation %g -5.9 -2 children [ Shape { castShadows FALSE appearance PBRAppearance { '
      'baseColor 1 0 0 emissiveColor 1 0.1 0.1 transparency 0.35 roughness 1 metalness 0 } geometry Sphere { '
      'radius 0.035 subdivision 2 } } ] }' % (k, 0.2 * k))

# =============================================================== sorties
for crate_name in ("BRUTS", "FINIES"):
    for i in range(12):
        OBST.append(dict(owner="piece %s %d" % (crate_name, i), tag="part", kind="cyl", dims=[PART_R, PART_L],
                         c=list(cell_pos(crate_name, i)), R=[[1, 0, 0], [0, 1, 0], [0, 0, 1]], cell=[crate_name, i]))
with open(OBST_OUT, "w") as fh:
    json.dump(dict(obstacles=OBST, tool=[dict(kind=k, dims=list(d), pos=list(p_), rot=r) for k, d, p_, r in TOOL_COL],
                   guards=guards), fh, indent=0)
with open(OUT, "w") as fh:
    fh.write("\n".join(wbtgen.out) + "\n")
print("écrit", os.path.abspath(OUT), len(wbtgen.out), "noeuds ;", len(OBST), "volumes ->", os.path.abspath(OBST_OUT))
