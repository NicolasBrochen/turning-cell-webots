"""Control images of the mixed cell (used by tools/sim_check_mixed.sh with SHOTS=<dir>): exports the 3D view at key
moments, detected from the scene (supervisor), then stops the simulation after argv[2] simulated seconds.
  overview (t = 3 s), rail_moving (carriage faster than 1 m/s), crates (TCP 1 low over the crate table),
  lathe (TCP 1 or 2 near the chuck), vf1 (TCP 2 near the vice), steady (overview after the first finished part),
  each one once (the lathe / VF-1 views twice: first visit and steady state).
"""
import math
import os
import sys

from controller import Supervisor

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "mixed_plc"))
import mixed_layout as ML  # noqa: E402

sv = Supervisor()
dt = int(sv.getBasicTimeStep())
out = sys.argv[1] if len(sys.argv) > 1 else "."
end = float(sys.argv[2]) if len(sys.argv) > 2 else 300.0
vp = None
root = sv.getRoot().getField("children")
for i in range(root.getCount()):
    if root.getMFNode(i).getTypeName() == "Viewpoint":
        vp = root.getMFNode(i)


def find(name):
    return sv.getFromDef(name) or sv.getFromDef("RAIL.UR12E." + name) or sv.getFromDef("RAIL." + name)


ur = find("UR12E")
tcp = {1: find("TCP1"), 2: find("TCP2")}


def look(eye, target):
    fx, fy, fz = (target[i] - eye[i] for i in range(3))
    n = math.sqrt(fx * fx + fy * fy + fz * fz)
    x = (fx / n, fy / n, fz / n)
    y = (-x[1], x[0], 0.0)
    ny = math.hypot(y[0], y[1]) or 1.0
    y = (y[0] / ny, y[1] / ny, 0.0)
    z = (x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0])
    m = [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]
    c = max(-1.0, min(1.0, (m[0][0] + m[1][1] + m[2][2] - 1) / 2))
    a = math.acos(c)
    ax = (m[2][1] - m[1][2], m[0][2] - m[2][0], m[1][0] - m[0][1])
    na = math.sqrt(sum(v * v for v in ax)) or 1.0
    vp.getField("position").setSFVec3f(list(eye))
    vp.getField("orientation").setSFRotation([ax[0] / na, ax[1] / na, ax[2] / na, a])


home_pos = vp.getField("position").getSFVec3f() if vp else None
home_ori = vp.getField("orientation").getSFRotation() if vp else None


def shot(name, eye, target):
    if vp is None:
        return
    look(eye, target)
    sv.step(dt)
    sv.step(dt)
    sv.exportImage(os.path.join(out, name + ".jpg"), 90)
    sv.step(dt)
    print("MIXED_SHOTS %s at t = %.1f s" % (name, sv.getTime()), flush=True)
    vp.getField("position").setSFVec3f(home_pos)
    vp.getField("orientation").setSFRotation(home_ori)


LX, LY, LYAW = ML.LATHE
chuck = (LX + math.cos(LYAW) * -0.40 - math.sin(LYAW) * -0.40, LY + math.sin(LYAW) * -0.40 + math.cos(LYAW) * -0.40, 1.10)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "cell_plc"))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "mixed_robot"))
import mixed_plc as PLC  # noqa: E402  (vf1_targets only, no controller started)
vise = PLC.vf1_targets()[2]               # TCP seat in the vice
done = set()
last_x = None
lathe_visits = vf1_visits = 0
near_l = near_v = False
while sv.step(dt) != -1:
    t = sv.getTime()
    p = ur.getPosition() if ur else [0, 0, 0]
    v = 0.0 if last_x is None else (p[0] - last_x) / (dt / 1000.0)
    last_x = p[0]
    tp = {g: (n.getPosition() if n else [9, 9, 9]) for g, n in tcp.items()}
    if "overview" not in done and t > 3.0:
        done.add("overview")
        shot("overview", (0.4, -5.3, 3.6), (0.3, 0.6, 0.7))
        shot("top", (0.4, -0.2, 9.5), (0.4, 0.2, 0.0))
    if "rail_moving" not in done and abs(v) > 1.0 and abs(p[0]) < 0.3:
        done.add("rail_moving")
        shot("rail_moving", (p[0] + 0.3, -1.25, 1.75), (p[0], 0.3, 0.7))
    if "crates" not in done and tp[1][2] < 0.95 and math.dist(tp[1][:2], ML.TABLE[:2]) < 0.45:
        done.add("crates")
        shot("crates", (ML.TABLE[0] + 1.0, ML.TABLE[1] - 0.75, 1.55), (ML.TABLE[0], ML.TABLE[1], 0.6))
    nl = min(math.dist(tp[g], chuck) for g in (1, 2)) < 0.12
    if nl and not near_l:
        lathe_visits += 1
        if lathe_visits in (1, 3):
            shot("lathe_%d" % lathe_visits, (chuck[0] + 1.1, chuck[1] - 1.5, 1.75), (chuck[0], chuck[1] - 0.25, 1.0))
    near_l = nl
    nv = math.dist(tp[2], vise) < 0.12 or math.dist(tp[1], vise) < 0.12
    if nv and not near_v:
        vf1_visits += 1
        if vf1_visits in (1, 3):
            shot("vf1_%d" % vf1_visits, (vise[0] + 0.9, vise[1] - 1.25, 1.55), (vise[0], vise[1] - 0.15, 1.05))
    near_v = nv
    if "vise_closeup" not in done and t >= 168.0:         # milled part in the vice, doors open, table at the load
        done.add("vise_closeup")                          # position: camera inside the VF-1 enclosure
        pc = (vise[0], vise[1] + 0.074, vise[2])          # vice centre on the part axis (= axis of the V)
        shot("vise_closeup", (pc[0] + 0.16, pc[1] - 0.17, pc[2] + 0.10), (pc[0], pc[1] - 0.02, pc[2] - 0.01))
        shot("vise_end_view", (pc[0], pc[1] + 0.20, pc[2] + 0.015), (pc[0], pc[1], pc[2]))   # along the part axis
    if t >= end:
        shot("end_overview", (0.4, -5.3, 3.6), (0.3, 0.6, 0.7))
        print("SIM_CHECK end at %.1f s" % t, flush=True)
        sv.simulationQuit(0)
        break
