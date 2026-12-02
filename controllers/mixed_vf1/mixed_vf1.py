"""Haas VF-1 of the mixed cell (controller of the HaasVF1 node, supervisor): one SCHUNK KSP3-F 100 vice with V top
jaws holding the turned part horizontally (axis along table y, turned end towards the door), Renishaw OMP40-2 probe,
OTS tool setter, auto air gun. Adapted copy of controllers/vf1_demo/vf1_demo.py (axes, doors, umbrella tool change,
two-touch probing, OTS check, air blast, clearance monitor); machine constants from vf1_layout.py, cell layout from
controllers/mixed_plc/mixed_layout.py.

Link with the cell PLC (mixed_plc): commands on "vf1_rx" (channel 5), events on "vf1_tx" (channel 6), JSON.
  PLC -> VF-1: {"cmd": "clamp"} / {"cmd": "unclamp"} (robot handshakes, doors open, table at the load position),
               {"cmd": "cycle"} (robot clear: doors close, machining, doors open)
  VF-1 -> PLC: {"evt": "ready"} (doors open, table at the load position), {"evt": "busy"}, {"evt": "done", "T": s},
               {"evt": "clamped"|"unclamped", "jaw": m, "part": "present"|"absent"},
               {"evt": "mark", "what": "flat"|"hole"} (the PLC shows the milling marks on the part), {"evt": "log"}
Start-up (once, before the first "ready"): tool setting. Doors close, then each tool of the cycle (T1 end mill, T5 spot
drill, T10 drill) is fetched and its tip is touched on the OTS tool setter (two-touch move); the length read from the
Z axis at the trigger is stored and used by every later positioning (z_for_tip) in place of the nominal length. The
per-cycle OTS check of the drill (broken tool) is kept. The PLC sends no job to the machine before "ready".
Cycle (one part): doors close -> M06 probe, optical switch-on, probing of the part (top of the Ø50, both sides, end
face of the turned end) -> M06 T1 end mill D12: flat on the Ø50 (3 passes, 3.5 mm deep) -> M06 T5 spot drill ->
M06 T10 drill D8.5: cross hole (peck) in the middle of the flat -> OTS broken tool check of the drill -> M83 air blast
-> table back to the load position, doors open. The vice stays clamped until the robot asks for it to open.
"""
import json
import math
import os
import sys

from controller import Supervisor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "mixed_plc"))
import mixed_layout as ML  # noqa: E402
VL = ML.VL                                                    # controllers/vf1_demo/vf1_layout.py

# copied from controllers/vf1_demo/vf1_demo.py (haas_vf1.json key_positions.tool_change / tools)
Z_CLAMP = -0.1225
TOOL_PARK = 3.0
POCKETS = 20
PROBE_BALL_R = 0.003
TOOL_DATA = {1: ("mill", 0.118, 80.0), 2: ("drill", 0.165, 90.0), 3: ("face", 0.090, 50.0),
             4: ("mill", 0.107, 70.0), 5: ("drill", 0.100, 100.0), 6: ("tap", 0.128, 25.0),
             7: ("mill", 0.115, 110.0), 8: ("chamfer", 0.088, 90.0)}
PROBE_DATA = ("probe", 0.120, 0.0)
tool_len = {}                           # measured tool lengths (m), filled once by measure_tools() at start-up
touch_at = {}                           # Z axis position at the last touch trigger
T_MILL, T_SPOT, T_DRILL = 1, 5, 10
RAPID = 0.42
FEED_SPOT, FEED_DRILL, FEED_MILL = 0.006, 0.008, 0.025
PROBE_FAST, PROBE_SLOW, PROBE_POS = 0.008, 0.002, 0.05
SHUTTLE, CAROUSEL = 0.25, 1.2
DRAWBAR = 0.3
DOOR_SPEED = 0.2
LOAD_X, LOAD_Y, LOAD_Z = ML.VF1_LOAD
GREEN, RED, OFF = [0.0, 1.0, 0.1], [1.0, 0.05, 0.0], [0.0, 0.0, 0.0]
FLAT_DEPTH = 0.002                     # flat 2 mm deep on the Ø50 (19.6 mm wide; part top 5 mm above the V jaws)
HOLE_DEPTH = 2 * ML.PART_R - FLAT_DEPTH - 0.002   # cross hole from the flat, 2 mm short of the bottom (vice body below)

robot = Supervisor()
dt = int(robot.getBasicTimeStep())
me = robot.getSelf()
tx, rx = robot.getDevice("vf1_tx"), robot.getDevice("vf1_rx")
rx.enable(dt)
names = ("x", "y", "z", "door left", "door right", "carousel slide", "carousel")
motors = {n: robot.getDevice(n + " motor") for n in names}
sensors = {n: robot.getDevice(n + " sensor") for n in names}
spindle = robot.getDevice("spindle motor")
spindle_sensor = robot.getDevice("spindle sensor")
for s in list(sensors.values()) + [spindle_sensor]:
    s.enable(dt)
SLIDE = motors["carousel slide"].getMaxPosition()
robot.step(dt)

f = me.getField("tools")
loaded = sorted({f.getMFInt32(i) for i in range(f.getCount()) if 1 <= f.getMFInt32(i) <= POCKETS})
current = me.getField("spindleTool").getSFInt32()
current = current if current in loaded else 0
PROBE_TOOL = me.getField("probeTool").getSFInt32()
copies = {(n, w): me.getFromProtoDef("TOOL_%s%d" % (w, n)) for n in loaded for w in "PS"}
if any(v is None for v in copies.values()):
    raise SystemExit("MIXED_VF1 missing tool copies (is the controller a supervisor?)")
for n in (PROBE_TOOL, T_MILL, T_SPOT, T_DRILL):
    if n not in loaded:
        raise SystemExit("MIXED_VF1 tool %d is not loaded (world field tools / probeTool)" % n)
_proto = os.path.join(HERE, "..", "..", "protos", "HaasVF1.proto")
with open(_proto) as fh:
    _txt = fh.read()
_TOOLS = json.loads(_txt.split("const TOOLS = ", 1)[1].split(";\n", 1)[0])
_PROBE = json.loads(_txt.split("const PROBE = ", 1)[1].split(";\n", 1)[0])


def tool_cyls(n):
    if not n:
        return []
    t = _PROBE if n == PROBE_TOOL else _TOOLS[(n - 1) % len(_TOOLS)]
    return [(r, z0 - r, z0 + r) if kind == "sphere" else (r, min(z0, z1), max(z0, z1)) for kind, r, z0, z1, _ in t["parts"]]


def tool_data(n):
    return PROBE_DATA if n == PROBE_TOOL else TOOL_DATA[(n - 1) % len(TOOL_DATA) + 1]


# ---- equipment on the table
slot = me.getField("tableSlot")
equip = {}
for i in range(slot.getCount()):
    nd = slot.getMFNode(i)
    nf = nd.getField("name")
    if nf is not None:
        equip[nf.getSFString()] = nd
V = ML.VISE
vise_node = equip.get(V["name"])
ots = equip.get("Renishaw OTS")
jaw_motor = robot.getDevice(V["prefix"] + "jaw motor::a")
jaw_sensor = robot.getDevice(V["prefix"] + "jaw sensor")
part_sensor = robot.getDevice(V["prefix"] + "part sensor")
if vise_node is None or ots is None or jaw_motor is None or jaw_sensor is None or part_sensor is None:
    raise SystemExit("MIXED_VF1 vice / OTS / vice devices not found in tableSlot")
jaw_sensor.enable(dt)
part_sensor.enable(dt)
KP = ML.ksp3()
STROKE = KP["stroke_per_jaw"]
PX, PY, PZ = ML.part_in_table()       # part origin (table frame): axis height PZ, raw half y in [PY, PY + 0.045]
RAW_Y = (PY, PY + ML.PART_L / 2)
TOP = PZ + ML.PART_R                  # top of the Ø50
SEAT = ML.vise_seat_z()


# ---- clearance shapes (table frame, vf1_layout conventions)
def shapes(with_part):
    L_, W_ = KP["body_size_xy"]
    vx, vy = V["x"], V["y"]
    so = ML.VISE_CLAMP_W / 2 + ML.VISE_CLAMP_AT
    out = [("box", "vise plate", (vx - (L_ + 0.01) / 2, vy - (W_ + 0.08) / 2, 0), (vx + (L_ + 0.01) / 2, vy + (W_ + 0.08) / 2, ML.VISE_PLATE)),
           ("box", "vise body", (vx - 0.05, vy - 0.05, ML.VISE_PLATE), (vx + 0.05, vy + 0.05, ML.VISE_PLATE + KP["body_top_in_gap_z"])),
           # top jaws with the horizontal V: envelope at the closed position, the V notch not cut out (the part sits
           # in it, the tools stay above the jaws or between their faces)
           ("box", "vise jaw a", (vx - so - ML.VISE_JAW_T, vy - 0.027, SEAT), (vx - so + STROKE, vy + 0.027, SEAT + ML.VISE_JAW_H)),
           ("box", "vise jaw b", (vx + so - STROKE, vy - 0.027, SEAT), (vx + so + ML.VISE_JAW_T, vy + 0.027, SEAT + ML.VISE_JAW_H))]
    if with_part:
        out.append(("box", "part raw", (PX - ML.PART_R, RAW_Y[0], PZ - ML.PART_R), (PX + ML.PART_R, RAW_Y[1], TOP)))
        out.append(("box", "part turned", (PX - 0.0185, PY - ML.PART_L / 2, PZ - 0.0185), (PX + 0.0185, PY, PZ + 0.0185)))
    o = ML.OTS
    out.append(("cyl", "OTS body", (o["x"], o["y"]), 0.035, 0.0, 0.068))
    out.append(("cyl", "OTS disc", (o["x"], o["y"]), 0.0125, 0.073, 0.098))
    return out


allowed = set()
clear_min = {}
phase = "start"
has_part = False


def send(**m):
    tx.send(json.dumps(m))


def say(msg):
    print("[%6.1f s] VF1 %s" % (robot.getTime(), msg), flush=True)


def monitor():
    X, Y, Z = (sensors[a].getValue() for a in "xyz")
    head = VL.head_shapes(X, Y, Z, tool_cyls(current))
    for s in shapes(has_part):
        if s[1] in allowed:
            continue
        d = min(VL.dist(h, s) for h in head)
        if s[1] not in clear_min or d < clear_min[s[1]][0]:
            clear_min[s[1]] = (d, phase, robot.getTime())
        if d < 1e-4:
            say("COLLISION %s / head-tool T%d (%s)" % (s[1], current, phase))


inbox = []


def poll():
    while rx.getQueueLength() > 0:
        inbox.append(json.loads(rx.getString()))
        rx.nextPacket()


def step(seconds=None):
    n = 1 if seconds is None else max(1, int(round(seconds * 1000.0 / dt)))
    for _ in range(n):
        if robot.step(dt) == -1:
            raise SystemExit
        poll()
        monitor()


def move(target, speed=None, timeout=60.0, tol=5e-4):
    if speed is not None:
        d = {n: abs(v - sensors[n].getValue()) for n, v in target.items()}
        dist = math.sqrt(sum(v * v for n, v in d.items() if n in ("x", "y", "z"))) or max(d.values()) or 1.0
        for n in target:
            motors[n].setVelocity(min(motors[n].getMaxVelocity(), max(1e-4, speed * d[n] / dist)))
    for n, v in target.items():
        motors[n].setPosition(v)
    t = 0.0
    while t < timeout:
        step()
        t += dt / 1000.0
        if all(abs(sensors[n].getValue() - v) < tol for n, v in target.items()):
            return
    say("warning: timeout on %s" % target)


def transfer(n, to_spindle):
    copies[(n, "S")].setJointPosition(0.0 if to_spindle else -TOOL_PARK)
    copies[(n, "P")].setJointPosition(-TOOL_PARK if to_spindle else 0.0)


def orient_spindle():
    a = spindle_sensor.getValue()
    target = 2 * math.pi * math.ceil(a / (2 * math.pi) + 0.25)
    spindle.setVelocity(40.0)
    spindle.setPosition(target)
    while abs(spindle_sensor.getValue() - target) > 1e-3:
        step()


def spin(speed):
    if speed:
        spindle.setPosition(float("inf"))
        spindle.setVelocity(speed)
    else:
        a = spindle_sensor.getValue()
        spindle.setVelocity(40.0)
        spindle.setPosition(a if a == a else 0.0)


def tool_change(new):
    global current, phase
    if new == current:
        return
    phase = "tool change T%d" % new
    t0 = robot.getTime()
    move({"z": Z_CLAMP}, RAPID)
    orient_spindle()
    move({"carousel slide": SLIDE}, SHUTTLE)
    if current:
        step(DRAWBAR)
        transfer(current, to_spindle=False)
    current = 0
    move({"z": 0.0}, RAPID)
    a = sensors["carousel"].getValue()
    target = (new - 1) * 2 * math.pi / POCKETS
    target += 2 * math.pi * round((a - target) / (2 * math.pi))
    move({"carousel": target}, CAROUSEL, tol=1e-3)
    move({"z": Z_CLAMP}, RAPID)
    step(DRAWBAR)
    transfer(new, to_spindle=True)
    current = new
    move({"carousel slide": 0.0}, SHUTTLE)
    say("M06 T%d: %.1f s" % (new, robot.getTime() - t0))


def z_for_tip(n, tip_z):
    return tip_z + VL.GROOVE_TO_NOSE + tool_len.get(n, tool_data(n)[1]) - VL.NOSE_Z_TOP


def goto(xt, yt, tip_zt, speed=RAPID, tol=5e-4):
    X, Y = VL.spindle_over(xt, yt)
    move({"x": X, "y": Y, "z": z_for_tip(current, VL.TABLE_TOP + tip_zt)}, speed, tol=tol)


def safe_z(margin=0.03):
    top = max((s[3][2] if s[0] == "box" else s[5]) for s in shapes(has_part))
    return top + margin


def retract_to(xt, yt, margin=0.03):
    Z = sensors["z"].getValue()
    zs = z_for_tip(current, VL.TABLE_TOP + safe_z(margin))
    if Z < zs:
        move({"z": zs}, RAPID)
    X, Y = VL.spindle_over(xt, yt)
    move({"x": X, "y": Y}, RAPID)


def doors(opening):
    global phase
    phase = "doors"
    move({"door left": ML.DOOR_OPEN if opening else 0.0, "door right": ML.DOOR_OPEN if opening else 0.0}, DOOR_SPEED)


def led(colour, what="probe"):
    (me.getField("probeLedColor") if what == "probe" else ots.getField("ledColor")).setSFColor(colour)


def touch(contact, direction, what="probe"):
    """Two-touch probing move (vf1_demo.touch): `contact` = ball centre (probe) or tool tip (OTS), table frame."""
    c, d = contact, direction
    off = PROBE_BALL_R if what == "probe" else 0.0

    def tip(k):
        return c[0] - d[0] * k, c[1] - d[1] * k, c[2] - d[2] * k - off

    goto(*tip(0.005), speed=PROBE_POS, tol=1e-4)
    goto(*tip(0.0), speed=PROBE_FAST, tol=5e-5)
    led(RED, what)
    step(0.1)
    goto(*tip(0.002), speed=PROBE_POS, tol=5e-5)
    led(GREEN, what)
    goto(*tip(0.0), speed=PROBE_SLOW, tol=2e-5)
    touch_at["z"] = sensors["z"].getValue()
    led(RED, what)
    step(0.1)
    goto(*tip(0.005), speed=PROBE_POS, tol=1e-4)
    led(GREEN, what)
    return c


# ---- vice
def vise_state():
    p = jaw_sensor.getValue()
    if p < 2e-4:
        return "unclamped"
    if p > STROKE - 2e-4:
        return "closed without part (fault)"
    if abs(p - ML.VISE_CLAMP_AT) < 5e-4:
        return "clamped"
    return "moving"


def part_distance():
    img = part_sensor.getRangeImage()
    d = img[0] if img else float("inf")
    return d if d == d else float("inf")


def clamp(close, plc_part=None):
    """Clamp / unclamp; the jaws stop on the part (contact at VISE_CLAMP_AT) when the part sensor sees one.
    plc_part: what the PLC believes (the robot put a part): only used, with a warning, if the sensor gives no image."""
    global phase
    phase = "vice"
    step(0.05)                                            # fresh image of the part sensor
    d = part_distance()
    present = d < 0.03
    if close and not present and plc_part and d == float("inf"):
        say("WARNING part sensor gives no reading (RangeFinder not rendered?): clamping on the PLC information")
        present = True
    target = (ML.VISE_CLAMP_AT if present else STROKE) if close else 0.0
    jaw_motor.setPosition(target)
    while abs(jaw_sensor.getValue() - target) > 2e-5:
        step()
    step(0.3)                                             # pressure build-up / switch debounce
    st = vise_state()
    send(evt="clamped" if close else "unclamped", jaw=round(jaw_sensor.getValue(), 5),
         part="present" if present else "absent", state=st)
    say("vice %s: jaw %.2f mm, part sensor %.1f mm -> %s" % ("clamp" if close else "unclamp",
                                                              jaw_sensor.getValue() * 1000, part_distance() * 1000, st))


# ---- machining program of one part
def probe_part():
    global phase, allowed
    tool_change(PROBE_TOOL)
    phase = "probing"
    led(GREEN)
    step(0.5)
    r = PROBE_BALL_R
    cy = sum(RAW_Y) / 2
    allowed = {"part raw", "part turned"}
    retract_to(PX, cy)
    z = touch((PX, cy, TOP + r), (0, 0, -1))
    found = []
    ys = RAW_Y[0] + 0.006                                 # sides: on the Ø50 in front of the jaws (they cover y > -0.107)
    for sx in (-1, 1):
        hx = ML.PART_R + r
        start = (PX + sx * (hx + 0.008), ys)
        goto(start[0], start[1], TOP + 0.01)
        goto(start[0], start[1], PZ - r, speed=PROBE_POS)
        found.append(touch((PX + sx * hx, ys, PZ), (-sx, 0, 0)))
        goto(start[0], start[1], PZ - r, speed=PROBE_POS)
        goto(start[0], start[1], TOP + 0.01)
    end_y = PY - ML.PART_L / 2                            # turned end face (towards the door)
    goto(PX, end_y - r - 0.008, TOP + 0.01)
    goto(PX, end_y - r - 0.008, PZ - r, speed=PROBE_POS)
    e = touch((PX, end_y - r, PZ), (0, 1, 0))
    goto(PX, end_y - r - 0.008, TOP + 0.01)
    allowed = set()
    led(OFF)
    say("probing: top %.3f mm, axis x %.3f mm, end face y %.3f mm (table)" % (
        (z[2] - r) * 1000, (found[0][0] + found[1][0]) / 2 * 1000, (e[1] + r) * 1000))


def mill_flat():
    global phase, allowed
    tool_change(T_MILL)
    phase = "flat T%d" % T_MILL
    spin(tool_data(T_MILL)[2])
    allowed = {"part raw", "part turned"}
    zf = TOP - FLAT_DEPTH
    y0, y1 = RAW_Y[0] - 0.008, RAW_Y[1] + 0.008
    for k, xo in enumerate((-0.004, 0.0, 0.004)):
        ya, yb = (y1, y0) if k % 2 == 0 else (y0, y1)
        retract_to(PX + xo, ya)
        goto(PX + xo, ya, zf, speed=RAPID)
        goto(PX + xo, yb, zf, speed=FEED_MILL)
        retract_to(PX + xo, yb)
    allowed = set()
    spin(0)
    send(evt="mark", what="flat")


def drill(n, depth, feed, peck=None):
    global phase, allowed
    tool_change(n)
    phase = "drill T%d" % n
    spin(tool_data(n)[2])
    allowed = {"part raw", "part turned"}
    cy = sum(RAW_Y) / 2
    zf = TOP - FLAT_DEPTH
    retract_to(PX, cy)
    goto(PX, cy, zf + 0.003)
    d = 0.0
    while d < depth - 1e-9:
        d = min(depth, d + (peck or depth))
        goto(PX, cy, zf - d, speed=feed)
        goto(PX, cy, zf + 0.003, speed=RAPID)
    retract_to(PX, cy)
    allowed = set()
    spin(0)


def ots_check(n):
    global phase, allowed
    phase = "OTS T%d" % n
    o = ML.OTS
    allowed = {"OTS disc"}
    retract_to(o["x"], o["y"])
    led(GREEN, "ots")
    touch((o["x"], o["y"], 0.098), (0, 0, -1), what="ots")
    led(OFF, "ots")
    allowed = set()
    retract_to(o["x"], o["y"])
    say("OTS broken tool check T%d OK" % n)


def measure_tools():
    """Tool setting, run once at start-up: for each tool used by the cycle, fetch it, touch the OTS disc with the tip
    (two-touch move) and derive the tool length from the Z axis position at the trigger (inverse of z_for_tip)."""
    global phase, allowed
    phase = "tool setting"
    o = ML.OTS
    for n in (T_MILL, T_SPOT, T_DRILL):
        tool_change(n)
        allowed = {"OTS disc"}
        retract_to(o["x"], o["y"])
        led(GREEN, "ots")
        touch((o["x"], o["y"], 0.098), (0, 0, -1), what="ots")
        led(OFF, "ots")
        length = touch_at["z"] - (VL.TABLE_TOP + 0.098) - VL.GROOVE_TO_NOSE + VL.NOSE_Z_TOP
        nominal = tool_data(n)[1]
        tool_len[n] = length
        allowed = set()
        retract_to(o["x"], o["y"])
        say("tool setting T%d: length %.2f mm (nominal %.1f mm)%s" % (
            n, length * 1000, nominal * 1000, "" if abs(length - nominal) < 5e-4 else "  <-- out of tolerance"))


def air_blast():
    global phase
    phase = "air blast"
    spin(30.0)
    cy = sum(RAW_Y) / 2
    retract_to(PX - 0.05, cy + 0.04, margin=0.035)
    me.getField("airBlastTransparency").setSFFloat(0.55)
    for x, y in ((PX - 0.05, cy + 0.04), (PX + 0.05, cy + 0.04), (PX + 0.05, cy - 0.08), (PX - 0.05, cy - 0.08)):
        X, Y = VL.spindle_over(x, y)
        move({"x": X, "y": Y}, 0.15)
    me.getField("airBlastTransparency").setSFFloat(1.0)
    spin(0)


def to_load():
    global phase
    phase = "load position"
    retract_to(*VL.spindle_in_table(LOAD_X, LOAD_Y))
    move({"x": LOAD_X, "y": LOAD_Y, "z": LOAD_Z}, RAPID)


def summary():
    rows = sorted(clear_min.items(), key=lambda kv: kv[1][0])[:6]
    say("clearance minima (head / tool vs vice, part, OTS; expected contacts excluded): " +
        ", ".join("%s %.1f mm (%s)" % (k, d * 1000, ph) for k, (d, ph, t) in rows))
    clear_min.clear()


def cycle():
    global has_part
    t0 = robot.getTime()
    send(evt="busy")
    doors(False)
    say("doors closed, cycle start")
    probe_part()
    mill_flat()
    drill(T_SPOT, 0.002, FEED_SPOT)
    drill(T_DRILL, HOLE_DEPTH, FEED_DRILL, peck=0.017)
    send(evt="mark", what="hole")
    ots_check(T_DRILL)
    air_blast()
    to_load()
    doors(True)
    T = robot.getTime() - t0
    say("cycle done in %.1f s, doors open" % T)
    summary()
    send(evt="done", T=round(T, 2))


# ---- main loop: start at the load position, doors open, vice open
say("tools %s, T%d in the spindle, probe T%d" % (loaded, current, PROBE_TOOL))
spin(0)
move({"x": LOAD_X, "y": LOAD_Y, "z": LOAD_Z}, RAPID)
jaw_motor.setPosition(0.0)
send(evt="busy")
doors(False)
t_set = robot.getTime()
measure_tools()                       # once: the cycle never measures the tools again
to_load()
doors(True)
say("tool setting done in %.1f s" % (robot.getTime() - t_set))
send(evt="ready")
while True:
    step()
    while inbox:
        m = inbox.pop(0)
        c = m.get("cmd")
        if c == "clamp":
            clamp(True, m.get("part"))
            has_part = True
        elif c == "unclamp":
            clamp(False)
        elif c == "cycle":
            has_part = True
            cycle()
        if c == "unclamp":
            has_part = part_distance() < 0.03
        send(evt="ready")
