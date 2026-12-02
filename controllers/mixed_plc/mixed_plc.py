"""Cell PLC (supervisor) of the mixed cell: UR12e on a Rollon CTU 7th axis tending a Haas ST-20 lathe and a Haas VF-1
machining centre, blank / finished part crates (worlds/mixed_cell.wbt, layout in mixed_layout.py).

Part flow: blank Ø50 x 90 (crate BRUTS) -> ST-20 (turning program of the turning cell) -> VF-1 (vice with V jaws:
probing, flat + cross hole, symbolic marks) -> crate FINIES.
Robot cycle (dual gripper, stepped fingers on gripper 1, see controllers/mixed_robot/mixed_gripper.py):
  crates (rail stop Q_VF1): put the milled part away (gripper 3 = inner pads of gripper 1), pick a blank (gripper 1)
  -> carriage to Q_LATHE -> ST-20: unload the turned part (gripper 2), load the blank (gripper 1)
  -> carriage to Q_VF1 -> VF-1: unload the milled part (gripper 3), load the turned part (gripper 2) -> crates ...
The arm is folded in its transport posture (Q_TRANSPORT) whenever the carriage moves.

Reused without copy from controllers/cell_plc/cell_plc.py: the Lathe class (door, chuck, jaws, turret program,
coolant, air jet, Haas options, entry interlock), the frame helpers and the operator gait. Adapted copies: robot jobs,
scheduling, collision monitor, laser scanner, operator. New: the VF-1 link (controller mixed_vf1, channels 5 / 6),
the part in the vice, the milling marks, cycle time and machine occupancy statistics.

Keys (3D view focused): E = emergency stop (toggle), R = reset, P = operator walks in, S = end-of-cycle stop.
"""
import json
import math
import os
import sys

from controller import DistanceSensor, Supervisor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "cell_plc"))
sys.path.insert(0, os.path.join(HERE, "..", "mixed_robot"))
import cell_plc as CP  # noqa: E402
import mixed_layout as ML  # noqa: E402
from mixed_gripper import PHYS  # noqa: E402

mv, rz, mmul, axis_angle = CP.mv, CP.rz, CP.mmul, CP.axis_angle


def open_async(g):
    """Pre-opening of a gripper before a pick: the fingers open while the arm moves on (no wait)."""
    return {"t": "open", "g": g, "async": True}


def tool_x(g, a, m):
    """cell_plc.tool_x for the physical gripper (gripper 3 = inner pads of gripper 1: same frame as gripper 1)."""
    return CP.tool_x(PHYS[g], a, m)
PART_L, PART_R, GRIP_FROM_BACK = ML.PART_L, ML.PART_R, ML.GRIP_FROM_BACK
OUT_ROBOT_DEFS = ("UR12E", "RAIL.UR12E")


def transpose(a):
    return [[a[j][i] for j in range(3)] for i in range(3)]


# ---------------------------------------------------------------- ST-20 (cell_plc.Lathe at the mixed cell pose)
CP.LATHES["A"] = (ML.LATHE[0], ML.LATHE[2])          # x, yaw used by cell_plc.Lathe.__init__ (runtime only)


class MixedLathe(CP.Lathe):
    """cell_plc.Lathe with a y offset of the machine (the turning cell has its lathes on y = 0)."""

    def __init__(self, plc, name):
        self.y0 = ML.LATHE[1]
        super().__init__(plc, name)

    def world(self, p):
        v = mv(self.R, p)
        return [self.x0 + v[0], self.y0 + v[1], v[2]]

    def door_open_switch(self):
        p = self.door_solid.getPosition()
        y = mv(transpose(self.R), [p[0] - self.x0, p[1] - self.y0, p[2]])[1]
        return CP.DOOR_CLOSED[1] - y >= CP.DOOR_TRAVEL - CP.DOOR_SW_PRETRAVEL

    # robot targets (world frame), mixed cell retreat point
    def tcp_pre(self):
        return self.world([CP.CX, CP.SEAT_FRONT + PART_L - GRIP_FROM_BACK + ML.LATHE_PRE, CP.CZ])

    def tcp_out(self):
        return self.world([ML.LATHE_OUT[0], CP.SEAT_FRONT + PART_L - GRIP_FROM_BACK + ML.LATHE_PRE,
                           CP.CZ + ML.LATHE_OUT[1]])


def lathe_m(lt):
    a = ML.LATHE_M_ANGLE
    return lt.wdir([math.cos(a), 0.0, math.sin(a)])


# ---------------------------------------------------------------- VF-1 (state reported by controllers/mixed_vf1)
def vf1_targets():
    """World TCP targets in the vice (table at the load position): seat = TCP 10 mm inside the turned end of a part
    clamped in the vice, pre = VF1_PRE back along the part axis, out = retreat point. Approach a = table +y."""
    t = ML.table_top_world(ML.VF1_LOAD[0], ML.VF1_LOAD[1])
    px, py, pz = ML.part_in_table()
    a = [0.0, 1.0, 0.0]
    seat = [t[0] + px, t[1] + py - (PART_L / 2 - GRIP_FROM_BACK), t[2] + pz]
    pre = [seat[0], seat[1] - ML.VF1_PRE, seat[2]]
    out = [pre[0], pre[1] - ML.VF1_OUT[0], pre[2] + ML.VF1_OUT[1]]
    m = [math.cos(ML.VF1_M_ANGLE), 0.0, math.sin(ML.VF1_M_ANGLE)]
    return a, m, seat, pre, out


class VF1:
    def __init__(self, plc):
        self.plc = plc
        self.node = plc.getFromDef("VF1")
        self.vise = plc.getFromDef("VISE") or plc.getFromDef("VF1.VISE")
        if self.vise is None:
            slot = self.node.getField("tableSlot")
            self.vise = slot.getMFNode(0)
        self.state = "boot"            # boot | empty | robot | cycle | done
        self.ready = False             # doors open, table at the load position (reported by mixed_vf1)
        self.part = None
        self.cycles = 0
        self.busy_t = 0.0

    def entry_permitted(self):
        return self.ready

    def part_pose(self):
        """World pose of the part in the vice: vice frame (table frame axes) x part_in_table."""
        p = self.vise.getPosition()
        o = self.vise.getOrientation()
        Rv = [[o[0], o[1], o[2]], [o[3], o[4], o[5]], [o[6], o[7], o[8]]]
        px, py, pz = ML.part_in_table()
        rel = [px - ML.VISE["x"], py - ML.VISE["y"], pz]
        c = [p[i] + sum(Rv[i][k] * rel[k] for k in range(3)) for i in range(3)]
        return c, mmul(Rv, ML.PART_R_IN_TABLE)

    def place_part(self):
        if self.part is None:
            return
        n = self.plc.getFromDef(self.part)
        c, R = self.part_pose()
        n.getField("translation").setSFVec3f(c)
        n.getField("rotation").setSFRotation(axis_angle(R))


class MixedPLC(Supervisor):
    def __init__(self):
        super().__init__()
        self.dt_ms = int(self.getBasicTimeStep())
        self.dt = self.dt_ms / 1000.0
        self.ds = {}
        for i in range(self.getNumberOfDevices()):
            d = self.getDeviceByIndex(i)
            if isinstance(d, DistanceSensor):
                d.enable(self.dt_ms * 4)
                self.ds[d.getName()] = d
        self.scan_rays = [(self.ds["scrutateur_%02d" % k], math.pi + math.pi * k / 30) for k in range(31)]
        self.tx, self.rx = self.getDevice("plc_tx"), self.getDevice("robot_rx")
        self.rx.enable(self.dt_ms)
        self.vtx, self.vrx = self.getDevice("vf1_cmd"), self.getDevice("vf1_evt")
        self.vrx.enable(self.dt_ms)
        self.kb = self.getKeyboard()
        self.kb.enable(self.dt_ms)
        self.lathe = MixedLathe(self, "A")
        self.lathes = {"A": self.lathe}          # cell_plc.Lathe reads plc.fault / plc.log / plc.getTime only
        self.vf1 = VF1(self)
        self.crate = {"BRUTS": [None] * 12, "FINIES": [None] * 12}
        self.kind = {}                           # part DEF -> blank | turned | milled
        for k in range(1, 13):
            if self.getFromDef("PART_%d" % k):
                self.crate["BRUTS"][k - 1] = "PART_%d" % k
                self.kind["PART_%d" % k] = "blank"
        self.robot_ready = False
        self.robot_busy = False
        self.job_id = 0
        self.job_name = None
        self.held = {1: None, 2: None}           # physical gripper -> part DEF
        self.station = "V"                       # rail stop the robot is at (V = VF-1 + crates, L = lathe)
        self.fault = None
        self.estop = False
        self.cycle_stop = False
        self.scan_zone = "clear"
        self.scan_clear_t = 0.0
        self.log_lines = []
        self.parts_done = 0
        self.done_times = []
        self.ack_t = None
        self.wait_vf1_ack = None
        self.pending = None
        self.stats = dict(lathe_busy=0.0, lathe_cut=0.0, vf1_busy=0.0, robot_busy=0.0, rail_moves=0, rail_time=0.0,
                          t0=None)
        self.operator = self.getFromDef("OPERATEUR")
        tw = self.getFromDef("TOWER")            # Werma KombiSIGN 71 signal tower (PROTO WermaKombiSign71)
        self.tower = {c: tw.getField(f) for c, f in (("G", "greenLight"), ("O", "orangeLight"), ("R", "redLight"))} \
            if tw else {}
        self.tower_state = None
        self.op = dict(state="away", x=ML.OPERATOR_HOME[0], y=ML.OPERATOR_HOME[1], h=math.pi, t=0.0, phase=0.0)
        self.swap_requested = False
        self.place_operator()
        self.init_collisions()

    # ------------------------------------------------------------------ utilities
    def log(self, msg, overlay=True):
        line = "[%6.1f s] %s" % (self.getTime(), msg)
        print(line)
        if not overlay:
            return
        self.log_lines = (self.log_lines + [line])[-2:]
        if "--sans-ihm" in sys.argv:
            return
        for i, s in enumerate(self.log_lines):
            self.setLabel(i, s, 0.01, 0.83 + 0.035 * i, 0.06, 0xFFE080, 0.0, "Arial")

    def send(self, **m):
        self.tx.send(json.dumps(m))

    def vsend(self, **m):
        self.vtx.send(json.dumps(m))

    def cell_xyz(self, crate, i):
        return ML.cell_xyz(crate, i)

    # ------------------------------------------------------------------ robot jobs (world frame)
    def crate_frame(self, g, crate):
        a = [0, 0, -1]
        sx = 1.0 if ML.CRATES[crate][0] > ML.TABLE[0] else -1.0      # idle gripper away from the table centre
        m = [sx * math.cos(ML.CRATE_M_ANGLE), math.sin(ML.CRATE_M_ANGLE), 0.0]
        return a, tool_x(g, a, m)

    def to_station(self, st):
        """Fold the arm, move the carriage to the rail stop of station st (V / L)."""
        return [dict(t="home"), dict(t="rail", q=ML.Q_VF1 if st == "V" else ML.Q_LATHE, st=st)]

    def crate_steps_pick(self, g, crate, i, part):
        c = self.cell_xyz(crate, i)
        grip = [c[0], c[1], c[2] + PART_L / 2 - GRIP_FROM_BACK]
        above = [grip[0], grip[1], grip[2] + ML.CRATE_UP]
        d, x = self.crate_frame(g, crate)
        return [open_async(g), dict(t="joint", g=g, p=above, a=d, x=x, seed=ML.CRATE_SEEDS[g]),
                dict(t="lin", g=g, p=grip, a=d, x=x, v=0.25),
                dict(t="grip", g=g, part=part), dict(t="lin", g=g, p=above, a=d, x=x, v=0.3)]

    def crate_steps_place(self, g, crate, i):
        c = self.cell_xyz(crate, i)
        grip = [c[0], c[1], c[2] + PART_L / 2 - GRIP_FROM_BACK]
        start = [grip[0], grip[1], grip[2] + 0.02]
        above = [grip[0], grip[1], grip[2] + ML.CRATE_UP]
        d, x = self.crate_frame(g, crate)
        return [dict(t="joint", g=g, p=above, a=d, x=x, seed=ML.CRATE_SEEDS[g]),
                dict(t="lin", g=g, p=start, a=d, x=x, v=0.25),
                dict(t="force", g=g, dir=d, contact=0.02, max=0.035, F=20, v=0.03),
                dict(t="open", g=g), dict(t="lin", g=g, p=above, a=d, x=x, v=0.3)]

    def lathe_steps(self, unload, part=None):
        lt = self.lathe
        a = lt.approach()
        m = lathe_m(lt)
        x1, x2 = tool_x(1, a, m), tool_x(2, a, m)
        out, pre, seat = lt.tcp_out(), lt.tcp_pre(), lt.tcp_seat()
        S = ML.SEEDS
        s = self.to_station("L")
        if unload:
            s += [open_async(2),
                  dict(t="joint", g=2, p=out, a=a, x=x2, seed=S[("L", 2)]),
                  dict(t="lin", g=2, p=pre, a=a, x=x2, v=ML.V_FREE),
                  dict(t="lin", g=2, p=seat, a=a, x=x2, v=0.12), dict(t="grip", g=2, part=part),
                  dict(t="req", what="chuck_open", lathe="A"),
                  dict(t="lin", g=2, p=pre, a=a, x=x2, v=0.2), dict(t="lin", g=2, p=out, a=a, x=x2, v=ML.V_FREE)]
        s += [dict(t="joint", g=1, p=out, a=a, x=x1, seed=S[("L", 1)]), dict(t="lin", g=1, p=pre, a=a, x=x1, v=ML.V_FREE),
              dict(t="force", g=1, dir=a, contact=ML.LATHE_PRE, max=ML.LATHE_PRE + 0.015, F=40, v=0.05),
              dict(t="req", what="chuck_clamp", lathe="A"), dict(t="open", g=1),
              dict(t="lin", g=1, p=pre, a=a, x=x1, v=0.2), dict(t="lin", g=1, p=out, a=a, x=x1, v=ML.V_FREE),
              dict(t="evt", name="clear", lathe="A"), dict(t="home")]
        return s

    def vf1_steps(self, unload, part=None):
        a, m, seat, pre, out = vf1_targets()
        x3, x2 = tool_x(3, a, m), tool_x(2, a, m)
        S = ML.SEEDS
        s = self.to_station("V")
        if unload:
            s += [open_async(3),
                  dict(t="joint", g=3, p=out, a=a, x=x3, seed=S[("V", 3)]),
                  dict(t="lin", g=3, p=pre, a=a, x=x3, v=ML.V_FREE),
                  dict(t="lin", g=3, p=seat, a=a, x=x3, v=0.12), dict(t="grip", g=3, part=part),
                  dict(t="req", what="vise_open", lathe="VF1"),
                  dict(t="lin", g=3, p=pre, a=a, x=x3, v=0.2), dict(t="lin", g=3, p=out, a=a, x=x3, v=ML.V_FREE)]
        s += [dict(t="joint", g=2, p=out, a=a, x=x2, seed=S[("V", 2)]), dict(t="lin", g=2, p=pre, a=a, x=x2, v=ML.V_FREE),
              dict(t="lin", g=2, p=seat, a=a, x=x2, v=0.1),
              dict(t="req", what="vise_clamp", lathe="VF1"), dict(t="open", g=2),
              dict(t="lin", g=2, p=pre, a=a, x=x2, v=0.2), dict(t="lin", g=2, p=out, a=a, x=x2, v=ML.V_FREE),
              dict(t="evt", name="clear", lathe="VF1"), dict(t="home")]
        return s

    def send_job(self, steps, what, name):
        self.job_id += 1
        self.robot_busy = True
        self.job_name = name
        self.job_t0 = self.getTime()
        for st in steps:
            if st["t"] == "rail":
                self.station = st["st"]
        self.send(cmd="job", id=self.job_id, steps=steps)
        self.log("Robot job #%d: %s" % (self.job_id, what))

    def schedule(self):
        if not self.robot_ready or self.robot_busy or self.fault or self.op["state"] != "away":
            return
        h1, h2 = self.held[1], self.held[2]
        if h2:                                                     # turned part -> VF-1
            if self.vf1.state in ("empty", "done") and self.vf1.entry_permitted():
                unload = self.vf1.part is not None
                self.vf1.state = "robot"
                self.send_job(self.vf1_steps(unload, self.vf1.part), "VF-1: %s" % (
                    "unload (gripper 3) + load (gripper 2)" if unload else "load (gripper 2)"), "vf1")
            elif self.station != "V":
                self.send_job(self.to_station("V"), "wait at the VF-1", "wait")
            return
        if h1 and self.kind.get(h1) == "milled":                  # milled part -> output crate
            free = [i for i, p in enumerate(self.crate["FINIES"]) if p is None]
            if free:
                self.pending = ("place", free[0], h1)
                self.send_job(self.to_station("V") + self.crate_steps_place(3, "FINIES", free[0]),
                              "milled part -> output crate (cell %d)" % (free[0] + 1), "place")
            else:
                self.request_swap("output crate full")
            return
        if h1:                                                     # blank -> lathe
            lt = self.lathe
            if lt.state in ("done", "empty") and lt.entry_permitted():
                unload = lt.part is not None
                lt.state = "robot"
                self.send_job(self.lathe_steps(unload, lt.part), "ST-20: %s" % (
                    "unload (gripper 2) + load (gripper 1)" if unload else "load (gripper 1)"), "lathe")
            elif self.station != "L":
                self.send_job(self.to_station("L"), "wait at the ST-20", "wait")
            return
        if self.cycle_stop:
            return
        cells = [i for i, p in enumerate(self.crate["BRUTS"]) if p]
        if cells:
            i = cells[0]
            part = self.crate["BRUTS"][i]
            self.pending = ("pick", i, part)
            self.send_job(self.to_station("V") + self.crate_steps_pick(1, "BRUTS", i, part),
                          "pick a blank (cell %d)" % (i + 1), "pick")
        else:
            self.request_swap("blank crate empty")

    def robot_events(self):
        while self.rx.getQueueLength() > 0:
            m = json.loads(self.rx.getString())
            self.rx.nextPacket()
            e = m.get("evt")
            if e == "ready":
                self.robot_ready = True
                self.log("UR12e ready")
            elif e == "gripped":
                g = PHYS[m["g"]]
                self.held[g] = m["part"]
                pend = self.pending
                if pend and pend[0] == "pick" and pend[2] == m["part"]:
                    self.crate["BRUTS"][pend[1]] = None
                if self.lathe.part == m["part"]:
                    self.lathe.part = None
                    self.kind[m["part"]] = "turned"
                if self.vf1.part == m["part"]:
                    self.vf1.part = None
                    self.kind[m["part"]] = "milled"
                self.log("Gripper %d: part gripped (%d N / %d N fingertip force)" % (m["g"], m["Fa"], m["Fb"]))
            elif e == "force_contact":
                self.log("F/T sensor: contact detected at %.0f N" % m["F"])
            elif e == "rail_at":
                self.stats["rail_moves"] += 1 if m.get("T") else 0
                self.stats["rail_time"] += m.get("T") or 0.0
                self.log("Rail at %.3f m (%.2f s)" % (m["q"], m.get("T") or 0.0), overlay=False)
            elif e == "req":
                w = m["what"]
                if w == "chuck_open":
                    self.lathe.jaw_target = 0.05
                    self.ack_t = 0.6
                    self.log("Lathe: chuck open")
                elif w == "chuck_clamp":
                    self.lathe.part = self.held[1]
                    self.lathe.finished = False
                    self.lathe.jaw_target = PART_R
                    self.ack_t = 0.6
                    self.log("Lathe: chuck clamped")
                elif w == "vise_open":
                    self.vsend(cmd="unclamp")
                    self.wait_vf1_ack = "unclamped"
                elif w == "vise_clamp":
                    self.vf1.part = self.held[2]
                    self.vf1.place_part()
                    self.vsend(cmd="clamp", part=self.vf1.part)
                    self.wait_vf1_ack = "clamped"
            elif e == "released":
                g, d = PHYS[m["g"]], m["part"]
                self.held[g] = None
                pend = self.pending
                if pend and pend[0] == "place" and pend[2] == d:
                    self.crate["FINIES"][pend[1]] = d
                    self.snap_in_crate(d, "FINIES", pend[1])
                    self.parts_done += 1
                    self.done_times.append(self.getTime())
                    self.log("Finished part %s in the output crate (%d done)" % (d, self.parts_done))
                    self.report_stats()
                if self.lathe.part == d:
                    self.lathe.angle = 0.0
                    self.lathe.place_part()
                if self.vf1.part == d:
                    self.vf1.place_part()
            elif e == "clear":
                if m.get("lathe") == "VF1":
                    self.vf1.state = "cycle"
                    self.vsend(cmd="cycle", part=self.vf1.part)
                    self.log("VF-1: robot clear, cycle start")
                else:
                    self.lathe.start_cycle()
            elif e == "job_done":
                self.robot_busy = False
                self.stats["robot_busy"] += self.getTime() - self.job_t0 if self.job_name != "wait" else 0.0
            elif e == "error":
                self.log("ROBOT: " + m.get("msg", ""))

    def vf1_events(self):
        while self.vrx.getQueueLength() > 0:
            m = json.loads(self.vrx.getString())
            self.vrx.nextPacket()
            e = m.get("evt")
            if e == "ready":
                self.vf1.ready = True
                if self.vf1.state == "boot":
                    self.vf1.state = "empty"
                    self.log("VF-1 ready (doors open, table at the load position)")
            elif e == "busy":
                self.vf1.ready = False
            elif e == "done":
                self.vf1.ready = True
                self.vf1.state = "done"
                self.vf1.cycles += 1
                self.vf1.busy_t += m.get("T", 0.0)
                self.stats["vf1_busy"] += m.get("T", 0.0)
                self.log("VF-1: part milled (%.1f s), doors open" % m.get("T", 0.0))
            elif e == "mark":
                d = self.vf1.part
                if d:
                    k = d.split("_")[1]
                    n = self.getFromDef(("MFL_" if m["what"] == "flat" else "MHO_") + k)
                    if n:
                        n.getField("scale").setSFVec3f([1, 1, 1])
            elif e in ("clamped", "unclamped"):
                self.log("VF-1: vice %s (jaw %.2f mm, part sensor %s)" % (
                    e, m.get("jaw", 0) * 1000, m.get("part", "?")))
                if self.wait_vf1_ack == e:
                    self.wait_vf1_ack = None
                    self.send(cmd="ack")
            elif e == "log":
                print("[%6.1f s] VF-1 %s" % (self.getTime(), m.get("msg", "")))

    def snap_in_crate(self, d, crate, i):
        n = self.getFromDef(d)
        n.getField("translation").setSFVec3f(self.cell_xyz(crate, i))
        n.getField("rotation").setSFRotation([0, 0, 1, 0])

    # ------------------------------------------------------------------ statistics
    def report_stats(self):
        t = self.getTime()
        t0 = self.stats["t0"] or 0.0
        el = max(1e-6, t - t0)
        dts = [b - a for a, b in zip(self.done_times, self.done_times[1:])]
        ct = ("%.1f s (last), %.1f s (mean of %d)" % (dts[-1], sum(dts) / len(dts), len(dts))) if dts else "n/a"
        self.log("STATS t=%.1f s: %d parts done, cycle time %s; occupancy since the first load: ST-20 %.0f %% "
                 "(spindle %.0f %%), VF-1 %.0f %%, robot %.0f %%; rail %d moves %.1f s" % (
                     t, self.parts_done, ct, 100 * self.stats["lathe_busy"] / el, 100 * self.stats["lathe_cut"] / el,
                     100 * self.stats["vf1_busy"] / el, 100 * self.stats["robot_busy"] / el, self.stats["rail_moves"],
                     self.stats["rail_time"]), overlay=False)

    # ------------------------------------------------------------------ operator (crate exchange)
    def request_swap(self, why):
        if not self.swap_requested and self.op["state"] == "away":
            self.swap_requested = True
            self.log("Crate exchange requested (%s)" % why)
            self.op["state"], self.op["t"] = "walk_in", 0.0

    def place_operator(self):
        o = self.op
        self.operator.getField("translation").setSFVec3f([o["x"], o["y"], 1.27])
        self.operator.getField("rotation").setSFRotation([0, 0, 1, o["h"]])

    def gait(self, moving):
        o = self.op
        if moving:
            o["phase"] = (o["phase"] + 0.9 * self.dt / 0.22) % 8
        k = int(o["phase"]) % 8
        r = o["phase"] - int(o["phase"])
        for name, tab in zip(CP.GAIT_FIELDS, CP.GAIT):
            v = tab[k] * (1 - r) + tab[(k + 1) % 8] * r if moving else 0.0
            self.operator.getField(name).setSFFloat(v)

    def plant_operator(self):
        o = self.op
        if o["state"] in ("walk_in", "walk_out"):
            tx, ty = ML.OPERATOR_TABLE if o["state"] == "walk_in" else ML.OPERATOR_HOME
            dx, dy = tx - o["x"], ty - o["y"]
            d = math.hypot(dx, dy)
            v = 0.9 * self.dt
            if d <= v:
                o["x"], o["y"] = tx, ty
                if o["state"] == "walk_in":
                    o["state"], o["t"] = "swap", 0.0
                    o["h"] = math.pi / 2
                    self.log("Operator at the crate table: exchanging crates")
                else:
                    o["state"] = "away"
                    o["h"] = math.pi
                self.gait(False)
            else:
                o["x"] += dx / d * v
                o["y"] += dy / d * v
                o["h"] = math.atan2(dy, dx)
                self.gait(True)
            self.place_operator()
        elif o["state"] == "swap":
            o["t"] += self.dt
            if o["t"] > 4.0:
                self.do_swap()
                o["state"] = "walk_out"
                self.swap_requested = False

    def do_swap(self):
        """New blank crate / empty output crate: the finished parts are recycled as blanks (simulation pool)."""
        moved = 0
        for i, d in enumerate(self.crate["FINIES"]):
            if d is None:
                continue
            free = [j for j, p in enumerate(self.crate["BRUTS"]) if p is None]
            if not free:
                break
            j = free[-1]
            self.crate["BRUTS"][j] = d
            self.crate["FINIES"][i] = None
            self.kind[d] = "blank"
            self.snap_in_crate(d, "BRUTS", j)
            k = d.split("_")[1]
            self.getFromDef("SLV_" + k).getField("scale").setSFVec3f([1, 1, 0.9999])
            self.getFromDef("SLV_" + k).getField("translation").setSFVec3f([0, 0, 0.0225])
            self.getFromDef("PBO_" + k).getField("radius").setSFFloat(PART_R)
            for pre in ("MFL_", "MHO_"):
                self.getFromDef(pre + k).getField("scale").setSFVec3f([0.001, 0.001, 0.001])
            moved += 1
        self.log("Crates exchanged: %d new blanks, empty output crate" % moved)

    # ------------------------------------------------------------------ collision monitor (as cell_plc)
    def init_collisions(self):
        self.ur = None
        for d in OUT_ROBOT_DEFS:
            self.ur = self.ur or self.getFromDef(d)
        if self.ur is None:
            raise SystemExit("MIXED_PLC: UR12E node not found")
        self.coll_markers = [self.getFromDef("COLL_%d" % k) for k in range(8)]
        self.coll_k = 0
        self.coll_count = 0
        self.coll_last = {}
        self.coll_obstacles = []
        for d in ("TOUR_A", "VF1", "TABLE", "CAISSE_BRUTS", "CAISSE_FINIES", "ALVEOLES_BRUTS", "ALVEOLES_FINIES",
                  "OPERATEUR", "SOL"):
            n = self.getFromDef(d)
            if n:
                self.coll_obstacles.append((d, n))
        self.parts = []
        for k in range(1, 13):
            n = self.getFromDef("PART_%d" % k)
            if n:
                self.parts.append(("PART_%d" % k, n))
                self.coll_obstacles.append(("PART_%d" % k, n))
        self.node_names = {}

    def node_name(self, nid, p=None):
        if nid not in self.node_names and self.getFromId(nid) is None:
            tcps = [self.getFromDef("TCP1"), self.getFromDef("TCP2")]
            near = p is not None and any(t and math.dist(p, t.getPosition()) < 0.3 for t in tcps)
            return "dual gripper / wrist" if near else "UR12e arm"
        if nid not in self.node_names:
            n = self.getFromId(nid)
            name = "?"
            if n:
                f = n.getField("name") or (n.getProtoField("name") if hasattr(n, "getProtoField") else None)
                name = f.getSFString() if f else n.getTypeName()
            self.node_names[nid] = name
        return self.node_names[nid]

    collisions_cp = staticmethod(CP.CellPLC.cp_fields)

    def collisions(self):
        cps = self.ur.getContactPoints(True)
        if not cps:
            return
        hits = []
        for cp in cps:
            p, nid = self.collisions_cp(cp)
            link = self.node_name(nid, p)
            if link.endswith("_effort"):
                if any(math.dist(p, n.getPosition()) < 0.07 for _, n in self.parts):
                    continue
            hits.append((link, p))
        if not hits:
            return
        t = self.getTime()
        for link, p in hits:
            other = None
            for d, n in self.coll_obstacles:
                for cp in n.getContactPoints(True) or []:
                    if math.dist(self.collisions_cp(cp)[0], p) < 0.003:
                        other = d
                        break
                if other:
                    break
            if other is None:
                others = [l2 for l2, p2 in hits if l2 != link and math.dist(p2, p) < 0.003]
                other = ("UR12e " + others[0]) if others else "UR12e (self) / unknown"
            key = (link, other)
            if t - self.coll_last.get(key, -9.0) < 2.0:
                continue
            self.coll_last[key] = t
            self.coll_count += 1
            m = self.coll_markers[self.coll_k % len(self.coll_markers)]
            self.coll_k += 1
            if m:
                m.getField("translation").setSFVec3f(p)
            msg = "COLLISION #%d: %s <-> %s at (%.2f, %.2f, %.2f)" % (self.coll_count, link, other, p[0], p[1], p[2])
            print("[%6.1f s] %s" % (t, msg))
            if "--sans-ihm" not in sys.argv:
                self.setLabel(2, msg, 0.01, 0.80, 0.06, 0xFF3030, 0.0, "Arial")

    # ------------------------------------------------------------------ safety
    def scanner(self):
        prot = warn = 0
        px, py, _ = ML.SCAN_POS
        P, Wn = ML.SCAN_PROT, ML.SCAN_WARN
        for ds, a in self.scan_rays:
            r = ds.getValue()
            if r >= 3.95:
                continue
            x, y = px + r * math.cos(a), py + r * math.sin(a)
            if P[0] <= x <= P[1] and P[2] <= y <= P[3]:
                prot += 1
            elif Wn[0] <= x <= Wn[1] and Wn[2] <= y <= Wn[3]:
                warn += 1
        zone = "protective" if prot else ("warning" if warn else "clear")
        if zone == "clear" and self.scan_zone != "clear":
            self.scan_clear_t += 4 * self.dt
            if self.scan_clear_t < 1.0:
                return
        self.scan_clear_t = 0.0
        if zone != self.scan_zone:
            self.scan_zone = zone
            if zone == "protective":
                self.send(cmd="hold")
                self.log("Laser scanner: person in protective field -> robot protective stop")
            elif zone == "warning":
                self.send(cmd="release_hold")
                self.send(cmd="speed", value=0.25)
                self.log("Laser scanner: person in warning field -> reduced speed 25 %")
            else:
                self.send(cmd="release_hold")
                self.send(cmd="speed", value=1.0)
                self.log("Laser scanner: zone clear -> full speed")

    def update_tower(self):
        """Cell signal tower: red = emergency stop, fault or person in the protective field; orange = person in the
        warning field, operator at the crates or crate swap pending; green = automatic cycle running."""
        if not self.tower:
            return
        red = self.estop or self.fault is not None or self.scan_zone == "protective"
        orange = not red and (self.scan_zone == "warning" or self.op["state"] != "away" or self.swap_requested)
        state = (not red and not orange, orange, red)
        if state != self.tower_state:
            self.tower_state = state
            for c, on, col in (("G", state[0], [0, 1, 0]), ("O", state[1], [1, 0.55, 0]), ("R", state[2], [1, 0, 0])):
                self.tower[c].setSFColor(col if on else [0, 0, 0])

    keys = CP.CellPLC.keys

    # ------------------------------------------------------------------ main loop
    def run(self):
        self.step(self.dt_ms)
        self.log("Mixed cell PLC started")
        frame = 0
        while self.step(self.dt_ms) != -1:
            frame += 1
            self.keys()
            if frame % 4 == 0:
                self.scanner()
            if frame % 8 == 0:
                self.update_tower()
            self.robot_events()
            self.vf1_events()
            self.collisions()
            if self.ack_t is not None:
                self.ack_t -= self.dt
                if self.ack_t <= 0:
                    self.ack_t = None
                    self.send(cmd="ack")
            running = self.fault is None
            self.lathe.update(self.dt, running)
            if self.vf1.part and self.vf1.state in ("cycle", "done", "robot") and self.held[1] != self.vf1.part \
                    and self.held[2] != self.vf1.part:
                self.vf1.place_part()                   # the part rides on the table while it is machined
            if self.stats["t0"] is None and self.lathe.state != "empty":
                self.stats["t0"] = self.getTime()
            if self.lathe.state in ("closing", "cutting", "opening"):
                self.stats["lathe_busy"] += self.dt
            if self.lathe.state == "cutting":
                self.stats["lathe_cut"] += self.dt
            self.plant_operator()
            if running:
                self.schedule()
            if frame % int(60.0 / self.dt) == 0:
                self.report_stats()


if __name__ == "__main__":
    MixedPLC().run()
