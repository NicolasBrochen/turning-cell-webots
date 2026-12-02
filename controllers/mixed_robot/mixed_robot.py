"""UR12e controller of the mixed cell (copy of controllers/ur_tending/ur_tending.py adapted to the Rollon CTU 7th axis,
the UR12e kinematics and the stepped dual gripper): dual SCHUNK gripper, fingertip force sensors, emulated 6-axis
wrist F/T sensor.

The cell PLC (mixed_plc) sends jobs as lists of steps (JSON, channel 1); the robot runs them and replies with events
(channel 2). The rail (RollonCTU, controller mixed_rail) is driven through its own link (rail_tx channel 3 ->,
rail_rx channel 4 <-): the arm never moves while the carriage moves.

Steps (world frame; the arm base pose is read from the supervisor at every IK, so it follows the carriage):
  {"t": "joint", "g": 1|2|3, "p": [x,y,z], "a": [approach], "x": [finger axis], "seed": [...]}   joint move (IK)
  {"t": "jq", "q": [6 joints]}                joint move to a given configuration (transport / wait postures)
  {"t": "lin",   "g": ..., "p": ..., "a": ..., "x": ..., "v": m/s}     linear Cartesian move
  {"t": "home"}                               joint move to Q_HOME (transport posture)
  {"t": "rail", "q": q0}                      carriage to q0 (trapezoidal profile of the rail controller), waits
  {"t": "force", ...}, {"t": "grip", ...}, {"t": "open", ...}, {"t": "req", ...}, {"t": "evt", ...}: as ur_tending.
Gripper 3 = inner pads of gripper 1 (stepped fingers, see mixed_gripper.py): same fingers and devices as gripper 1,
TCP 30 mm deeper. PLC -> robot: {"cmd": "hold"} / {"cmd": "release_hold"}, {"cmd": "speed", "value": 0..1}.
"""
import json
import math

from controller import Supervisor

import os
import sys

from mixed_gripper import JAW_STROKE, PHYS, tcp_matrix
from ur12e_kin import fk, ik, pose, wrap_near

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "mixed_plc"))
import mixed_layout as ML  # noqa: E402

JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
TCP = {g: tcp_matrix(g) for g in (1, 2, 3)}    # bent dual gripper, 3 = inner pads of gripper 1 (mixed_gripper.py)
Q_HOME = list(ML.Q_TRANSPORT)                  # folded transport posture (arm base frame), see mixed_layout.py
# The arm starts directly in Q_HOME: the joints are placed there by the supervisor API before the first step.


def start_path(pan0=None):
    return [list(Q_HOME)]


TRACE = bool(os.environ.get("MIXED_TRACE"))   # debug: log every step start with its planned duration
V_JOINT = 1.4           # rad/s (average, quintic profile) ...
V_PEAK = [0.9 * v for v in (2.0944, 2.0944, 3.1416, 3.1416, 3.1416, 3.1416)]   # ... and peak <= 90 % of the UR12e
# joint speed limits (UR12eCad maxVelocity: 120 deg/s base and shoulder, 180 deg/s elsewhere); the quintic peak speed is
# 1.875 x the average
K_CONTACT = 40000.0     # N/m: stiffness of the emulated contact seen by the F/T sensor
GRIP_MIN_F = 50.0       # N per finger to accept a grip
FINGER_CLOSED = JAW_STROKE       # EGK 40: 6 mm per jaw


def quintic(s):
    s = max(0.0, min(1.0, s))
    return s * s * s * (10 - 15 * s + 6 * s * s)


def m3(T):
    return [[T[i][j] for j in range(3)] for i in range(3)]


def mmul3(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def tr3(a):
    return [[a[j][i] for j in range(3)] for i in range(3)]


def axis_angle(m):
    c = max(-1.0, min(1.0, (m[0][0] + m[1][1] + m[2][2] - 1) / 2))
    a = math.acos(c)
    if a < 1e-7:
        return [0, 0, 1, 0]
    if abs(a - math.pi) < 1e-4:
        xx = math.sqrt(max(0, (m[0][0] + 1) / 2))
        yy = math.sqrt(max(0, (m[1][1] + 1) / 2))
        zz = math.sqrt(max(0, (m[2][2] + 1) / 2))
        if xx > 1e-3:
            yy, zz = math.copysign(yy, m[0][1]), math.copysign(zz, m[0][2])
        elif yy > 1e-3:
            zz = math.copysign(zz, m[1][2])
        return [xx, yy, zz, a]
    s = 2 * math.sin(a)
    return [(m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, a]


def rot_from_aa(ax, a):
    x, y, z = ax
    c, s, C = math.cos(a), math.sin(a), 1 - math.cos(a)
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]


class Tending(Supervisor):
    def __init__(self):
        super().__init__()
        self.dt_ms = int(self.getBasicTimeStep())
        self.dt = self.dt_ms / 1000.0
        self.motors = [self.getDevice(n) for n in JOINTS]
        self.sensors = [self.getDevice(n + "_sensor") for n in JOINTS]
        for s in self.sensors:
            s.enable(self.dt_ms)
        for m in self.motors:
            m.setVelocity(m.getMaxVelocity())
        self.fingers = {}
        for g in (1, 2):
            for side in ("a", "b"):
                name = "g%d_doigt_%s" % (g, side)
                mot = self.getDevice(name)
                ts = self.getDevice(name + "_effort")
                ts.enable(self.dt_ms)
                ps = self.getDevice(name + "_pos")
                ps.enable(self.dt_ms)
                mot.setVelocity(0.03)
                mot.enableForceFeedback(self.dt_ms)
                self.fingers[(g, side)] = (mot, ts, ps)
        self.tx = self.getDevice("robot_tx")
        self.rx = self.getDevice("plc_rx")
        self.rx.enable(self.dt_ms)
        self.rail_tx = self.getDevice("rail_tx")
        self.rail_rx = self.getDevice("rail_rx")
        self.rail_rx.enable(self.dt_ms)
        self.rail_wait = False                  # waiting for the carriage
        self.rail_q = None
        self.base = self.getSelf()
        self.held = {1: None, 2: None}          # g -> (node, rel pos, rel rot, DEF)
        self.saved_bo = {}
        self.hold = False
        self.override = 1.0
        self.job = None
        self.steps = []
        self.cur = None
        self.wait_ack = False
        self.ft = [0.0, 0.0, 0.0]               # emulated wrist force (world frame)

    # ------------------------------------------------------------------ helpers
    def send(self, **m):
        self.tx.send(json.dumps(m))

    def base_T(self):
        p = self.base.getPosition()
        o = self.base.getOrientation()
        return [[o[0], o[1], o[2], p[0]], [o[3], o[4], o[5], p[1]], [o[6], o[7], o[8], p[2]], [0, 0, 0, 1]]

    def world_to_base(self, Tw):
        B = self.base_T()
        R = tr3(m3(B))
        p = [Tw[i][3] - B[i][3] for i in range(3)]
        pb = [sum(R[i][k] * p[k] for k in range(3)) for i in range(3)]
        Rb = mmul3(R, m3(Tw))
        return [Rb[0] + [pb[0]], Rb[1] + [pb[1]], Rb[2] + [pb[2]], [0, 0, 0, 1]]

    def target(self, st):
        Tw = pose(st["p"], st["a"], st["x"])
        return self.world_to_base(Tw)

    def solve(self, Tb, g, seed, station=None):
        if station:                                     # preferred configuration family for this station
            q = ik(Tb, station, TCP[g])
            if q is not None:
                return wrap_near(q, seed)
        best = None
        for s in (seed, Q_HOME):
            q = ik(Tb, s, TCP[g])
            if q is None:
                continue
            q = wrap_near(q, seed)          # nearest 2π-equivalent within the joint limits (unwinds if needed)
            d = max(abs(a - b) for a, b in zip(q, seed))
            if best is None or d < best[0]:
                best = (d, q)
        return None if best is None else best[1]

    def tcp_world(self, g, q=None):
        q = q if q is not None else [s.getValue() for s in self.sensors]
        T = fk(q, TCP[g])
        B = self.base_T()
        R = mmul3(m3(B), m3(T))
        p = [B[i][3] + sum(B[i][k] * T[k][3] for k in range(3)) for i in range(3)]
        return p, R

    # ------------------------------------------------------------------ gripper
    def finger_forces(self, g):
        g = PHYS[g]
        out = []
        for side in ("a", "b"):
            mot, ts, _ = self.fingers[(g, side)]
            # clamping force = finger drive force feedback, only counted when the fingertip sensor is in contact
            out.append(abs(mot.getForceFeedback()) if ts.getValue() > 0.5 else 0.0)
        return out

    def set_fingers(self, g, pos):
        g = PHYS[g]
        for side in ("a", "b"):
            self.fingers[(g, side)][0].setPosition(pos)

    def attach(self, g, d):
        n = self.getFromDef(d)
        p, R = self.tcp_world(g)
        Rt = tr3(R)
        bp = n.getPosition()
        br = n.getOrientation()
        BR = [[br[0], br[1], br[2]], [br[3], br[4], br[5]], [br[6], br[7], br[8]]]
        rel_p = [sum(Rt[i][k] * (bp[k] - p[k]) for k in range(3)) for i in range(3)]
        self.held[PHYS[g]] = (n, rel_p, mmul3(Rt, BR), d, g)
        # while carried, the part must not collide with the arm (kinematically attached = immovable obstacle):
        # shrink its collision shapes, keep the fingers where they clamped
        k = d.split("_")[1]
        self.saved_bo[d] = []
        for pre in ("PBA_", "PBO_"):
            c = self.getFromDef(pre + k)
            if c:
                f = c.getField("radius")
                self.saved_bo[d].append((f, f.getSFFloat()))
                f.setSFFloat(0.0005)
        for side in ("a", "b"):
            mot, _, ps = self.fingers[(PHYS[g], side)]
            mot.setPosition(ps.getValue())

    def carry(self):
        for g in (1, 2):
            h = self.held.get(g)
            if not h:
                continue
            n, rp, rr, _, gt = h
            p, R = self.tcp_world(gt)
            wp = [p[i] + sum(R[i][k] * rp[k] for k in range(3)) for i in range(3)]
            n.getField("translation").setSFVec3f(wp)
            n.getField("rotation").setSFRotation(axis_angle(mmul3(R, rr)))

    # ------------------------------------------------------------------ step execution
    def start_step(self, st):
        t = st["t"]
        q0 = list(self.q_cmd)
        st["_t"] = 0.0
        if t == "rail":
            self.rail_tx.send(json.dumps(dict(cmd="goto", q=st["q"])))
            self.rail_wait = True
            st["_T"] = 0.0
            self.cur = st
            return
        if t in ("joint", "home", "jq"):
            q1 = (list(Q_HOME) if t == "home" else list(st["q"]) if t == "jq" else
                  self.solve(self.target(st), st["g"], q0, st.get("seed")))
            if q1 is None:
                self.send(evt="error", msg="IK failed (joint) %s" % st["p"])
                q1 = q0
            st["_q0"], st["_q1"] = q0, q1
            st["_T"] = max(0.5, max(abs(a - b) for a, b in zip(q0, q1)) / V_JOINT,
                           max(1.875 * abs(a - b) / v for a, b, v in zip(q0, q1, V_PEAK)))
            if t == "home" and max(abs(a - b) for a, b in zip(q0, q1)) < 2e-3:
                st["_T"] = 0.0                       # already folded: nothing to wait for
        elif t in ("lin", "force"):
            p0, R0 = self.tcp_world(st["g"], q0)
            if t == "lin":
                Tb_goal = pose(st["p"], st["a"], st["x"])
                p1, R1 = [Tb_goal[i][3] for i in range(3)], m3(Tb_goal)
            else:
                d = st["dir"]
                p1 = [p0[i] + d[i] * st["max"] for i in range(3)]
                R1 = R0
            Rrel = mmul3(R1, tr3(R0))
            aa = axis_angle(Rrel)
            st["_p0"], st["_p1"], st["_R0"], st["_aa"] = p0, p1, R0, aa
            dist = math.dist(p0, p1)
            if t == "lin":
                st["_T"] = max(0.3, 1.875 * dist / st.get("v", 0.4), abs(aa[3]) / 1.2)
                st["_T"] = max(st["_T"], self.lin_joint_time(st))
            else:
                st["_T"] = dist / st.get("v", 0.02)
                st["_s"] = 0.0
        elif t == "grip":
            self.set_fingers(st["g"], FINGER_CLOSED)
            st["_T"] = 1.2
        elif t == "open":
            if self.held[PHYS[st["g"]]]:
                n, _, _, d, _ = self.held[PHYS[st["g"]]]
                self.held[PHYS[st["g"]]] = None
                for f, r in self.saved_bo.pop(d, []):
                    f.setSFFloat(r)
                p, R = n.getPosition(), n.getOrientation()
                self.send(evt="released", g=st["g"], part=d, p=p, R=R)
            self.set_fingers(st["g"], 0.0)
            st["_T"] = 0.0 if st.get("async") else 0.5   # "async": the fingers open while the arm moves on
        elif t == "req":
            self.send(evt="req", what=st["what"], lathe=st.get("lathe"))
            self.wait_ack = True
            st["_T"] = 0.0
        elif t == "evt":
            self.send(evt=st["name"], **{k: v for k, v in st.items() if k not in ("t", "name") and not k.startswith("_")})
            st["_T"] = 0.0
        self.cur = st

    def lin_joint_time(self, st, n=24):
        """Minimum duration of a linear move so that no joint exceeds V_PEAK: the path is sampled ahead (n points,
        IK seeded from the previous point) and the largest joint travel per unit of path parameter is scaled by the
        quintic peak (1.875 / T)."""
        prev, worst = list(self.q_cmd), [0.0] * 6
        for k in range(1, n + 1):
            q = self.cart_q(st, k / n, seed=prev, quiet=True)
            if q is None:
                return 0.0
            worst = [max(w, abs(a - b) * n) for w, a, b in zip(worst, q, prev)]
            prev = q
        return max(1.875 * w / v for w, v in zip(worst, V_PEAK))

    def cart_q(self, st, s, seed=None, quiet=False):
        seed = self.q_cmd if seed is None else seed
        p = [a + (b - a) * s for a, b in zip(st["_p0"], st["_p1"])]
        aa = st["_aa"]
        R = mmul3(rot_from_aa(aa[:3], aa[3] * s), st["_R0"])
        Tw = [R[0] + [p[0]], R[1] + [p[1]], R[2] + [p[2]], [0, 0, 0, 1]]
        Tb = self.world_to_base(Tw)
        q = ik(Tb, seed, TCP[st["g"]], iters=15)
        if q is not None:
            q = wrap_near(q, seed)
            if max(abs(a - b) for a, b in zip(q, seed)) > 0.3:     # branch jump: not a linear move
                q = None
        if q is None:
            q = self.solve(Tb, st["g"], seed)
            if q is not None and max(abs(a - b) for a, b in zip(q, seed)) > 0.3:
                q = None
        if q is None:
            if quiet:
                return None
            if not st.get("_ikerr"):
                st["_ikerr"] = True
                self.send(evt="error", msg="IK failed on linear move (%s)" % st["t"])
            return self.q_cmd
        return q

    def step_job(self):
        st = self.cur
        t = st["t"]
        if t == "req":
            return not self.wait_ack
        if t == "evt":
            return True
        k = self.override
        st["_t"] += self.dt * k
        if t == "rail":
            return not self.rail_wait
        if t in ("joint", "home", "jq"):
            if st["_T"] <= 0.0:
                return True
            s = quintic(st["_t"] / st["_T"])
            self.q_cmd = [a + (b - a) * s for a, b in zip(st["_q0"], st["_q1"])]
            return st["_t"] >= st["_T"]
        if t == "lin":
            self.q_cmd = self.cart_q(st, quintic(st["_t"] / st["_T"]))
            return st["_t"] >= st["_T"]
        if t == "force":
            st["_s"] = min(st["max"], st["_s"] + st.get("v", 0.02) * self.dt * k)
            frac = st["_s"] / st["max"]
            self.q_cmd = self.cart_q(st, frac)
            pen = max(0.0, st["_s"] - st["contact"])
            fmag = K_CONTACT * pen
            self.ft = [-c * fmag for c in st["dir"]]
            if fmag >= st["F"]:
                self.send(evt="force_contact", F=round(fmag, 1), s=round(st["_s"], 4))
                self.ft = [0.0, 0.0, 0.0]
                return True
            if st["_s"] >= st["max"]:
                self.send(evt="error", msg="no contact detected by the F/T sensor")
                return True
            return False
        if t == "grip":
            if st["_t"] < st["_T"]:
                return False
            fa, fb = self.finger_forces(st["g"])
            if min(fa, fb) >= GRIP_MIN_F:
                self.attach(st["g"], st["part"])
                self.send(evt="gripped", g=st["g"], part=st["part"], Fa=round(fa), Fb=round(fb))
            else:
                self.set_fingers(st["g"], 0.0)          # re-open after a missed grip
                pa = self.fingers[(PHYS[st["g"]], "a")][2].getValue()
                pb = self.fingers[(PHYS[st["g"]], "b")][2].getValue()
                qm = [s_.getValue() for s_ in self.sensors]
                pf, _ = self.tcp_world(st["g"], qm)
                pc, _ = self.tcp_world(st["g"], self.q_cmd)
                tn = self.getFromDef("TCP%d" % PHYS[st["g"]])
                pn = tn.getPosition() if tn else [0, 0, 0]
                self.send(evt="error", msg="grip failed g%d (%.0f N / %.0f N, stroke %.1f / %.1f mm) | dq(mrad)=%s "
                          "| fk(meas)-node=%s mm | cmd-meas=%s mm" % (
                              st["g"], fa, fb, pa * 1000, pb * 1000,
                              [round(1000 * (a - b)) for a, b in zip(self.q_cmd, qm)],
                              [round(1000 * (a - b)) for a, b in zip(pf, pn)],
                              [round(1000 * (a - b)) for a, b in zip(pc, pf)]))
            return True
        if t == "open":
            return st["_t"] >= st["_T"]
        return True

    def poll(self):
        while self.rail_rx.getQueueLength() > 0:
            m = json.loads(self.rail_rx.getString())
            self.rail_rx.nextPacket()
            if m.get("evt") == "at":
                self.rail_wait = False
                self.rail_q = m["q"]
                self.send(evt="rail_at", q=m["q"], T=m.get("T"))
        while self.rx.getQueueLength() > 0:
            m = json.loads(self.rx.getString())
            self.rx.nextPacket()
            c = m.get("cmd")
            if c == "hold":
                self.hold = True
                self.rail_tx.send(json.dumps(dict(cmd="hold")))
            elif c == "release_hold":
                self.hold = False
                self.rail_tx.send(json.dumps(dict(cmd="release_hold")))
            elif c == "speed":
                self.override = max(0.05, min(1.0, float(m["value"])))
                self.rail_tx.send(json.dumps(dict(cmd="speed", value=self.override)))
            elif c == "ack":
                self.wait_ack = False
            elif c == "job" and self.job is None:
                self.job = m["id"]
                self.steps = list(m["steps"])
                self.cur = None

    def place_at_home(self):
        """Puts every arm joint at Q_HOME before the first physics step (supervisor API on the HingeJoint holding
        each motor), so the robot appears in its retreat pose from t = 0."""
        for m, q in zip(self.motors, Q_HOME):
            self.getFromDevice(m._tag).getParentNode().setJointPosition(q)   # getFromDevice takes the device tag
            m.setPosition(q)

    def run(self):
        self.place_at_home()
        self.step(self.dt_ms)
        self.q_cmd = [s.getValue() for s in self.sensors]
        self.steps = [{"t": "_home"}]
        ready = False
        # start-up: already at Q_HOME (place_at_home); a short settle move absorbs any residual offset
        home_path = start_path()
        home_t, home_q0 = 0.0, list(self.q_cmd)
        T_home = max(1.0, max(abs(a - b) for a, b in zip(home_q0, home_path[0])) / 0.8)
        self.set_fingers(1, 0.0)
        self.set_fingers(2, 0.0)
        while self.step(self.dt_ms) != -1:
            self.poll()
            if not ready:
                home_t += self.dt
                s = quintic(home_t / T_home)
                self.q_cmd = [a + (b - a) * s for a, b in zip(home_q0, home_path[0])]
                if home_t >= T_home and len(home_path) > 1:
                    home_q0 = home_path.pop(0)
                    home_t = 0.0
                    T_home = max(1.0, max(abs(a - b) for a, b in zip(home_q0, home_path[0])) / 0.8)
                elif home_t >= T_home:
                    ready = True
                    self.steps = []
                    self.send(evt="ready")
            elif not self.hold and self.job is not None:
                if self.cur is None and self.steps:
                    st0 = self.steps.pop(0)
                    self.start_step(st0)
                    if TRACE:
                        print("[%6.1f s] TRACE %s g%s T=%.2f" % (self.getTime(), st0["t"], st0.get("g", "-"), st0.get("_T", 0.0)),
                              flush=True)
                if self.cur is not None and self.step_job():
                    self.cur = None
                    if not self.steps:
                        self.send(evt="job_done", id=self.job)
                        self.job = None
            for m, q in zip(self.motors, self.q_cmd):
                m.setPosition(q)
            self.carry()


if __name__ == "__main__":
    import sys
    import traceback
    try:
        Tending().run()
    except Exception:
        traceback.print_exc()
        with open("crash.log", "w") as fh:
            traceback.print_exc(file=fh)
        sys.stdout.flush()
        raise
