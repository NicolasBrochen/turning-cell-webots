"""Rollon CTU 7th axis of the mixed cell (controller of the RollonCTU node, supervisor for the energy chain).

Commands from the robot controller (mixed_robot, Receiver "rail_rx" channel 3), JSON:
  {"cmd": "goto", "q": q0}         trapezoidal move of the carriage to q0 (Rollon CTU data: 1.5 m/s, 3 m/s2); the
                                   reply {"evt": "at", "q": measured, "T": duration} is sent (Emitter "rail_tx",
                                   channel 4) once the carriage is within 0.5 mm of q0
  {"cmd": "hold"} / {"cmd": "release_hold"}   protective stop (the profile is frozen, then resumed)
  {"cmd": "speed", "value": k}     speed override (collaborative reduced speed): the time base of the profile is scaled
The energy chain is animated with controllers/ctu_demo/ctu_chain.py (CtuChain.update(q) every step).
"""
import json
import math
import os
import sys

from controller import Supervisor

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ctu_demo"))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "mixed_plc"))
from ctu_chain import CtuChain  # noqa: E402
import mixed_layout as ML  # noqa: E402


def trapezoid(d, v, a):
    """-> (duration, position(t)) of a trapezoidal move of signed length d (same profile as controllers/ctu_demo)."""
    s, d = (1.0 if d >= 0 else -1.0), abs(d)
    if d < 1e-9:
        return 0.0, lambda t: 0.0
    ta = v / a
    if a * ta * ta > d:
        ta = math.sqrt(d / a)
        v = a * ta
    tc = (d - a * ta * ta) / v
    T = 2 * ta + tc

    def pos(t):
        t = min(max(t, 0.0), T)
        if t < ta:
            x = 0.5 * a * t * t
        elif t < ta + tc:
            x = 0.5 * a * ta * ta + v * (t - ta)
        else:
            x = d - 0.5 * a * (T - t) ** 2
        return s * x
    return T, pos


def s_curve(d, v, a, jerk):
    """-> (duration, position(t)) of a jerk-limited move of signed length d: the trapezoidal position profile smoothed
    by a moving average of width tj = a / jerk. Same distance, peak speed <= v and peak acceleration <= a as the
    trapezoid, but the acceleration ramps up and down over tj (|jerk| <= jerk) instead of stepping; lasts tj longer."""
    s, d = (1.0 if d >= 0 else -1.0), abs(d)
    if d < 1e-9:
        return 0.0, lambda t: 0.0
    tj = a / jerk
    ta = v / a
    if a * ta * ta > d:
        ta = math.sqrt(d / a)
        v = a * ta
    tc = (d - a * ta * ta) / v
    Tt = 2 * ta + tc                                   # duration of the trapezoid
    t1, t2 = ta, ta + tc

    def big_f(t):                                      # integral of the trapezoidal position from 0 to t
        if t <= 0.0:
            return 0.0
        f1 = a * min(t, t1) ** 3 / 6.0
        if t <= t1:
            return f1
        u = min(t, t2) - t1
        f2 = f1 + 0.5 * a * ta * ta * u + 0.5 * v * u * u
        if t <= t2:
            return f2
        r = Tt - t2
        if t <= Tt:
            return f2 + d * (t - t2) - a / 6.0 * (r ** 3 - (Tt - t) ** 3)
        return f2 + d * (Tt - t2) - a / 6.0 * r ** 3 + d * (t - Tt)

    T = Tt + tj

    def pos(t):
        t = min(max(t, 0.0), T)
        return s * (big_f(t) - big_f(t - tj)) / tj
    return T, pos


def main():
    robot = Supervisor()
    dt_ms = int(robot.getBasicTimeStep())
    dt = dt_ms / 1000.0
    motor, sensor = robot.getDevice("rail motor"), robot.getDevice("rail sensor")
    sensor.enable(dt_ms)
    tx, rx = robot.getDevice("rail_tx"), robot.getDevice("rail_rx")
    rx.enable(dt_ms)
    chain = CtuChain(robot.getSelf())
    motor.setVelocity(motor.getMaxVelocity())
    robot.step(dt_ms)
    q = sensor.getValue()
    motor.setPosition(q)
    chain.update(q)
    move = None                       # (q0, T, f, t, target)
    hold, k = False, 1.0
    while robot.step(dt_ms) != -1:
        while rx.getQueueLength() > 0:
            m = json.loads(rx.getString())
            rx.nextPacket()
            c = m.get("cmd")
            if c == "goto":
                target = max(ML.RAIL_LIMITS[0], min(ML.RAIL_LIMITS[1], float(m["q"])))
                q0 = sensor.getValue()
                T, fn = s_curve(target - q0, ML.RAIL_VMAX, ML.RAIL_AMAX, ML.RAIL_JMAX)
                move = [q0, T, fn, 0.0, target]
                print("[%6.1f s] RAIL %.3f -> %.3f m (%.2f s)" % (robot.getTime(), q0, target, T), flush=True)
            elif c == "hold":
                hold = True
            elif c == "release_hold":
                hold = False
            elif c == "speed":
                k = max(0.05, min(1.0, float(m["value"])))
        qm = sensor.getValue()
        if move is not None:
            if not hold:
                move[3] += dt * k
            q0, T, fn, t, target = move
            motor.setPosition(q0 + fn(t))
            if t >= T and abs(qm - target) < 5e-4:
                tx.send(json.dumps(dict(evt="at", q=round(qm, 4), T=round(T, 3))))
                move = None
        chain.update(qm)


if __name__ == "__main__":
    main()
