"""Demo of the Rollon CTU 7th axis (protos/RollonCTU.proto) carrying a UR arm.

Two roles, chosen by controllerArgs:
  (none)  controller of the RollonCTU (supervisor TRUE): back and forth over the whole stroke with trapezoidal
          profiles (Rollon CTU data: 1.5 m/s, 3 m/s2), 2 s dwell at each end, and animation of the energy chain
          (ctu_chain.CtuChain). Optional "speed=<m/s>" (<= 1.5), "accel=<m/s2>" (<= 3), "cycles=<n>" (0 = forever).
  "arm"   controller of the UR arm in robotSlot (UR12eCad / UR16eCad / UR10e: same motor names): small slow moves
          around a compact pose, so that the arm visibly rides on the carriage.
"""
import math
import sys

from controller import Supervisor, Robot

ARGS = sys.argv[1:]


def arg(name, default):
    for a in ARGS:
        if a.startswith(name + "="):
            return float(a.split("=", 1)[1])
    return default


def trapezoid(d, v, a):
    """-> (duration, position(t) for t in [0, duration]) of a trapezoidal move of length |d| (sign of d)."""
    s, d = (1.0 if d >= 0 else -1.0), abs(d)
    if d < 1e-9:
        return 0.0, lambda t: 0.0
    ta = v / a
    if a * ta * ta > d:                     # triangular profile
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
            r = T - t
            x = d - 0.5 * a * r * r
        return s * x
    return T, pos


def rail():
    from ctu_chain import CtuChain
    robot = Supervisor()
    dt = int(robot.getBasicTimeStep())
    motor, sensor = robot.getDevice("rail motor"), robot.getDevice("rail sensor")
    sensor.enable(dt)
    chain = CtuChain(robot.getSelf())
    vmax, amax = min(1.5, arg("speed", 1.5)), min(3.0, arg("accel", 3.0))
    cycles = int(arg("cycles", 0))
    lo, hi = motor.getMinPosition(), motor.getMaxPosition()
    motor.setVelocity(motor.getMaxVelocity())
    robot.step(dt)
    q = sensor.getValue()
    chain.update(q)
    targets = [lo, hi]
    n = 0
    while True:
        for target in targets:
            T, f = trapezoid(target - q, vmax, amax)
            q0, t = q, 0.0
            print("ctu_demo: carriage %.3f -> %.3f m in %.2f s (v %.2f m/s, a %.2f m/s2)" % (q0, target, T, vmax, amax),
                  flush=True)
            while t < T + 1e-9:
                t += dt / 1000.0
                motor.setPosition(q0 + f(t))
                if robot.step(dt) == -1:
                    return
                chain.update(sensor.getValue())
            for _ in range(int(2000 / dt)):                     # dwell 2 s
                if robot.step(dt) == -1:
                    return
                chain.update(sensor.getValue())
            q = sensor.getValue()
            print("ctu_demo: carriage at %.4f m (target %.4f)" % (q, target), flush=True)
        n += 1
        if cycles and n >= cycles:
            break
    while robot.step(dt) != -1:
        chain.update(sensor.getValue())


def arm():
    robot = Robot()
    dt = int(robot.getBasicTimeStep())
    names = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
             "wrist_3_joint"]
    motors = [robot.getDevice(n) for n in names]
    base = [0.0, -1.9, 2.1, -1.8, -1.5708, 0.0]         # compact pose, tool down above the carriage
    amp = [0.5, 0.15, 0.2, 0.2, 0.0, 0.8]
    for m, b in zip(motors, base):
        m.setVelocity(0.8)
        m.setPosition(b)
    t = 0.0
    while robot.step(dt) != -1:
        t += dt / 1000.0
        w = 2 * math.pi / 8.0                           # one slow oscillation every 8 s
        for k, (m, b, a) in enumerate(zip(motors, base, amp)):
            m.setPosition(b + a * math.sin(w * t + k * 0.7) * min(1.0, t / 3.0))


if __name__ == "__main__":
    arm() if "arm" in ARGS else rail()
