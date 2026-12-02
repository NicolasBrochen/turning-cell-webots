"""Generic demo for the Universal Robots CAD PROTOs (UR3eCad, UR7eCad, UR12eCad, UR16eCad, UR20Cad, UR30Cad, ...).

Uses only the common interface of these PROTOs (and of the Webots UR10e PROTO): motors "shoulder_pan_joint" ..
"wrist_3_joint" and position sensors "<motor>_sensor". Independent of the arm.
  1. from the UR "home" pose, moves each joint in turn by +angle and back,
  2. goes through a few poses (UR "home" upright, zero = stretched, folded, ...), then loops.
Speeds: each move is time-scaled so that no joint exceeds SPEED_RATIO x its motor maxVelocity.
controllerArgs (optional): "once" = stop after one cycle; "angle=<rad>" = amplitude of the single-joint moves.
"""
import sys

from controller import Robot

JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
          "wrist_3_joint"]
POSES = [
    ("home (upright)", [0.0, -1.5708, 0.0, -1.5708, 0.0, 0.0]),
    ("zero (stretched)", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    ("folded", [0.6, -1.2, 1.9, -2.2, -1.5, 0.8]),
    ("reach left", [1.5708, -0.8, 1.2, -1.97, -1.5708, 0.0]),
    ("tool down", [-0.8, -1.9, -1.6, -1.2, 1.5708, 0.4]),
    ("home (upright)", [0.0, -1.5708, 0.0, -1.5708, 0.0, 0.0]),
]
SPEED_RATIO = 0.35


def main():
    robot = Robot()
    dt = int(robot.getBasicTimeStep())
    once = "once" in sys.argv[1:]
    angle = 0.6
    for a in sys.argv[1:]:
        if a.startswith("angle="):
            angle = float(a.split("=", 1)[1])
    motors = [robot.getDevice(n) for n in JOINTS]
    sensors = [robot.getDevice(n + "_sensor") for n in JOINTS]
    for s in sensors:
        s.enable(dt)
    vmax = [m.getMaxVelocity() for m in motors]
    robot.step(dt)
    q = [s.getValue() for s in sensors]

    def move(target, label):
        nonlocal q
        # time-scaled synchronous move: all joints arrive together
        dur = max(abs(t - c) / (SPEED_RATIO * v) for t, c, v in zip(target, q, vmax))
        for m, t, c in zip(motors, target, q):
            m.setVelocity(max(1e-3, abs(t - c) / dur) if dur > 0 else 1e-3)
            m.setPosition(t)
        print("ur_cad_demo: %s -> %s" % (label, " ".join("%.3f" % t for t in target)), flush=True)
        steps = int(dur * 1000 / dt) + int(500 / dt)
        for _ in range(steps):
            if robot.step(dt) == -1:
                return False
        q = list(target)
        return True

    while True:
        for i, n in enumerate(JOINTS):
            for d in (angle, 0.0):
                t = [POSES[0][1][k] if k != i else POSES[0][1][i] + d for k in range(6)]
                if not move(t, "%s %+.2f" % (n, d)):
                    return
        for label, p in POSES:
            if not move(p, label):
                return
        if once:
            print("ur_cad_demo: done", flush=True)
            while robot.step(dt) != -1:
                pass
            return


if __name__ == "__main__":
    main()
