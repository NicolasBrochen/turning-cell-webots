#!/usr/bin/env python3
"""Search of the rail stops, approach frames and joint seeds of the mixed cell robot programs (offline, no Webots).

For each station (ST-20 exchange, VF-1 exchange, crates), a grid of layout parameters (rail stop, angle of the idle
gripper, retreat point) x the IK branches of the first joint target is evaluated with the replay and the clearance
computation of tools/check_mixed_collisions.py (same IK / interpolation code as the robot controller), the arm
starting from its first joint target. Score: smallest clearance (capped at CAP), then the joint travel of J1 + J2 + J3.
Then a folded transport posture is searched (random sampling: compact, clear of the cell all along the rail with a
part in each gripper, close to the station postures) and the whole cycle is checked.

    uv run --no-project --with numpy tools/optimize_mixed_motion.py [L|V|C|T ...]      (default: all)
Prints BEST: values to copy into controllers/mixed_plc/mixed_layout.py.
"""
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_mixed_collisions as CC  # noqa: E402

ML, UR, PLC = CC.ML, CC.UR, CC.PLC
CAP = 0.04
random.seed(3)
RAND_SEEDS = [[random.uniform(-math.pi, math.pi), random.uniform(-math.pi, 0), random.uniform(-2.8, 2.8),
               random.uniform(-math.pi, math.pi), random.uniform(-math.pi, math.pi), random.uniform(-math.pi, math.pi)]
              for _ in range(48)]


def wrapped(q):
    return [(a + math.pi) % (2 * math.pi) - math.pi for a in q]


def branches(rb, st):
    """Distinct IK solutions of joint step st (random seeds), wrapped to ]-pi, pi]."""
    Tb = rb.target(st)
    sols = []
    for s in RAND_SEEDS:
        q = CC.UR.ik(Tb, s, CC.TCP[st["g"]])
        if q is None:
            continue
        q = wrapped(q)
        if all(max(abs(a - b) for a, b in zip(q, o)) > 0.25 for o in sols):
            sols.append(q)
    return sols


def eval_steps(steps, held0, served, ignore=(), q0=None, start=None):
    """Replay steps from `start` (joint configuration) at rail position q0: (min clearance, IK errors, J1-3 travel)."""
    rb = CC.Replay()
    rb.q0 = q0
    rb.q_cmd = list(start)
    held = set(held0)
    worst = CAP
    travel = 0.0
    for st in steps:
        if st["t"] == "grip":
            held.add(st["g"])
        elif st["t"] == "open":
            held -= {1, 3} if st["g"] in (1, 3) else {2}
        prev = list(rb.q_cmd)
        for qq0, q in CC.samples(rb, dict(st)):
            for d, a, b in CC.check(qq0, q, held, set(ignore), served):
                worst = min(worst, d)
            travel += sum(abs(x - y) for x, y in zip(q[:3], prev[:3]))
            prev = list(q)
            if worst < -0.05:
                return worst, ["early"], travel
    return worst, rb.errors, travel


def station_steps(kind, plc):
    if kind == "L":
        s = plc.lathe_steps(True, "P")
        return [st for st in s if st["t"] not in ("home", "rail")], {1}, "L", ()
    if kind == "V":
        s = plc.vf1_steps(True, "P")
        return [st for st in s if st["t"] not in ("home", "rail")], {2}, "V", ()
    s, ign = [], []
    for a, b in ((0, 11), (3, 8), (8, 3), (11, 0)):            # the four corner cells of each crate
        s += plc.crate_steps_place(3, "FINIES", a) + plc.crate_steps_pick(1, "BRUTS", b, "P")
        ign += [("FINIES", a), ("BRUTS", b)]
    return s, {3}, "", tuple(ign)


def search(kind, grid):
    """grid: list of dicts of layout attributes. Returns the best (score, params, seeds)."""
    best = None
    plc = CC.make_plc()
    for params in grid:
        for k, v in params.items():
            setattr(ML, k, v)
        ML.SEEDS = {k: None for k in ML.SEEDS}
        ML.CRATE_SEEDS = {k: None for k in ML.CRATE_SEEDS}
        steps, held0, served, ign = station_steps(kind, plc)
        q0 = ML.Q_LATHE if kind == "L" else ML.Q_VF1
        first = next(st for st in steps if st["t"] == "joint")
        rb = CC.Replay()
        rb.q0 = q0
        cands = []
        for b in branches(rb, first):
            d, err, tr = eval_steps(steps[:steps.index(first) + 1] + [], held0, served, ign, q0=q0, start=b)
            if d > -0.02 and not err:
                cands.append((d, b))
        cands.sort(key=lambda c: -c[0])
        for d0, b in cands[:4]:
            # seeds: the branch for the first gripper, wrist 3 + pi for the other one
            other = list(b)
            other[5] = other[5] + (math.pi if other[5] < 0 else -math.pi)
            if kind == "L":
                ML.SEEDS[("L", 2)], ML.SEEDS[("L", 1)] = other, b
            elif kind == "V":
                ML.SEEDS[("V", 3)], ML.SEEDS[("V", 2)] = other, b
            else:
                ML.CRATE_SEEDS[3], ML.CRATE_SEEDS[1] = b, other
            steps, held0, served, ign = station_steps(kind, plc)
            d, err, tr = eval_steps(steps, held0, served, ign, q0=q0, start=b)
            if err:
                continue
            score = (round(min(d, CAP), 3), -tr)
            if best is None or score > best[0]:
                best = (score, dict(params), dict(ML.SEEDS) if kind != "C" else dict(ML.CRATE_SEEDS))
                print("  %s %s clearance %.3f travel %.1f" % (kind, params, d, tr), flush=True)
    return best


def transport(n=3000):
    """Folded transport posture: clear (>= 50 mm) of the cell all along the rail between the two stops with a part in
    each gripper, compact (tool within 0.55 m of the base axis), then closest to the station postures (J1-J3 weighted
    1, wrists 0.3) and checked on the joint moves to / from them."""
    targets = [(ML.Q_LATHE, ML.SEEDS[("L", 1)], "L"), (ML.Q_VF1, ML.SEEDS[("V", 2)], "V"), (ML.Q_VF1, ML.CRATE_SEEDS[1], "")]
    qs = [ML.Q_VF1 + (ML.Q_LATHE - ML.Q_VF1) * k / 16 for k in range(17)]
    rng = random.Random(7)
    best = None
    tried = 0
    while tried < n:
        tried += 1
        q = [rng.uniform(-math.pi, math.pi), rng.uniform(-math.pi, 0), rng.uniform(-2.9, 2.9),
             rng.uniform(-math.pi, math.pi), rng.uniform(-math.pi, math.pi), rng.uniform(-math.pi, math.pi)]
        if best is not None and rng.random() < 0.6:                 # local refinement around the best
            q = [a + rng.gauss(0, 0.25) for a in best[1]]
        parts = CC.robot_parts(0.0, q, {1, 2})
        rad = max(math.hypot(p[0], p[1]) for _, sph, _ in parts for p, r in sph)
        top = max(p[2] + r for _, sph, _ in parts for p, r in sph)
        if rad > 0.55 or top > 1.45:
            continue
        cost = sum(sum((1.0 if j < 3 else 0.3) * abs(((a - b + math.pi) % (2 * math.pi)) - math.pi)
                       for j, (a, b) in enumerate(zip(q, t))) for _, t, _ in targets)
        if best is not None and cost >= best[0]:
            continue
        ok = True
        for q0 in qs:
            if any(d < 0.05 for d, a, b in CC.check(q0, q, {1, 2}, set(), "")):
                ok = False
                break
        if not ok:
            continue
        # joint moves transport <-> station postures (wrapped to the nearest equivalent like the controller)
        for q0, t, sv in targets:
            tt = CC.UR.wrap_near(t, q)
            d, err, _ = eval_steps([dict(t="jq", q=tt), dict(t="jq", q=q)], {1, 2}, sv, q0=q0, start=q)
            if d < 0.02:
                ok = False
                break
        if ok:
            best = (cost, q)
            print("  T cost %.2f radius %.2f top %.2f %s" % (cost, rad, top, fmt(q)), flush=True)
    return best


def fmt(q):
    return "[%s]" % ", ".join("%.3f" % v for v in q) if q else "None"


def main():
    kinds = sys.argv[1:] or ["L", "V", "C"]
    out = {}
    if "L" in kinds:
        grid = [dict(Q_LATHE=q, LATHE_M_ANGLE=math.radians(a), LATHE_OUT=(dx, dz))
                for q in (1.55, 1.70, 1.85, 2.0) for a in (120, 150, 180) for dx in (0.36, 0.46) for dz in (0.10, 0.25)]
        out["L"] = search("L", grid)
    if "V" in kinds:
        grid = [dict(Q_VF1=q, VF1_M_ANGLE=math.radians(a), VF1_OUT=(dy, dz))
                for q in (-1.40, -1.25) for a in (75, 90, 105) for dy in (0.42, 0.52) for dz in (0.05, 0.20)]
        out["V"] = search("V", grid)
    if "C" in kinds:
        grid = [dict(CRATE_M_ANGLE=math.radians(a)) for a in range(-180, 180, 30)]
        out["C"] = search("C", grid)
    if "T" in kinds:
        out["T"] = transport()
    print("\nBEST:")
    for k, b in out.items():
        if b is None:
            print(k, "no solution")
            continue
        if k == "T":
            print("Q_TRANSPORT =", fmt(b[1]))
            continue
        print(k, "score", b[0], b[1])
        for sk, sv in b[2].items():
            print("   ", sk, fmt(sv))


if __name__ == "__main__":
    main()
