"""Grades my_kinematics.py against the reference solution in ulna_kinematics.py.

    python3 check_my_kinematics.py              # grade your fk() and ik()
    python3 check_my_kinematics.py --reference  # grade the reference itself (should pass everything)
"""
import argparse
import math
import random

import numpy as np

import ulna_kinematics as ref

TOL_MM, TOL_DEG = 0.1, 0.1


def ref_grip(q):
    return ref.fk(q)[-1]


def random_pose(rng, front=True):
    while True:
        q = [rng.uniform(lo, hi) for lo, hi in ref.LIMITS.values()]
        q[4] = 0.0
        p = ref_grip(q)
        r_plane = p[0] * math.cos(math.radians(q[0])) + p[1] * math.sin(math.radians(q[0]))
        if (r_plane > 1) == front:
            return q, p


def pitch_of(q):
    return q[1] + q[2] + q[3]


def section(title):
    print(f"\n== {title}")


def grade_fk(mod):
    section("fk(): forward kinematics")
    rng = random.Random(1)
    fixed = [(0, 0, 0, 0, 0), (0, 90, 0, 0, 0), (90, 90, 0, 0, 0), (0, 45, 45, 0, 0), (-30, 20, 60, -40, 10)]
    poses = fixed + [random_pose(rng, front=rng.random() < 0.7)[0] for _ in range(200)]
    for q in poses:
        try:
            got = np.array(mod.fk(q), dtype=float).reshape(-1)[-3:]
        except NotImplementedError:
            print("   not written yet"); return False
        want = ref_grip(q)
        if np.linalg.norm(got - want) > TOL_MM:
            print(f"   FAIL at q = {[round(a, 1) for a in q]}\n        you: {np.round(got, 2)}  expected: {np.round(want, 2)}")
            return False
    print(f"   pass ({len(poses)} poses)")
    return True


def check_solution(mod, q, target, pitch):
    if q is None:
        return "returned None for a reachable target"
    if len(q) != 5:
        return f"returned {len(q)} angles, expected 5"
    for a, (lo, hi), n in zip(q, ref.LIMITS.values(), ref.LIMITS):
        if not lo - 1e-6 <= a <= hi + 1e-6:
            return f"{n} = {a:.1f} deg is outside its limits {lo}..{hi}"
    p = ref_grip(q)
    if np.linalg.norm(p - target) > TOL_MM:
        return f"angles reach {np.round(p, 2)} instead of {np.round(target, 2)}"
    r_plane = p[0] * math.cos(math.radians(q[0])) + p[1] * math.sin(math.radians(q[0]))
    want_pitch = pitch if r_plane >= 0 else -pitch
    if abs(pitch_of(q) - want_pitch) > TOL_DEG and abs(abs(pitch_of(q)) - abs(pitch)) > TOL_DEG:
        return f"tool pitch is {pitch_of(q):.1f} deg, asked for {pitch:.1f}"
    return None


def grade_ik(mod, front):
    section("ik(): targets " + ("in front of the base" if front else "behind the base (extra credit)"))
    rng = random.Random(2 if front else 3)
    n_ok = 0
    for i in range(200):
        q0, p = random_pose(rng, front=front)
        pitch = pitch_of(q0) if front else -pitch_of(q0)
        try:
            q = mod.ik(*p, pitch)
        except NotImplementedError:
            print("   not written yet"); return False
        err = check_solution(mod, q, p, pitch)
        if err:
            print(f"   FAIL on target {np.round(p, 1)} with pitch {pitch:.1f}: {err}")
            print(f"        one valid answer: {[round(a, 1) for a in q0]}")
            return False
        n_ok += 1
    print(f"   pass ({n_ok} targets)")
    return True


def grade_unreachable(mod):
    section("ik(): unreachable targets must return None")
    cases = [((600, 0, 100), 90, "too far away"), ((150, 0, 150), 90, "too close: the elbow would need more than 85 deg"),
             ((0, 0, 600), 0, "too high"), ((200, 0, -300), 180, "below the table, out of reach")]
    ok = True
    for (x, y, z), pitch, why in cases:
        try:
            q = mod.ik(x, y, z, pitch)
        except NotImplementedError:
            print("   not written yet"); return False
        if q is not None:
            print(f"   FAIL ({x}, {y}, {z}) pitch {pitch}: {why}, but got {[round(a, 1) for a in q]}"); ok = False
    if ok:
        print(f"   pass ({len(cases)} cases)")
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--reference", action="store_true", help="grade ulna_kinematics.py instead of my_kinematics.py")
    a = ap.parse_args()
    if a.reference:
        mod = type("Reference", (), {"fk": staticmethod(ref_grip), "ik": staticmethod(ref.ik)})
        print("grading the REFERENCE solution")
    else:
        import my_kinematics as mod
    results = {"fk": grade_fk(mod), "ik front": grade_ik(mod, True), "ik unreachable": grade_unreachable(mod),
               "ik behind (extra)": grade_ik(mod, False)}
    print("\n== summary")
    for k, v in results.items():
        print(f"   {'PASS' if v else '----'}  {k}")
    if all(v for k, v in results.items() if "extra" not in k):
        print("\nYour kinematics are ready: run  python3 ulna_servo_test.py --mine --dry-run --demo")


if __name__ == "__main__":
    main()
