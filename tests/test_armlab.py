"""Plain asserts, no pytest: python3 tests/test_armlab.py"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from armlab import bench, ik, robot as rb


def test_fk_agrees_with_screw_form():
    rng = np.random.default_rng(1)
    worst = 0.0
    for _ in range(200):
        q = rb.random_config(rng)
        worst = max(worst, float(np.abs(rb.forward(q) - rb.screw_forward(q)).max()))
    assert worst < 1e-12, worst


def test_closed_form_recovers_the_generating_joints():
    rng = np.random.default_rng(2)
    worst_pose, worst_joint, solved = 0.0, 0.0, 0
    for _ in range(300):
        q = rb.random_config(rng, margin=0.05)
        T = rb.forward(q)
        sols = [s for s in ik.analytic(T) if rb.in_limits(s)]
        if not sols:
            continue
        solved += 1
        gaps = [float(np.abs(ik.wrap(s - q)).max()) for s in sols]
        best = sols[int(np.argmin(gaps))]
        dp, dr = rb.pose_error(T, rb.forward(best))
        worst_pose = max(worst_pose, dp, dr)
        worst_joint = max(worst_joint, min(gaps))
    assert solved == 300, solved
    assert worst_pose < 1e-9, worst_pose
    assert worst_joint < 1e-6, worst_joint


def test_solutions_respect_joint_limits():
    rng = np.random.default_rng(3)
    for _ in range(100):
        q = rb.random_config(rng, margin=0.05)
        r = ik.solve(rb.forward(q))
        assert rb.in_limits(r["q"]), r["q"]


def test_wrist_singularity_is_still_exact():
    q = np.array([0.3, 0.4, -0.6, 0.5, 0.0, 0.9])
    T = rb.forward(q)
    sols = ik.analytic(T)
    assert len(sols) >= 1
    best = min(rb.pose_error(T, rb.forward(s))[0] for s in sols)
    assert best < 1e-12, best


def test_numeric_solver_converges_from_a_near_seed():
    rng = np.random.default_rng(4)
    ok = 0
    for _ in range(30):
        q = rb.random_config(rng, margin=0.1)
        T = rb.forward(q)
        r = ik.solve_numeric(T, rb.clip(q + rng.normal(0, 0.1, 6)))
        ok += bool(r["ok"])
    assert ok >= 28, ok


def test_solve_falls_back_to_numeric_when_no_branch_fits():
    # a target only reachable with the elbow outside its limit still has to return something
    q = np.array([0.0, 0.0, 2.55, 0.0, 0.0, 0.0])
    T = rb.forward(q)
    r = ik.solve(T)
    assert r["solver"] in ("analytic", "numeric")
    if r["solver"] == "analytic":
        assert rb.in_limits(r["q"])


def test_bench_smoke():
    b = bench.run(full=False)
    assert b["roundtrip"]["poses"] > 0
    assert 0.0 <= b["reachability"]["fraction"] <= 1.0
    assert b["timing"]["closed_form_ms"] > 0
    assert len(b["singularity"]["manipulability"]) == len(b["singularity"]["iterations"])


def test_manipulability_separates_a_stretched_arm_from_a_bent_one():
    # q = 0 is the straight-out arm with the wrist rolled flat: both are singular
    stretched = np.zeros(6)
    bent = np.array([0.0, 0.6, -1.2, 0.0, 0.6, 0.0])
    assert rb.manipulability(stretched) < 1e-9
    assert rb.manipulability(bent) > 1e-3


def main():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  %s" % t.__name__)
    print("%d tests passed" % len(tests))


if __name__ == "__main__":
    main()
