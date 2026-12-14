"""Plain asserts, no pytest: python3 tests/test_armlab.py"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from armlab import bench, dynamics, ik, robot as rb, timing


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


def test_time_scaling_respects_every_limit():
    q0 = np.array([0.0, 0.3, -0.4, 0.0, 0.5, 0.0])
    q1 = np.array([1.2, -0.5, 0.9, 0.6, -0.3, 1.1])
    r = timing.move(q0, q1, samples=201)
    assert r["within_limits"], r["peak_speed"]
    peak = np.array(r["peak_speed"])
    assert np.all(peak <= timing.VMAX + 1e-9), peak
    assert r["duration_s"] > 0.0
    # the trajectory must start and end exactly on the two poses
    assert np.allclose(r["q"][0], q0, atol=1e-12)
    assert np.allclose(r["q"][-1], q1, atol=1e-9)


def test_time_scaling_matches_the_analytic_trapezoid():
    # one joint moving, the others still: the duration must be the textbook profile
    q0 = np.zeros(6)
    q1 = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    v, a = 2.0, 12.0
    r = timing.move(q0, q1, vmax=np.full(6, v), amax=np.full(6, a))
    t_acc = v / a
    expected = 2 * t_acc + (1.0 - a * t_acc * t_acc) / v
    assert abs(r["duration_s"] - expected) < 1e-9, (r["duration_s"], expected)
    assert r["binding_joint"] == 0


def test_a_short_move_is_triangular():
    q0 = np.zeros(6)
    q1 = np.array([0.01, 0.0, 0.0, 0.0, 0.0, 0.0])
    r = timing.move(q0, q1)
    assert r["triangular"]
    assert r["peak_speed"][0] < timing.VMAX[0]


def test_no_move_takes_no_time():
    q = np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    r = timing.move(q, q)
    assert r["duration_s"] == 0.0
    assert r["within_limits"]


def test_gravity_torque_matches_the_hand_calculation():
    # arm stretched along +x: the shoulder holds every distal mass at its own distance
    q = np.zeros(6)
    tau = dynamics.gravity_torque(q)
    expected_shoulder = 9.81 * (0.80 * 0.15 + 0.40 * 0.43 + 0.20 * 0.56 + 0.10 * 0.56)
    expected_elbow = 9.81 * (0.40 * 0.13 + 0.20 * 0.26 + 0.10 * 0.26)
    assert abs(tau[1] - expected_shoulder) < 1e-9, (tau[1], expected_shoulder)
    assert abs(tau[2] - expected_elbow) < 1e-9, (tau[2], expected_elbow)
    # the base joint turns about the vertical, so gravity never loads it, and the tool hangs
    # along the wrist pitch axis so it does not load that either
    assert abs(tau[0]) < 1e-12 and abs(tau[4]) < 1e-12


def test_hanging_down_loads_the_shoulder_less_than_stretched_out():
    out = dynamics.gravity_torque(np.zeros(6))[1]
    down = dynamics.gravity_torque(np.array([0.0, -1.5707963, 0.0, 0.0, 0.0, 0.0]))[1]
    # not zero: with the arm hanging down the tool sticks out sideways by its 80 mm offset,
    # which is 0.1 kg * g * 0.08 m
    assert abs(abs(down) - 0.1 * 9.81 * 0.08) < 1e-6, down
    assert out > 4.0


def test_payload_raises_the_torque_and_lowers_the_holdable_set():
    q = np.zeros(6)
    light = dynamics.gravity_torque(q, payload_kg=0.0)[1]
    heavy = dynamics.gravity_torque(q, payload_kg=2.0)[1]
    assert heavy > light
    free = dynamics.reachable_and_holdable(n=200)
    loaded = dynamics.reachable_and_holdable(n=200, payload_kg=3.0)
    assert free["rate"] >= loaded["rate"]
    assert free["rate"] > 0.99


def main():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  %s" % t.__name__)
    print("%d tests passed" % len(tests))


if __name__ == "__main__":
    main()
