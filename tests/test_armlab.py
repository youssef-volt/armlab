"""Plain asserts, no pytest: python3 tests/test_armlab.py"""
import math, re, time
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from armlab import cable, pathsweep, bench, collision, control, dynamics, ik, path, robot as rb, thermal, timing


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


def test_inertia_matrix_is_symmetric_and_positive_definite():
    rng = np.random.default_rng(3)
    for _ in range(20):
        q = rb.random_config(rng, margin=0.05)
        M = dynamics.inertia_matrix(q)
        assert np.allclose(M, M.T), q
        assert np.linalg.eigvalsh(M).min() > 0.0, (q, np.linalg.eigvalsh(M).min())


def test_kinetic_energy_matches_a_numeric_derivative():
    # with the link inertias switched off the mass matrix is point masses only, so the kinetic
    # energy must equal 0.5 m |dp/dt|^2 summed over the centres of mass, differenced directly.
    rng = np.random.default_rng(4)
    q = rb.random_config(rng, margin=0.05)
    qd = rng.normal(size=6) * 0.4
    h = 1e-6
    qp, qm = q + h * qd, q - h * qd
    pts_p, pts_m = dynamics.com_points(qp), dynamics.com_points(qm)
    masses = dynamics.MASSES[1:]
    numeric = 0.5 * sum(m * float(np.sum(((pp - pm) / (2 * h)) ** 2))
                        for m, pp, pm in zip(masses, pts_p[1:], pts_m[1:]))
    analytic = 0.5 * float(qd @ dynamics.inertia_matrix(q, with_link_inertia=False) @ qd)
    assert abs(analytic - numeric) < 1e-6 * max(1.0, numeric), (analytic, numeric)


def test_static_case_is_the_holding_torque():
    # holding still, the actuator supplies minus the force gravity applies, which is dP/dq
    rng = np.random.default_rng(5)
    for _ in range(5):
        q = rb.random_config(rng, margin=0.05)
        tau = dynamics.inverse_dynamics(q, np.zeros(6), np.zeros(6))
        assert np.allclose(tau, -dynamics.gravity_torque(q), atol=1e-12)
        assert np.allclose(np.abs(tau), np.abs(dynamics.gravity_torque(q)), atol=1e-12)


def test_free_fall_conserves_energy_and_converges():
    # no torque applied: qdd = M^-1 (-C qd + gravity force). If the mass matrix, the velocity
    # term and the gravity term were inconsistent, the total energy would drift and would not
    # shrink when the step shrinks. Both are checked: small drift, and halving dt halves it.
    q0 = np.array([0.0, -0.6, 0.9, 0.0, 0.0, 0.0])

    def drift(dt, duration=0.3):
        q, qd = q0.copy(), np.zeros(6)
        e0 = dynamics.kinetic_energy(q, qd) + dynamics.potential_energy(q)
        worst = 0.0
        for _ in range(int(duration / dt)):
            M = dynamics.inertia_matrix(q)
            qdd = np.linalg.solve(M, -dynamics.coriolis(q, qd)
                                  + dynamics.gravity_torque(q))
            qd = qd + qdd * dt
            q = q + qd * dt
            worst = max(worst, abs(dynamics.kinetic_energy(q, qd)
                                   + dynamics.potential_energy(q) - e0))
        return e0, worst

    e0, coarse = drift(2e-3)
    _, fine = drift(1e-3)
    assert coarse < 0.02 * abs(e0), (coarse, e0)
    assert fine < 0.65 * coarse, (coarse, fine)


def test_a_line_inside_the_workspace_is_followed_exactly():
    r = path.follow(path.line([0.30, 0.0, 0.45], [0.20, 0.25, 0.45], n=61), feed_mps=0.1)
    assert r["unreachable"] == [], r["unreachable"]
    assert r["max_pos_err_m"] < 1e-9, r["max_pos_err_m"]
    assert r["continuous"] and r["within_speed_limits"], r


def test_the_branch_stays_put_along_a_circle():
    r = path.follow(path.circle([0.28, 0.0, 0.40], 0.08, n=81), feed_mps=0.05)
    assert r["closes"], "a closed loop must return to its starting joints"
    assert r["max_joint_step_rad"] < 0.1, r["max_joint_step_rad"]
    assert r["max_pos_err_m"] < 1e-9, r["max_pos_err_m"]


def test_a_faster_feed_breaks_the_joint_speed_limit():
    slow = path.follow(path.line([0.30, 0.0, 0.45], [0.20, 0.25, 0.45], n=61), feed_mps=0.1)
    fast = path.follow(path.line([0.30, 0.0, 0.45], [0.20, 0.25, 0.45], n=61), feed_mps=1.0)
    assert slow["within_speed_limits"] is True, slow["worst_ratio"]
    assert fast["within_speed_limits"] is False, fast["worst_ratio"]
    # ten times the feed is ten times the joint speed, so the ratio scales
    assert abs(fast["worst_ratio"] / slow["worst_ratio"] - 10.0) < 0.5, (
        fast["worst_ratio"], slow["worst_ratio"])


def test_a_path_outside_the_workspace_is_reported_not_hidden():
    r = path.follow(path.line([0.30, 0.0, 0.45], [0.62, 0.0, 0.45], n=61), feed_mps=0.1)
    assert len(r["unreachable"]) > 0, "the far end of this line is out of reach"
    assert r["max_pos_err_m"] > 1e-3, r["max_pos_err_m"]
    assert len(r["q"]) == r["points"]


def test_segment_distance_matches_known_cases():
    # parallel, one metre apart
    assert abs(collision.segment_distance([0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0]) - 1.0) < 1e-12
    # crossing at right angles
    assert collision.segment_distance([-1, 0, 0], [1, 0, 0], [0, -1, 0], [0, 1, 0]) < 1e-12
    # end to end, offset along the axis
    assert abs(collision.segment_distance([0, 0, 0], [1, 0, 0], [1, 0, 0], [2, 0, 0])) < 1e-12
    # skew segments: closest approach is at x = 0.5 on the first, so sqrt(0.5^2 + 2^2)
    assert abs(collision.segment_distance([0, 0, 0], [1, 0, 0], [0.5, 1, 2], [0.5, 2, 2])
               - math.sqrt(5.0)) < 1e-12


def test_adjacent_links_are_not_reported_as_collisions():
    keys = collision.clearances(np.zeros(6))
    assert "link1-link2" not in keys and "link2-link3" not in keys
    assert "link1-link3" in keys and "link4-floor" in keys


def test_the_home_pose_clears_the_floor_and_itself():
    name, gap = collision.worst(np.zeros(6))
    assert gap > 0.05, (name, gap)
    assert collision.free(np.zeros(6), margin=0.05)


def test_a_folded_arm_hits_itself():
    # a pose from the random sweep where the wrist comes back into the upper arm
    q = np.array([2.643, 2.199, -2.475, 2.248, 1.877, 2.827])
    assert rb.in_limits(q)
    c = collision.clearances(q)
    assert c["link1-link3"] < 0.0, c["link1-link3"]
    assert not collision.free(q)


def test_reaching_below_the_table_is_a_floor_collision():
    # the pose with the lowest floor clearance in the random sweep
    q = np.array([-2.294, 1.618, -0.084, -2.878, -1.73, 2.75])
    assert rb.in_limits(q)
    c = collision.clearances(q)
    floor = min(v for k, v in c.items() if k.endswith("floor"))
    assert floor < 0.0, floor
    assert collision.worst(q)[1] <= floor


def test_a_bigger_capsule_leaves_less_room():
    thin = collision.sweep(n=300, seed=3, radii=collision.RADII * 0.5)
    fat = collision.sweep(n=300, seed=3, radii=collision.RADII * 1.5)
    assert 0.0 < fat["rate"] < thin["rate"] < 1.0, (fat["rate"], thin["rate"])


def _all_tests():
    """Every check in this file, in the one order main() and the slices agree on."""
    return [v for k, v in sorted(globals().items()) if k.startswith("test_")]



def test_the_tool_compliance_is_the_closed_form_and_the_rigid_row_is_the_control():
    """The tool's tip error and mode come from m g L^2 / K and sqrt(K / (m L^2)), and a rigid tool
    leaves the joint's numbers alone - which is the control the sweep is read against."""
    import math
    rows = bench.tool_compliance_rows()
    for r in rows:
        tip = r["mass_kg"] * bench.GRAVITY_M_S2 * r["length_m"] ** 2 / r["stiffness_nm_per_rad"]
        assert abs(r["tool_error_um"] - 1.0e6 * tip) < 1e-9 * max(1.0, r["tool_error_um"]), r
        w = math.sqrt(r["stiffness_nm_per_rad"] / (r["mass_kg"] * r["length_m"] ** 2))
        assert abs(r["tool_hz"] - w / (2.0 * math.pi)) < 1e-9, r
    rigid = [r for r in rows if r["stiffness_nm_per_rad"] == max(x["stiffness_nm_per_rad"] for x in rows)]
    assert all(r["tool_error_um"] < 1.0 for r in rigid), rigid
    assert all(r["against_joint"] > 1.0 for r in rows), "the tool must never exceed the joint's own error"
    assert all(r["tool_error_um"] > 0.0 for r in rows)


def test_the_tool_is_negligible_as_an_error_and_not_as_a_mode():
    """The section's claim in one check: the worst tip error is far under the joint's 3.76 mm, while
    the softest mode is above the joint's and below the link's own bending."""
    rows = bench.tool_compliance_rows()
    joint = [r for r in bench.joint_compliance_case(stiffnesses=(1000.0,))][0]
    link_hz = min(r["bending_hz"] for r in bench.link_bending_rows())
    worst = max(rows, key=lambda r: r["tool_error_mm"])
    soft = min(rows, key=lambda r: r["tool_hz"])
    assert worst["tool_error_mm"] < 0.25 * joint["tool_error_mm"], (worst["tool_error_mm"], joint["tool_error_mm"])
    assert joint["natural_hz"] < soft["tool_hz"] < link_hz, (soft["tool_hz"], joint["natural_hz"], link_hz)
    assert abs(soft["tool_hz"] / joint["natural_hz"] - soft["tool_hz"] / soft["joint_hz"]) < 1e-9


def test_the_readme_quotes_the_tool_compliance_block():
    import os
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    text = open(os.path.join(root, "README.md")).read()
    for line in bench.tool_compliance_markdown(bench.tool_compliance_rows()).splitlines():
        assert line in text, line

def main(argv=None):
    """Run every check, or one slice of them.

    The suite is long - longer than one command window on the machine this was written on - so it
    can be run in slices: ``--part 2/6`` runs the second sixth of the checks, taken from the same
    sorted list every run, so the slices partition the suite and running all of them runs each check
    exactly once. ``n`` is yours to choose and any n works, so pick it to fit the window you have;
    the checks are not equal in cost, so a slice is not a fixed number of seconds. A check that
    fails stops its slice and names itself, as it always did.
    """
    argv = sys.argv[1:] if argv is None else argv
    tests = _all_tests()
    if "--part" in argv:
        k, n = (int(x) for x in argv[argv.index("--part") + 1].split("/"))
        if not 1 <= k <= n:
            raise SystemExit("--part takes k/n with 1 <= k <= n")
        tests = tests[k - 1::n]
    for t in tests:
        t()
        print("ok  %s" % t.__name__)
    print("%d tests passed" % len(tests))


def test_the_rotor_behind_the_spring_cannot_move_the_antiresonance():
    """The compliance section's number is the joint's, and nothing on the far side of it enters."""
    rows = bench.two_inertia_rows()
    first = rows[0]["antiresonance_hz"]
    assert all(abs(r["antiresonance_hz"] - first) < 1e-12 for r in rows), rows[:2]
    # and the resonance is the antiresonance times sqrt(1 + Jl/Jm), which is the whole of the split
    for r in rows:
        assert abs(r["resonance_hz"] / r["antiresonance_hz"]
                   - math.sqrt(1.0 + r["link_kgm2"] / r["motor_kgm2"])) < 1e-12, r
        assert r["resonance_hz"] > r["antiresonance_hz"], r


def test_the_rigid_node_model_is_below_the_antiresonance_and_so_is_the_wrong_sign():
    """Putting the reflected rotor on the link's own node slows the joint; behind the spring it does not."""
    rows = bench.two_inertia_rows()
    for r in rows:
        assert r["rigid_hz"] < r["antiresonance_hz"], r
    geared = [r for r in rows if r["ratio"] == 50.0 and abs(r["rotor_kgm2"] - 1e-4) < 1e-15][0]
    assert 1.2 < geared["motor_over_link"] < 1.4, geared["motor_over_link"]


def test_the_readme_quotes_the_two_inertia_table():
    text = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                             "README.md")).read()
    for line in bench.two_inertia_markdown(bench.two_inertia_rows()).splitlines():
        if line.startswith("|"):
            assert line in text, line


def test_the_arm_s_modes_with_the_inertia_matrix_diagonal_are_the_per_joint_numbers():
    """The control: the diagonal assembly is the per-joint model, so it has to return its numbers."""
    import numpy as np
    rows = bench.arm_mode_rows()
    assert len(rows) == 6, rows                       # six joints, six flexible modes
    q0 = np.asarray(bench.SENSITIVITY_MOVE[0], dtype=float)
    link = dynamics.inertia_matrix(q0)
    motor = 50.0 * 50.0 * 1e-4
    jl = np.diag(link)
    # joint 1's motor is bolted to the pedestal, so its mode is the antiresonance; the other five
    # stators ride on the arm and each pair gives the resonance sqrt(K (1/Jm + 1/Jl))
    want = sorted([math.sqrt(1000.0 / jl[0]) / (2.0 * math.pi)]
                  + [math.sqrt(1000.0 * (1.0 / motor + 1.0 / j)) / (2.0 * math.pi)
                     for j in jl[1:]])
    got = sorted(r["diagonal_hz"] for r in rows)
    assert all(abs(a - b) < 1e-9 for a, b in zip(got, want)), (got, want)
    # the lowest two are the pair the two-inertia section prints, at its own pose
    two = bench.two_inertia_rows()
    geared = [r for r in two if r["ratio"] == 50.0 and abs(r["rotor_kgm2"] - 1e-4) < 1e-15][0]
    assert abs(got[0] - geared["antiresonance_hz"]) < 0.05, (got[0], geared["antiresonance_hz"])
    assert abs(got[1] - geared["resonance_hz"]) < 0.05, (got[1], geared["resonance_hz"])


def test_the_coupling_moves_the_third_mode_and_leaves_the_first_two_alone():
    rows = bench.arm_mode_rows()
    by_mode = {r["mode"]: r for r in rows}
    assert abs(by_mode[1]["shift_pct"]) < 0.1, by_mode[1]
    assert -10.0 < by_mode[2]["shift_pct"] < 0.0, by_mode[2]
    assert by_mode[3]["shift_pct"] > 50.0, by_mode[3]
    assert all(r["arm_hz"] > 0.0 for r in rows)


def test_the_readme_quotes_the_arm_mode_table():
    text = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                             "README.md")).read()
    for line in bench.arm_mode_markdown(bench.arm_mode_rows()).splitlines():
        if line.startswith("|"):
            assert line in text, line


def test_the_arm_with_no_tool_is_the_arm_s_own_modes():
    """The control: a tool of zero inertia has to leave the six frequencies exactly where they were."""
    import numpy as np
    q0 = np.asarray(bench.SENSITIVITY_MOVE[0], dtype=float)
    link = dynamics.inertia_matrix(q0)
    base = bench._flexible_joint_modes(link, 0.25, 1000.0)
    none = bench._flexible_joint_modes(link, 0.25, 1000.0, tool_kgm2=0.0,
                                       tool_stiffness_nm_per_rad=1.0e6)
    assert len(base) == 6 and len(none) == 6, (len(base), len(none))
    assert all(abs(a - b) < 1e-12 for a, b in zip(base, none)), (base, none)
    rows = bench.tool_mode_rows()
    assert all(abs(r["first_hz"] - base[0]) < 1e-12 and abs(r["third_hz"] - base[2]) < 1e-12
               for r in rows), rows


def test_the_tool_on_the_arm_is_always_below_the_tool_on_its_own():
    rows = bench.tool_mode_rows()
    assert len(rows) == len(bench.TOOL_INERTIAS_KGM2) * len(bench.TOOL_STIFFNESS), rows
    for r in rows:
        assert r["tool_hz"] < r["alone_hz"], r
        assert r["pulled_pct"] < 0.0, r
        assert r["alone_hz"] > 0.0 and r["tool_hz"] > 0.0, r


def test_a_stiff_mount_stops_buying_anything_because_the_flange_limits_it():
    rows = bench.tool_mode_rows()
    heaviest = max(r["tool_kgm2"] for r in rows)
    stiff = sorted([r for r in rows if r["tool_kgm2"] == heaviest],
                   key=lambda r: r["mount_nm_per_rad"])
    assert len(stiff) >= 2, stiff
    assert abs(stiff[-1]["tool_hz"] / stiff[-2]["tool_hz"] - 1.0) < 0.01, stiff[-2:]
    light = [r for r in rows if r["tool_kgm2"] == min(x["tool_kgm2"] for x in rows)
             and r["mount_nm_per_rad"] == stiff[-1]["mount_nm_per_rad"]][0]
    ratio = light["tool_hz"] / stiff[-1]["tool_hz"]
    assert 3.6 < ratio < 4.2, (ratio, light, stiff[-1])


def test_the_readme_quotes_the_tool_mode_table():
    text = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                             "README.md")).read()
    for line in bench.tool_mode_markdown(bench.tool_mode_rows()).splitlines():
        if line.startswith("|"):
            assert line in text, line


def test_a_link_is_a_tube_and_its_second_moment_is_pi_over_four_ro_fourth_minus_ri_fourth():
    got = bench.link_second_moment_m4(0.045, 0.002)
    want = math.pi / 4.0 * (0.045 ** 4 - 0.043 ** 4)
    assert abs(got - want) < 1e-18, (got, want)


def test_a_thicker_wall_is_a_stiffer_link_and_a_longer_one_a_softer_link():
    plain = bench.link_bending_rows()
    thick = bench.link_bending_rows(wall_m=0.004)
    # the same four links with a heavier wall: more second moment, and the mode follows it up
    assert all(t["moment_m4"] > p["moment_m4"] for p, t in zip(plain, thick))
    assert all(t["bending_hz"] > p["bending_hz"] for p, t in zip(plain, thick))
    # and doubling one link's length, with the same tip mass on it, more than halves its mode
    short = bench.link_bending_rows(tubes=(("upper arm", 0.30, 0.045),))[0]
    long_ = bench.link_bending_rows(tubes=(("upper arm", 0.60, 0.045),))[0]
    assert long_["bending_hz"] < 0.5 * short["bending_hz"], (short["bending_hz"], long_["bending_hz"])


def test_a_belt_is_a_spring_in_series_and_the_softer_one_carries_the_deflection():
    """The Limits' belt and coupling, swept rather than assumed."""
    rows = bench.belt_rows()
    stiff = bench.belt_rows(eas=(1e12,), radii=(0.025,))[0]
    assert abs(stiff["resonance_hz"] / stiff["joint_only_hz"] - 1.0) < 1e-6, stiff
    assert bench.belt_stiffness_nm_per_rad(1e5, 0.25, 0.0) == 0.0
    assert all(0.2 < r["belt_share"] < 0.999 for r in rows), [r["belt_share"] for r in rows]
    assert all(r["resonance_hz"] < r["joint_only_hz"] for r in rows)
    assert rows[0]["belt_nm_per_rad"] < rows[-1]["belt_nm_per_rad"]
    assert abs(bench.belt_stiffness_nm_per_rad(1e5, 0.25, 0.025) - 250.0) < 1e-9


def test_a_belt_span_is_a_string_and_its_mode_is_far_above_the_joints():
    """The Limits' belt span mode, which is the half the stiffness section does not have."""
    rows = bench.belt_span_rows()
    # the control: the formula is sqrt(T/mu)/(2L), so tension and mass enter as a ratio and the
    # frequency is exact at a known point
    # a round point of the formula: sqrt(0.4 / 0.1) / (2 * 0.5) = 2 Hz exactly
    assert abs(bench.belt_span_hz(0.4, 0.1, 0.5) - 2.0) < 1e-12
    # halving the tension is 1/sqrt(2) of the frequency, not half of it
    a = bench.belt_span_hz(480.0, 0.1, 0.125)
    b = bench.belt_span_hz(240.0, 0.1, 0.125)
    assert abs(b / a - 2.0 ** -0.5) < 1e-12
    # every row is above the joint's own mode, and the slack end is the one that gets close
    assert all(r["over_joint"] > 3.0 for r in rows), [round(r["over_joint"], 1) for r in rows]
    lo = min(rows, key=lambda r: r["span_hz"])
    hi = max(rows, key=lambda r: r["span_hz"])
    assert lo["span_hz"] < 60.0 and hi["span_hz"] > 350.0, (lo["span_hz"], hi["span_hz"])


def test_the_belt_span_table_is_the_one_in_the_README():
    import os
    md = bench.belt_span_markdown(bench.belt_span_rows())
    readme = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                               "README.md")).read()
    assert md in readme


def test_the_belt_table_is_the_one_in_the_README():
    import os
    md = bench.belt_markdown(bench.belt_rows())
    readme = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                               "README.md")).read()
    assert all(line in readme for line in md.splitlines() if line.startswith("|")), \
        "the belt table has drifted from the README"


def test_the_joint_is_the_spring_and_the_link_is_not():
    """The Limits' last omission, bounded: the softest link is far above the joint's own 11.4 Hz."""
    rows = bench.link_bending_rows()
    softest = min(rows, key=lambda r: r["bending_hz"])
    assert softest["link"] == "upper arm", softest
    assert softest["bending_hz"] > 300.0
    # and its static droop is under a hundredth of a millimetre, against the compliance's millimetres
    assert sum(r["droop_m"] for r in rows) < 1e-5, [r["droop_m"] for r in rows]


def test_the_readme_quotes_the_link_bending_table():
    text = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                             "README.md")).read()
    for line in bench.link_bending_markdown(bench.link_bending_rows()).splitlines():
        if line.startswith("|"):
            assert line in text, line


def test_the_generator_runs_from_the_last_line_of_its_file():
    """The guard used to sit above the encoder and two-inertia sections, so main() could not see them."""
    path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                        "armlab", "bench.py")
    lines = [l for l in open(path).read().splitlines() if l.strip()]
    assert lines[-1] == "    main()", lines[-1]
    assert lines[-2] == "if __name__ == '__main__':", lines[-2]


def test_the_slices_partition_the_suite():
    """--part k/n has to be a partition for any n, which is what makes it usable in a short window."""
    names = [t.__name__ for t in _all_tests()]
    for n in (2, 3, 6, 7, 24):
        got = []
        for k in range(1, n + 1):
            got.extend(t.__name__ for t in _all_tests()[k - 1::n])
        assert sorted(got) == sorted(names), n
        assert len(got) == len(names), n


def test_the_readme_states_how_many_checks_this_file_defines():
    """A count nobody checks is a count that goes stale, so the badge and the line are both checked."""
    here = os.path.abspath(__file__)
    counted = len(re.findall(r"^def test_", open(here).read(), re.M))
    text = open(os.path.join(os.path.dirname(os.path.dirname(here)), "README.md")).read()
    badge = re.search(r"tests-(\d+)%20passing", text)
    line = re.search(r"python3 tests/test_armlab\.py\s+# (\d+) tests", text)
    assert badge is not None and line is not None, "the README no longer states a count"
    assert int(badge.group(1)) == counted, "badge says %s, this file defines %d" % (badge.group(1), counted)
    assert int(line.group(1)) == counted, "README says %s, this file defines %d" % (line.group(1), counted)


def test_reach_map_records_which_cells_are_clear():
    r = bench.reachability(nx=25, nz=21)
    reach = np.array(r["reachable"])
    free = np.array(r["free"])
    assert reach.shape == free.shape == (21, 25)
    # free is a subset of reachable: a cell cannot be clear if no IK branch exists for it
    assert float(np.max(free - reach)) <= 0.0, float(np.max(free - reach))
    assert r["free_cells"] <= r["reachable_cells"]
    assert abs(r["fraction"] - reach.mean()) < 1e-4   # the stored fraction is rounded to 4 places
    assert abs(r["fraction_free"] - free.mean()) < 1e-4
    # every cell reported as blocked is reachable and not free
    for cell in r["blocked"]:
        i = int(np.argmin(np.abs(np.array(r["x"]) - cell["x"])))
        j = int(np.argmin(np.abs(np.array(r["z"]) - cell["z"])))
        assert reach[j, i] > 0.5 and free[j, i] < 0.5, cell
    assert len(r["blocked"]) == r["blocked_cells"]


def test_a_margin_takes_more_of_the_slice_than_no_margin():
    tight = bench.reachability(nx=25, nz=21, margin=0.0)
    loose = bench.reachability(nx=25, nz=21, margin=0.05)
    assert loose["free_cells"] < tight["free_cells"], (tight["free_cells"], loose["free_cells"])
    assert loose["reachable_cells"] == tight["reachable_cells"]   # the kinematics do not change


def test_the_bench_report_carries_the_blocked_share():
    b = bench.run(full=False)
    md = bench.to_markdown(b)
    assert "reachable slice" in md
    assert "blocked by the floor or itself" in md


def test_levenberg_marquardt_solves_an_easy_pose():
    # a small offset from home: reachable, well inside the limits, so both numeric solvers find it
    q_true = np.array([0.15, 0.55, -1.05, 0.0, 0.55, 0.0])
    assert rb.in_limits(q_true), q_true
    r = ik.solve_lm(rb.forward(q_true), np.zeros(6))
    assert r["ok"] and r["reason"] == "converged", r
    assert r["pos_err"] < 1e-6 and r["rot_err"] < 1e-6, (r["pos_err"], r["rot_err"])
    assert r["iterations"] > 0


def test_levenberg_marquardt_stays_inside_the_joint_limits():
    # a target well outside the workspace: it must fail honestly and return a clipped configuration
    T = np.eye(4)
    T[:3, 3] = [2.0, 0.0, 2.0]
    r = ik.solve_lm(T, np.zeros(6))
    assert not r["ok"], r
    assert rb.in_limits(r["q"]), r["q"]
    assert r["reason"] in ("at a joint limit", "stalled before tolerance"), r["reason"]


def test_the_two_numeric_solvers_land_within_a_few_poses_of_each_other():
    # neither damping strategy dominates from a zero seed, which is the point of reporting both:
    # the failure is the seed, not the step rule. Same sample, same start, two solvers.
    rng = np.random.default_rng(2)
    dls_ok = lm_ok = 0
    for _ in range(120):
        q = rb.random_config(rng, margin=0.05)
        T = rb.forward(q)
        dls_ok += 1 if ik.solve_numeric(T, np.zeros(6))["ok"] else 0
        lm_ok += 1 if ik.solve_lm(T, np.zeros(6))["ok"] else 0
    assert abs(lm_ok - dls_ok) <= 10, (dls_ok, lm_ok)
    assert dls_ok > 30, dls_ok      # the sample is not trivially easy


def test_a_clear_path_reports_its_clearance():
    pts = path.circle((0.35, 0.0, 0.30), 0.08, n=41)
    r = path.follow(pts, feed_mps=0.05)
    assert r["min_clearance_m"] > 0.0, r["min_clearance_m"]
    assert r["collision_free"] is True and r["blocked"] == []
    assert len(r["clearances_m"]) == r["points"] == 41
    assert r["min_clearance_pair"] is not None


def test_a_reachable_path_through_the_floor_is_reported_as_blocked():
    # every point solves and every joint is inside its limit, and the arm is through the floor
    pts = path.line((0.08, 0.0, -0.34), (0.08, 0.0, -0.20), n=41)
    r = path.follow(pts, feed_mps=0.1, margin=0.02)
    assert r["unreachable"] == [], r["unreachable"]
    assert r["min_clearance_m"] < 0.0, r["min_clearance_m"]
    assert r["collision_free"] is False and len(r["blocked"]) > 10
    assert "floor" in (r["min_clearance_pair"] or ""), r["min_clearance_pair"]
    md = path.to_markdown("Line", r)
    assert "tightest clearance" in md and "clear of the world | no" in md


def test_the_margin_only_changes_the_verdict_not_the_geometry():
    pts = path.circle((0.10, 0.0, -0.20), 0.05, n=41)
    loose = path.follow(pts, feed_mps=0.1, margin=0.0)
    tight = path.follow(pts, feed_mps=0.1, margin=0.20)
    assert loose["min_clearance_m"] == tight["min_clearance_m"], (
        loose["min_clearance_m"], tight["min_clearance_m"])
    assert loose["collision_free"] is True and tight["collision_free"] is False
    assert len(tight["blocked"]) > 0


def test_the_sweep_counts_every_cell_once():
    r = pathsweep.sweep(nx=9, nz=7)
    assert r["cells"] == 63
    assert sum(r["counts"].values()) == 63
    assert set(r["counts"]) == set(pathsweep.REASONS) | {"ok"}
    assert abs(r["fraction_ok"] - r["counts"]["ok"] / 63.0) < 1e-4
    md = pathsweep.to_markdown(r)
    assert "executed end to end" in md


def test_a_stroke_through_the_floor_is_a_collision_not_a_reach_failure():
    """Low and close in, the joints can hold it and the forearm is in the table."""
    r = pathsweep.sweep(nx=3, nz=3, x_range=(0.10, 0.12), z_range=(-0.30, -0.28), stroke_m=0.05)
    assert r["counts"]["collision"] > 0, r["counts"]
    assert r["counts"]["unreachable"] == 0, r["counts"]


def test_a_stroke_inside_the_workspace_runs():
    r = pathsweep.sweep(nx=3, nz=3, x_range=(0.24, 0.26), z_range=(0.20, 0.22), stroke_m=0.05)
    assert r["counts"]["ok"] == 9, r["counts"]


def test_the_numeric_fallback_off_gives_the_same_verdict_and_is_faster():
    T = np.eye(4)
    T[:3, :3] = rb.forward(np.zeros(6))[:3, :3]
    T[:3, 3] = [0.95, 0.0, 0.10]          # outside the reach of this arm
    fast = ik.solve(T, numeric_fallback=False)
    slow = ik.solve(T)
    assert not fast["ok"] and not slow["ok"], (fast, slow)
    assert fast["solver"] == "analytic"
    assert fast["q"].shape == (6,)
    assert rb.in_limits(fast["q"]), fast["q"]
    t0 = time.time()
    for _ in range(50):
        ik.solve(T, numeric_fallback=False)
    quick = time.time() - t0
    t0 = time.time()
    for _ in range(50):
        ik.solve(T)
    assert quick < 0.5 * (time.time() - t0), (quick, time.time() - t0)


def test_a_wrist_singular_pose_keeps_the_joint_it_was_holding():
    """At q5 = 0 only q4 + q6 is fixed, and the split used to be a = 0 whatever the arm held."""
    import numpy as np
    from armlab import ik, robot as rb
    q0 = np.array([0.4, 0.6, -0.9, 0.7, 0.0, 0.5])
    T = rb.forward(q0)
    kept = ik.solve(T, seed=q0, prefer=q0)
    assert np.abs(ik.wrap(kept["q"] - q0)).max() < 1e-9, kept["q"]
    assert kept["pos_err"] < 1e-12 and kept["rot_err"] < 1e-12
    # a seed far from the answer still lands on the a = 0 parameterisation, 0.7 rad away here:
    # both are exact solutions of the same pose, which is the whole point
    plain = ik.solve(T, seed=np.zeros(6))
    assert abs(ik.wrap(plain["q"][3] - q0[3])) > 0.5, plain["q"]
    assert plain["pos_err"] < 1e-12


def test_the_singular_split_follows_the_preference_and_not_the_seed():
    """A different preferred q4 must give a different, still exact, split of the same pose."""
    import numpy as np
    from armlab import ik, robot as rb
    q0 = np.array([0.4, 0.6, -0.9, 0.7, 0.0, 0.5])
    T = rb.forward(q0)
    a = ik.solve(T, seed=q0, prefer=np.array([0.4, 0.6, -0.9, 0.2, 0.0, 1.0]))
    b = ik.solve(T, seed=q0, prefer=np.array([0.4, 0.6, -0.9, -0.9, 0.0, 2.1]))
    assert abs(ik.wrap(a["q"][3] - 0.2)) < 1e-9, a["q"]
    assert abs(ik.wrap(b["q"][3] + 0.9)) < 1e-9, b["q"]
    assert abs(a["q"][3] - b["q"][3]) > 1.0
    for r in (a, b):
        assert r["pos_err"] < 1e-12 and r["rot_err"] < 1e-12


def test_the_singular_branch_is_still_a_real_solution_of_the_pose():
    """The fix must not change what pose is solved, only which of the equivalent joints describe it."""
    import numpy as np
    from armlab import ik, robot as rb
    for q4 in (0.0, 0.4, -1.2, 2.5):
        q0 = np.array([0.4, 0.6, -0.9, q4, 0.0, 1.2 - q4])
        T = rb.forward(q0)
        r = ik.solve(T, seed=q0, prefer=q0)
        T_back = rb.forward(r["q"])
        assert np.abs(T_back[:3, 3] - T[:3, 3]).max() < 1e-12, (q4, r["q"])
        assert np.abs(T_back[:3, :3] - T[:3, :3]).max() < 1e-12, (q4, r["q"])


def test_only_the_speed_count_moves_with_the_feed():
    """Reach, clearance and branch continuity are geometry: raising the feed cannot change them."""
    rep = pathsweep.feed_sweep(feeds=(0.10, 0.30, 0.60), nx=9, nz=7)
    rows = rep["rows"]
    for key in ("unreachable", "collision", "branch"):
        assert len({r[key] for r in rows}) == 1, (key, [r[key] for r in rows])
    speeds = [r["speed"] for r in rows]
    assert speeds == sorted(speeds), speeds
    assert speeds[-1] > speeds[0], speeds
    assert rows[0]["ok"] >= rows[-1]["ok"]
    md = pathsweep.feed_sweep_markdown(rep)
    assert "lost to speed" in md and "properties of the geometry" in md


def test_the_feed_sweep_names_a_feed_it_can_vouch_for():
    rep = pathsweep.feed_sweep(feeds=(0.10, 0.25, 0.45, 0.60), nx=9, nz=7)
    safe = rep["safe_feed_mps"]
    assert safe is not None, rep["rows"]
    at_safe = next(r for r in rep["rows"] if r["feed_mps"] == safe)
    assert at_safe["lost_to_speed_pct"] < 5.0, at_safe
    for r in rep["rows"]:
        if r["feed_mps"] > safe:
            assert r["lost_to_speed_pct"] >= 5.0 or r["lost_to_speed_pct"] == 0.0, r


def test_a_path_can_hold_the_tool_down_instead_of_inheriting_the_seed():
    """The reach map is drawn with the tool pointing down; a path should be askable in that frame."""
    import numpy as np
    from armlab import path, robot as rb
    pts = path.circle([0.28, 0.0, 0.40], 0.08, n=41)
    seed = np.zeros(6)
    a = path.follow(pts, seed=seed, margin=0.01)
    b = path.follow(pts, seed=seed, margin=0.01, orientation="down")
    assert a["orientation"] == "seed" and b["orientation"] == "down"
    # the seed orientation at zeros is not the down orientation, so the answers must differ
    assert abs(a["min_clearance_m"] - b["min_clearance_m"]) > 1e-3, (
        a["min_clearance_m"], b["min_clearance_m"])
    for r in (a, b):
        assert r["unreachable"] == [], r["unreachable"]
        assert r["max_pos_err_m"] < 1e-9, r["max_pos_err_m"]
    # every point of the down path really is a down-pointing pose
    for q in b["q"][:5]:
        R = rb.forward(np.array(q))[:3, :3]
        assert np.abs(R - path.DOWN).max() < 1e-9, R


def test_a_bad_orientation_is_rejected_rather_than_ignored():
    import numpy as np
    from armlab import path
    pts = path.line([0.30, 0.0, 0.10], [0.30, 0.0, 0.20], n=5)
    for bad in ("sideways", np.eye(2)):
        try:
            path.follow(pts, orientation=bad)
        except ValueError:
            continue
        raise AssertionError("accepted %r as an orientation" % (bad,))


def test_a_polyline_counts_each_corner_once_and_reports_per_segment():
    """A lift, a traverse and a lower: the useful answer is which of them fails."""
    import numpy as np
    from armlab import path
    wps = [[0.30, 0.0, 0.10], [0.30, 0.0, 0.30], [0.10, 0.0, 0.30]]
    pts, edges = path.polyline(wps, per_segment=11)
    assert len(pts) == 21, len(pts)
    assert edges == [(0, 10), (11, 20)], edges
    assert not np.allclose(pts[10], pts[11]), "the corner must not be repeated"
    assert np.allclose(pts[10], wps[1])
    r = path.follow(pts, margin=0.01, orientation="down")
    rows = path.by_segment(r, edges)
    assert [row["segment"] for row in rows] == [1, 2]
    assert sum(row["points"] for row in rows) == len(pts)
    assert all(row["min_clearance_m"] is not None for row in rows)
    md = path.segments_markdown(rows)
    assert "segment" in md and ("run end to end" in md or "segments fail" in md)


def test_a_polyline_needs_two_waypoints():
    from armlab import path
    try:
        path.polyline([[0.3, 0.0, 0.1]])
    except ValueError:
        return
    raise AssertionError("a single waypoint was accepted as a polyline")


def test_torque_time_scale_is_one_when_the_move_already_fits():
    from armlab import dynamics, timing
    q0 = [0.0, 0.3, -0.4, 0.0, 0.5, 0.0]
    q1 = [1.2, -0.5, 0.9, 0.6, -0.3, 1.1]
    r = dynamics.time_scale_for_torque(q0, q1)
    base = timing.move(q0, q1)
    assert r["fits"] and r["scale"] == 1.0, r
    assert abs(r["duration_s"] - base["duration_s"]) < 1e-9
    assert r["usage_at_speed_limited_time"] < 1.0


def test_slowing_the_move_fixes_a_small_torque_overload():
    from armlab import dynamics, timing
    q0 = [0.0, 0.3, -0.4, 0.0, 0.5, 0.0]
    q1 = [1.2, -0.5, 0.9, 0.6, -0.3, 1.1]
    r = dynamics.time_scale_for_torque(q0, q1, payload_kg=1.2)
    assert r["usage_at_speed_limited_time"] > 1.0, r
    assert r["fits"] and r["scale"] > 1.0, r
    assert r["duration_s"] > r["duration_speed_limited_s"] + 0.1, r
    # at that scale the move really does pass: re-time it and check the torques
    scaled = timing.move(q0, q1, vmax=timing.VMAX / r["scale"], amax=timing.AMAX / r["scale"] ** 2,
                         samples=101)
    _, use, _ = dynamics._peak_usage(np.asarray(scaled["t"]), np.asarray(scaled["q"]),
                                     1.2, np.asarray(dynamics.TORQUE_LIMITS))
    assert np.max(use) <= 1.0005, np.max(use)
    # and the slower it goes, the less torque it needs
    slower = timing.move(q0, q1, vmax=timing.VMAX / (2.0 * r["scale"]),
                         amax=timing.AMAX / (2.0 * r["scale"]) ** 2, samples=101)
    _, use2, _ = dynamics._peak_usage(np.asarray(slower["t"]), np.asarray(slower["q"]),
                                      1.2, np.asarray(dynamics.TORQUE_LIMITS))
    assert np.max(use2) < np.max(use), (np.max(use2), np.max(use))


def test_a_static_overload_is_not_a_timing_problem():
    from armlab import dynamics
    q0 = [0.0, 0.3, -0.4, 0.0, 0.5, 0.0]
    q1 = [1.2, -0.5, 0.9, 0.6, -0.3, 1.1]
    r = dynamics.time_scale_for_torque(q0, q1, payload_kg=1.4)
    assert r["usage_at_speed_limited_time"] > 1.0
    assert not r["fits"] and r["scale"] is None, r
    assert r["usage"] > 1.0, r["usage"]
    # the residual is gravity: at 12 times the time the worst sample is a pose the arm cannot
    # hold at all, so no time scale fixes it
    from armlab import timing
    slow = timing.move(q0, q1, vmax=timing.VMAX / 12.0, amax=timing.AMAX / 144.0, samples=101)
    ts, qs = np.asarray(slow["t"]), np.asarray(slow["q"])
    qd, qdd = np.gradient(qs, ts, axis=0), np.gradient(np.gradient(qs, ts, axis=0), ts, axis=0)
    worst = max(range(len(ts)),
                key=lambda i: np.max(np.abs(dynamics.inverse_dynamics(qs[i], qd[i], qdd[i],
                                                                      payload_kg=1.4))
                                     / dynamics.TORQUE_LIMITS))
    gravity = np.abs(dynamics.potential_gradient(qs[worst], None, 1.4))
    assert np.max(gravity / dynamics.TORQUE_LIMITS) > 1.0, np.max(gravity / dynamics.TORQUE_LIMITS)


def test_refinement_leaves_a_clear_path_alone():
    from armlab import path
    pts = path.line([0.30, 0.0, 0.10], [0.30, 0.0, 0.30], n=11)
    coarse = path.follow(pts, margin=0.01, orientation="down")
    fine = path.follow(pts, margin=0.01, orientation="down", refine_m=1.0)
    assert fine["points"] == coarse["points"], (fine["points"], coarse["points"])
    assert fine["samples_added"] == 0, fine["samples_added"]
    assert fine["unrefined_intervals"] == [], fine["unrefined_intervals"]
    assert abs(fine["min_clearance_m"] - coarse["min_clearance_m"]) < 1e-12


def test_refinement_tightens_the_clearance_it_reports():
    # five samples across the base: the coarse answer is an upper bound on the real clearance
    from armlab import path
    pts = path.line([-0.22, 0.02, 0.05], [0.22, 0.02, 0.05], n=5)
    coarse = path.follow(pts, margin=0.01, orientation="down")
    fine = path.follow(pts, margin=0.01, orientation="down", refine_m=1.0)
    assert fine["points"] > coarse["points"], (fine["points"], coarse["points"])
    assert fine["min_clearance_m"] <= coarse["min_clearance_m"] + 1e-12, (
        fine["min_clearance_m"], coarse["min_clearance_m"])
    assert fine["min_clearance_m"] > 0.01, fine["min_clearance_m"]
    # and nothing long enough to hide a collision is left
    assert fine["unrefined_intervals"] == [], fine["unrefined_intervals"]


def test_refinement_finds_more_of_a_blocked_region():
    # a path that passes through the base: three of five samples are inside the margin, and the
    # refined path says the whole crossing is
    from armlab import path
    pts = path.line([-0.2, 0.10, 0.10], [0.2, 0.10, 0.10], n=5)
    coarse = path.follow(pts, margin=0.01, orientation="down")
    fine = path.follow(pts, margin=0.01, orientation="down", refine_m=1.0)
    assert len(coarse["blocked"]) == 3, len(coarse["blocked"])
    assert len(fine["blocked"]) > 100, len(fine["blocked"])
    assert len(fine["blocked"]) / fine["points"] > 0.5, (len(fine["blocked"]), fine["points"])


def test_the_readme_payload_table_matches_the_committed_sweep():
    """The payload table is hand-written; check every cell against results/torque_scale.json."""
    import json
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with open(os.path.join(root, "results", "torque_scale.json")) as fh:
        rep = json.load(fh)
    by = {r["payload_kg"]: r for r in rep["rows"]}
    text = open(os.path.join(root, "README.md")).read()
    block = text[text.index("| payload | torque at 0.767 s | what it takes |"):]
    rows = [l for l in block.split("\n\n")[0].splitlines() if l.startswith("|")][2:]
    assert len(rows) == 6, rows
    bad = []
    for line in rows:
        cells = [c.strip() for c in line.strip("|").split("|")]
        payload = 0.0 if cells[0] == "none" else float(cells[0].split()[0])
        r = by[payload]
        if abs(float(cells[1].split("%")[0]) - 100.0 * r["usage_at_timed"]) > 0.6:
            bad.append((payload, "torque", cells[1], r["usage_at_timed"]))
        if r["fits_as_timed"]:
            want = "fits as timed"
        elif r["scale"] is None:
            want = "does not fit at any speed"
        else:
            want = "%.2fx the time, %.2f s" % (r["scale"], r["duration_s"])
        if cells[2] != want:
            bad.append((payload, "takes", cells[2], want))
    assert not bad, bad


def test_the_readme_encoder_table_matches_the_bench():
    """The encoder table is hand-written; check every cell against results/bench.json."""
    import json
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with open(os.path.join(root, "results", "bench.json")) as fh:
        rep = json.load(fh)
    rows_src = rep["encoder"]
    text = open(os.path.join(root, "README.md")).read()
    block = text[text.index("| encoder counts per rev | joint step | median | p90 | worst |"):]
    rows = [l for l in block.split("\n\n")[0].splitlines() if l.startswith("|")][2:]
    assert len(rows) == len(rows_src), (len(rows), len(rows_src))
    bad = []
    for line, r in zip(rows, rows_src):
        cells = [c.strip() for c in line.strip("|").split("|")]
        want = ["%d" % r["counts"], "%.3f deg" % r["step_deg"], "%.3f mm" % r["median_mm"],
                "%.3f mm" % r["p90_mm"], "%.3f mm" % r["max_mm"]]
        if cells != want:
            bad.append((cells, want))
    assert not bad, bad


def test_the_encoder_error_follows_the_count_size():
    # four times the counts, roughly four times less error, and the worst case a few times the median
    from armlab import bench
    rows = bench.encoder(counts=(1024, 4096), n=120)
    ratio = rows[0]["median_mm"] / rows[1]["median_mm"]
    assert 3.4 < ratio < 5.0, ratio
    assert rows[1]["max_mm"] > 2.0 * rows[1]["median_mm"], rows[1]


def test_the_readme_offset_table_matches_the_bench():
    """The zero-offset table is hand-written; check every cell against results/bench.json."""
    import json
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with open(os.path.join(root, "results", "bench.json")) as fh:
        rep = json.load(fh)
    src = rep["zero_offset"]
    text = open(os.path.join(root, "README.md")).read()
    block = text[text.index("| joint zero offset | median | p90 | worst |"):]
    rows = [l for l in block.split("\n\n")[0].splitlines() if l.startswith("|")][2:]
    assert len(rows) == len(src), (len(rows), len(src))
    bad = []
    for line, r in zip(rows, src):
        cells = [c.strip() for c in line.strip("|").split("|")]
        want = ["%.2f deg" % r["offset_deg"], "%.3f mm" % r["median_mm"],
                "%.3f mm" % r["p90_mm"], "%.3f mm" % r["max_mm"]]
        if cells != want:
            bad.append((cells, want))
    assert not bad, bad


def test_a_zero_offset_is_a_bias_and_the_encoder_is_noise():
    from armlab import bench
    off = bench.zero_offset(angles_deg=(0.1,), n=120)
    enc = bench.encoder(counts=(4096,), n=120)
    # the bias at 0.1 degrees is several times the rounding noise at 4096 counts
    assert off[0]["median_mm"] > 4.0 * enc[0]["median_mm"], (off[0], enc[0])



def test_wrist_roll_offset_changes_orientation_but_not_tool_origin():
    from armlab import bench
    row = bench.zero_offset(angles_deg=(0.2,), n=30, joint=6)[0]
    assert row["max_mm"] == 0.0, row
    assert row["median_deg"] == row["max_deg"] == 0.2, row


def test_single_joint_offset_examples_match_readme():
    from pathlib import Path
    from armlab import bench
    text = (Path(__file__).resolve().parents[1] / "README.md").read_text()
    for j in (1, 6):
        row = bench.zero_offset(angles_deg=(0.1,), joint=j)[0]
        line = "| %d | %.3f mm | %.3f mm | %.3f deg | %.3f deg |" % (
            j, row["median_mm"], row["max_mm"], row["median_deg"], row["max_deg"])
        assert line in text, (j, row)



def test_calibration_from_a_few_poses_removes_the_tool_error():
    from armlab import bench
    rows = bench.calibrate_offsets(angles_deg=(0.1,), pose_counts=(3, 12), n=60)
    three, twelve = rows
    assert three["median_before_mm"] > 0.5, three
    assert three["median_after_mm"] < 0.02 * three["median_before_mm"], three
    assert twelve["median_after_mm"] <= three["median_after_mm"] + 0.002, (three, twelve)


def test_position_only_calibration_leaves_the_wrist_roll_turned():
    from armlab import bench
    row = bench.calibrate_offsets(angles_deg=(0.2,), pose_counts=(12,), n=40)[0]
    assert row["median_after_mm"] < 0.01, row
    assert abs(row["median_rot_after_deg"] - 0.2) < 0.002, row


def test_a_point_calibration_cannot_see_the_wrist_roll_and_a_pose_calibration_can():
    """The wrist-roll zero never moves the tool origin, so only the orientation rows can find it."""
    from armlab import bench
    row = bench.calibrate_compare(angles_deg=(0.1,), pose_counts=(3,), n=60)[0]
    assert row["rot_after_deg_point"] > 0.09, row
    assert row["worst_offset_deg_point"] > 0.09, row
    assert row["rot_after_deg_pose"] < 0.01, row
    assert row["worst_offset_deg_pose"] < 0.01, row


def test_the_orientation_rows_do_not_cost_the_position_fit():
    """Extra equations, not a trade: the position error is the same either way."""
    from armlab import bench
    row = bench.calibrate_compare(angles_deg=(0.1,), pose_counts=(3,), n=60)[0]
    assert row["median_after_mm_point"] < 0.01, row
    assert abs(row["median_after_mm_pose"] - row["median_after_mm_point"]) < 0.005, row


def test_the_readme_pose_calibration_block_is_the_commands_own_output():
    """The block in the README is the command's output; a hand copy drifts."""
    import subprocess
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out = subprocess.run([sys.executable, "-m", "armlab", "calibrate", "--deg", "0.1",
                          "--poses", "3", "6", "12", "--pose"],
                         cwd=root, capture_output=True, text=True, check=True).stdout
    text = open(os.path.join(root, "README.md")).read()
    assert "```\n" + out.rstrip("\n") + "\n```" in text


def test_a_table_thickness_frees_almost_nothing_under_this_arm():
    """The arm is bolted through the bench, so the space under it is out of reach."""
    from armlab import collision
    rep = collision.table_thickness_effect(n=200, halves=(0.15, 0.45))
    small, big = rep["rows"]
    assert big["freed"] == 0, big
    assert small["freed"] <= 2, small
    assert small["slab_rate"] - small["solid_rate"] < 0.02, small


def test_a_solid_table_and_a_slab_agree_at_the_bench_this_arm_cannot_reach_under():
    from armlab import collision
    rep = collision.table_thickness_effect(n=200, halves=(0.30,))
    row = rep["rows"][0]
    assert row["solid_free"] == row["slab_free"], row


def test_the_readme_thickness_block_is_the_commands_own_output():
    import subprocess
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out = subprocess.run([sys.executable, "-m", "armlab", "collide", "--thickness-sweep"],
                         cwd=root, capture_output=True, text=True, check=True).stdout
    text = open(os.path.join(root, "README.md")).read()
    assert "```\n" + out.rstrip("\n") + "\n```" in text


def test_pitching_the_tool_moves_the_reachable_set_rather_than_shrinking_it():
    """The map is one orientation: 90 degrees keeps most of it and reaches more of the window."""
    from armlab import bench
    rep = bench.orientation_effect(nx=15, nz=9, pitches=(0.0, 90.0))
    down, side = rep["rows"]
    assert side["fraction"] > down["fraction"], (down, side)
    assert 0.8 < side["overlap_with_down"] < 1.0, side["overlap_with_down"]
    assert abs(side["tool_axis"][2]) < 0.01 and abs(side["tool_axis"][0] + 1.0) < 0.01, side["tool_axis"]


def test_the_readme_orientation_block_is_the_commands_own_output():
    import subprocess
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out = subprocess.run([sys.executable, "-m", "armlab", "reach", "--n", "21", "--pitches",
                          "0", "30", "60", "90"],
                         cwd=root, capture_output=True, text=True, check=True).stdout
    text = open(os.path.join(root, "README.md")).read()
    assert "```\n" + out.rstrip("\n") + "\n```" in text


def test_a_jerk_limit_costs_time_and_the_cost_falls_with_the_limit():
    """An S-curve is slower than the trapezoid, and converges on it as the jerk limit rises."""
    from armlab import timing
    q0 = [0.0] * 6
    q1 = [0.6, -0.5, 0.7, 0.4, -0.3, 0.5]
    rep = timing.smoothing(q0, q1, jerks=(40.0, 3200.0))
    slow, fast = rep["rows"]
    assert slow["duration_s"] > 1.5 * rep["duration_trapezoid_s"], slow
    assert rep["duration_trapezoid_s"] < fast["duration_s"] < 1.1 * rep["duration_trapezoid_s"], fast
    assert slow["v_peak_path"] < rep["v_limit_path"], slow
    assert fast["over_trapezoid_pct"] < 5.0, fast


def test_the_readme_smoothing_block_is_the_commands_own_output():
    import subprocess
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out = subprocess.run([sys.executable, "-m", "armlab", "smooth", "0", "0", "0", "0", "0", "0",
                          "0.6", "-0.5", "0.7", "0.4", "-0.3", "0.5"],
                         cwd=root, capture_output=True, text=True, check=True).stdout
    text = open(os.path.join(root, "README.md")).read()
    assert "```\n" + out.rstrip("\n") + "\n```" in text


def test_the_readme_code_fences_are_balanced():
    """An unclosed fence swallows the rest of the page, which happened once while editing a table."""
    from pathlib import Path
    text = (Path(__file__).resolve().parents[1] / "README.md").read_text()
    assert text.count("```") % 2 == 0, text.count("```")


def test_the_encoder_costs_about_the_same_on_a_path_as_at_a_pose():
    from armlab import bench
    rows = bench.encoder_on_path(counts=(1024, 4096))
    assert rows[0]["median_mm"] > rows[1]["median_mm"], rows
    assert 0.1 < rows[1]["median_mm"] < 0.5, rows[1]
    assert rows[1]["max_mm"] < 4.0 * rows[1]["median_mm"], rows[1]


def test_the_readme_path_encoder_block_is_what_the_command_prints():
    from pathlib import Path
    from armlab import bench
    rows = bench.encoder_on_path(counts=(1024, 4096, 16384))
    text = (Path(__file__).resolve().parents[1] / "README.md").read_text()
    for r in rows:
        line = "| %d | %.3f deg | %.3f mm | %.3f mm | %.3f mm |" % (
            r["counts"], r["step_deg"], r["median_mm"], r["p90_mm"], r["max_mm"])
        assert line in text, line

def test_the_move_report_can_measure_against_the_motor_curve():
    """dyn --move --motor-curve has to say where the torque runs out, not just a percentage."""
    import numpy as np
    from armlab import dynamics, timing
    q0 = np.zeros(6)
    q1 = np.array([0.6, -0.5, 0.7, 0.4, -0.3, 0.5])
    flat = dynamics.torque_along_move(q0, q1, payload_kg=1.2)
    motor = {"stall": dynamics.TORQUE_LIMITS, "no_load": timing.VMAX}
    curve = dynamics.torque_along_move(q0, q1, payload_kg=1.2, motor=motor)
    assert flat["motor_curve"] is False and curve["motor_curve"] is True
    assert curve["peak_usage"] > flat["peak_usage"], (curve["peak_usage"], flat["peak_usage"])
    # the worst point is named with the speed that joint is doing there
    assert 0.0 < curve["worst_joint_speed_rad_s"] <= timing.VMAX[curve["worst_joint"]] + 1e-9, (
        curve["worst_joint"], curve["worst_joint_speed_rad_s"])
    # the same move timed slowly enough is where the two agree: at k times the time the joints
    # never reach the no-load speed, so the curve stops biting
    from armlab import timing as _timing
    slow_q1 = q0 + (q1 - q0) * 0.02
    slow = dynamics.torque_along_move(q0, slow_q1, payload_kg=1.2, motor=motor)
    assert slow["peak_usage"] <= curve["peak_usage"]


def test_a_motor_curve_at_zero_speed_is_the_flat_limit():
    """The curve has to agree with the flat limit where the flat limit is right: at zero speed."""
    import numpy as np
    from armlab import dynamics, timing
    motor = {"stall": dynamics.TORQUE_LIMITS, "no_load": timing.VMAX}
    avail = dynamics.motor_torque_available(np.zeros(6), motor)
    assert np.allclose(avail, dynamics.TORQUE_LIMITS), avail
    half = dynamics.motor_torque_available(timing.VMAX / 2.0, motor)
    assert np.allclose(half, dynamics.TORQUE_LIMITS / 2.0), half
    # and it never goes negative, however fast the joint is asked to turn
    fast = dynamics.motor_torque_available(timing.VMAX * 3.0, motor)
    assert np.all(fast > 0.0) and np.all(fast < 0.01 * dynamics.TORQUE_LIMITS), fast


def test_a_falling_torque_curve_costs_a_move_real_time():
    """A real motor cannot hold the flat limit at speed, so the same move takes longer."""
    import numpy as np
    from armlab import dynamics, timing
    q0 = np.zeros(6)
    q1 = np.array([0.6, -0.5, 0.7, 0.4, -0.3, 0.5])
    flat = dynamics.time_scale_for_torque(q0, q1, payload_kg=1.2)
    motor = {"stall": dynamics.TORQUE_LIMITS, "no_load": timing.VMAX}
    curve = dynamics.time_scale_for_torque(q0, q1, payload_kg=1.2, motor=motor)
    assert flat["fits"] and curve["fits"]
    assert curve["scale"] > 3.0 * flat["scale"], (curve["scale"], flat["scale"])
    assert abs(flat["scale"] - 1.66) < 0.02 and abs(curve["scale"] - 10.13) < 0.05, (
        flat["scale"], curve["scale"])
    # with no payload the curve still costs time, because the arm's own inertia is the load
    curve0 = dynamics.time_scale_for_torque(q0, q1, payload_kg=0.0, motor=motor)
    flat0 = dynamics.time_scale_for_torque(q0, q1, payload_kg=0.0)
    assert curve0["scale"] > flat0["scale"]


def test_friction_that_is_zero_changes_nothing():
    """The default must be the flat-limit answer, to the last digit."""
    from armlab import dynamics
    q0 = np.zeros(6)
    q1 = np.array([0.6, -0.5, 0.7, 0.4, -0.3, 0.5])
    a = dynamics.torque_along_move(q0, q1, payload_kg=1.2)
    b = dynamics.torque_along_move(q0, q1, payload_kg=1.2,
                                   friction={"coulomb_frac": 0.0,
                                             "viscous_frac_per_rad_s": 0.0})
    assert a["peak_usage"] == b["peak_usage"]
    assert a["can_move"] == b["can_move"]


def test_friction_costs_the_same_move_real_time():
    """One bisection on the README's move: the pinned number, worse than the flat answer."""
    from armlab import dynamics
    q0 = np.zeros(6)
    q1 = np.array([0.6, -0.5, 0.7, 0.4, -0.3, 0.5])
    r = dynamics.time_scale_for_torque(q0, q1, payload_kg=1.2, samples=41,
                                       friction={"coulomb_frac": 0.02,
                                                 "viscous_frac_per_rad_s": 0.0})
    assert r["friction"]["coulomb_frac"] == 0.02
    assert r["scale"] > 1.66, r["scale"]
    assert abs(r["scale"] - 1.92) < 0.05, r["scale"]
    assert r["duration_s"] > 0.772, r["duration_s"]


def test_friction_torque_is_zero_at_rest_and_bounded_by_the_assumption():
    from armlab import dynamics
    limits = np.array(dynamics.TORQUE_LIMITS, dtype=float)
    qd = np.array([1.0, -1.0, 0.5, -0.2, 2.0, 0.0])
    f = dynamics.friction_torque(qd, limits, coulomb_frac=0.02, viscous_frac_per_rad_s=0.01)
    assert np.all(np.sign(f) == np.sign(qd)), f
    bound = 0.02 * limits + 0.01 * limits * np.abs(qd)
    assert np.all(np.abs(f) <= bound + 1e-12), f
    assert np.allclose(dynamics.friction_torque(np.zeros(6), limits, 0.02, 0.01), 0.0)
    more = dynamics.friction_torque(qd, limits, coulomb_frac=0.05, viscous_frac_per_rad_s=0.01)
    assert np.all(np.abs(more) >= np.abs(f) - 1e-12)


def test_the_urdf_is_the_same_robot_as_the_model():
    """The export has to describe this arm, not a plausible one: compose the file and compare."""
    import xml.etree.ElementTree as ET
    import numpy as np
    from armlab import robot, urdf
    text = urdf.to_urdf()
    root = ET.fromstring(text)
    joints = root.findall("joint")
    assert [j.get("type") for j in joints] == ["revolute"] * 6 + ["fixed"]
    from armlab import dynamics, timing
    for j, lim, effort, vmax in zip(joints[:6], robot.LIMITS, dynamics.TORQUE_LIMITS, timing.VMAX):
        axis = [float(v) for v in j.find("axis").get("xyz").split()]
        assert sum(abs(a) for a in axis) == 1.0, axis
        got = j.find("limit")
        assert abs(float(got.get("lower")) - lim[0]) < 1e-9
        assert abs(float(got.get("upper")) - lim[1]) < 1e-9
        # a zero effort or velocity reads as a joint that cannot be driven: carry the real ones
        assert abs(float(got.get("effort")) - effort) < 1e-12, got.get("effort")
        assert abs(float(got.get("velocity")) - vmax) < 1e-12, got.get("velocity")
        assert float(got.get("effort")) > 0.0 and float(got.get("velocity")) > 0.0
    rng = np.random.default_rng(7)
    for _ in range(6):
        q = rng.uniform(-1.0, 1.0, 6)
        err = np.abs(urdf.chain(text, q) - robot.forward(q)).max()
        assert err < 1e-12, err
    # the inertials: mass and centre of mass are the ones dynamics uses, measured in each link's
    # own frame rather than read back from the same table that wrote them
    links = {l.get("name"): l for l in root.findall("link")}
    out, _ = robot.frames(np.zeros(6))
    pts = dynamics.com_points(np.zeros(6))
    frames = {"link1": out[2], "link2": out[3], "link3": out[5], "link4": out[7], "link6": out[9]}
    for k, (link, idx, _com, length, radius, axis) in enumerate(urdf.BODIES):
        T = frames[link]
        want_com = T[:3, :3].T @ (pts[k] - T[:3, 3])
        got = links[link].find("inertial")
        mass = float(got.find("mass").get("value"))
        xyz = np.array([float(v) for v in got.find("origin").get("xyz").split()])
        assert abs(mass - dynamics.MASSES[idx]) < 1e-12, (link, mass)
        assert np.abs(xyz - want_com).max() < 1e-12, (link, xyz, want_com)
        it = got.find("inertia")
        diag = [float(it.get("ixx")), float(it.get("iyy")), float(it.get("izz"))]
        assert min(diag) > 0.0, (link, diag)          # a singular tensor is rejected by loaders
        across = mass * length * length / 12.0
        if axis == "lump":
            assert max(abs(d - 0.4 * mass * radius * radius) for d in diag) < 1e-12, (link, diag)
        else:
            others = [d for d in diag if abs(d - across) < 1e-12]
            assert len(others) == 2, (link, diag, across)   # the two transverse moments are the rod's
            axial = [d for d in diag if abs(d - across) >= 1e-12]
            assert len(axial) == 1 and abs(axial[0] - 0.5 * mass * radius * radius) < 1e-12, (link, diag)



def test_a_path_that_clears_the_floor_can_be_inside_the_table():
    """The path check reported "clear of the world" while only knowing about the floor."""
    from armlab import path as path_mod
    pts = path_mod.line([0.15, 0.0, 0.20], [0.35, 0.0, 0.20], n=41)
    floor = path_mod.follow(pts, feed_mps=0.05, margin=0.02, orientation="down")
    assert floor["collision_free"], floor["min_clearance_m"]
    assert floor["min_clearance_pair"] == "link2-link4", floor["min_clearance_pair"]
    assert abs(floor["min_clearance_m"] - 0.032) < 0.002, floor["min_clearance_m"]
    assert floor["table"] is None
    bench = path_mod.follow(pts, feed_mps=0.05, margin=0.02, orientation="down",
                            table=(0.45, -0.02))
    assert not bench["collision_free"], bench["min_clearance_m"]
    assert bench["min_clearance_pair"] == "table", bench["min_clearance_pair"]
    assert len(bench["blocked"]) == 35, len(bench["blocked"])
    assert bench["table"] == {"half_xy_m": 0.45, "top_z_m": -0.02}, bench["table"]
    md = path_mod.to_markdown("Line", bench)
    assert "table in the world" in md and "half extent 0.45 m" in md, md


def test_the_reach_and_stroke_sweep_takes_the_table_too():
    """The sweep was floor-only while the pose and path checks had the bench."""
    from armlab import pathsweep
    plain = pathsweep.sweep(nx=49, nz=31)
    bench = pathsweep.sweep(nx=49, nz=31, table=(0.45, -0.05))
    assert plain["table"] is None
    assert plain["counts"]["ok"] == 414, plain["counts"]
    assert plain["counts"]["collision"] == 52, plain["counts"]
    assert bench["counts"]["ok"] == 188, bench["counts"]
    assert bench["counts"]["collision"] == 288, bench["counts"]
    # the bench removes strokes; it does not make the workspace any smaller
    assert bench["counts"]["unreachable"] == plain["counts"]["unreachable"]
    assert bench["table"] == {"half_xy_m": 0.45, "top_z_m": -0.05}
    md = pathsweep.to_markdown(bench)
    assert "table in the world" in md and "half extent 0.45 m" in md, md


def test_the_page_carries_no_number_that_is_not_a_property_of_the_arm():
    """The fourth card used to be a wall-clock timing, labelled as such because unlabelled it made the
    page churn when bench was re-run. It is a band now, so the churn is gone rather than labelled."""
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    page = open(os.path.join(root, "demo", "index.html"), encoding="utf-8").read()
    assert "closed form against the numeric solve" in page.lower(), "the fourth card lost its label"
    assert "this machine" not in page.lower(), "a wall-clock figure is back on the page"
    assert "band because a wall-clock ratio moves with the machine" in page, "the note is gone"
    assert "milliseconds stay in the benchmark's own output and are not committed" in page
    # and the template the builder uses must be the one that carries it, not just the built page
    src = open(os.path.join(root, "tools", "build_demo.py"), encoding="utf-8").read()
    assert "closed form against the numeric solve" in src
    assert "closed_form_ms" not in src, "the builder reads a number the committed results do not carry"


def test_a_table_removes_poses_the_floor_alone_calls_clear():
    """The single floor plane is generous; a slab the arm is bolted through is not."""
    from armlab import collision
    none = collision.sweep(n=800, seed=0)
    table = collision.sweep(n=800, seed=0, table=(0.45, -0.05))
    assert abs(none["rate"] - 0.755) < 0.01, none["rate"]
    assert abs(table["rate"] - 0.481) < 0.01, table["rate"]
    assert table["rate"] < none["rate"] - 0.2
    assert none["table"] is None and table["table"]["half_xy_m"] == 0.45
    q = np.zeros(6)
    assert collision.table_clearance(q, (0.45, -0.05)) > 0.0


def test_the_urdf_carries_the_friction_the_model_now_has():
    """The file said frictionless; URDF has a place for both terms and the model has values."""
    import re
    from armlab import dynamics, timing, urdf as urdf_mod
    from armlab import robot as rb
    plain = urdf_mod.to_urdf()
    assert "<dynamics" not in plain
    text = urdf_mod.to_urdf(friction={"coulomb_frac": 0.02, "viscous_frac_per_rad_s": 0.01})
    rows = re.findall(r'<dynamics damping="([-0-9.e]+)" friction="([-0-9.e]+)"/>', text)
    assert len(rows) == 6, rows
    for (damping, friction), effort in zip(rows, dynamics.TORQUE_LIMITS):
        assert abs(float(damping) - 0.01 * effort) < 1e-12, (damping, effort)
        assert abs(float(friction) - 0.02 * effort) < 1e-12, (friction, effort)
    # the geometry is untouched by it: the chain still lands where forward kinematics says
    q = np.array([0.3, -0.4, 0.7, 1.1, -0.5, 0.2])
    assert np.abs(urdf_mod.chain(text, q) - rb.forward(q)).max() < 1e-12


def test_every_image_here_has_a_command_that_writes_it():
    """A figure nobody can rebuild is a picture, not a result.

    Every image in results/ and every image the README displays has to be named by a builder in the
    reproduce block, or be a hand-drawn SVG that says it is one. drivelab shipped a demo capture a
    day behind its page for want of exactly this check.
    """
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    import re
    text = open(os.path.join(root, "README.md")).read()
    block = text.split("## Reproduce it", 1)[1].split("```", 2)[1]
    builders = {
        "arm_anim.gif": "tools/make_figures.py",
        "arm_poses.png": "tools/make_figures.py",
        "dyn_move.png": "tools/make_figures.py",
        "path_follow.png": "tools/make_figures.py",
        "path_sweep.png": "tools/make_figures.py",
        "reachability.png": "tools/make_figures.py",
        "roundtrip.png": "tools/make_figures.py",
        "singularity.png": "tools/make_figures.py",
        "time_scaling.png": "tools/make_figures.py",
        "demo_screenshot.png": "tools/make_screenshot.py",
    }
    shown = sorted(set(re.findall(r'src="((?:results|docs)/[^"]+)"', text)))
    assert shown, "the README shows no local images"
    for rel in shown:
        path = os.path.join(root, rel)
        assert os.path.exists(path), rel
        if rel.startswith("docs/"):
            assert open(path, encoding="utf-8").read(400).lstrip().startswith("<svg"), rel
            continue
        name = os.path.basename(rel)
        assert name in builders, "%s has no builder in this test" % name
        assert builders[name] in block, "%s is built by %r, which the reproduce block does not run" % (name, builders[name])
    for name in sorted(os.listdir(os.path.join(root, "results"))):
        if not name.endswith((".png", ".gif")):
            continue
        assert name in builders, "%s is committed with no builder" % name
        assert builders[name] in block, name


def test_the_readme_badge_and_the_test_count_match_the_file():
    """Two hand-maintained counts, one file: the badge said 15 while the file had 70."""
    import re
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    src = open(os.path.join(root, "tests", "test_armlab.py")).read()
    n = len(re.findall(r"^def test_", src, flags=re.MULTILINE))
    text = open(os.path.join(root, "README.md")).read()
    assert "badge/tests-%d%%20passing" % n in text, n
    assert "%d tests, no pytest needed" % n in text, n


def test_the_layout_block_lists_every_module():
    """A new module that never reaches the layout is a file the README pretends is not there."""
    import re
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    text = open(os.path.join(root, "README.md")).read()
    block = text.split("## Layout", 1)[1].split("```", 2)[1]
    modules = sorted(f for f in os.listdir(os.path.join(root, "armlab"))
                     if f.endswith(".py") and f != "__init__.py")
    missing = [m for m in modules if "armlab/" + m not in block]
    assert not missing, missing


def test_a_gearbox_puts_the_rotor_inertia_through_the_ratio_squared():
    """The rotor turns N times faster than the joint, so the joint feels N squared times its inertia."""
    q0 = np.zeros(6)
    q1 = np.array([0.6, -0.5, 0.7, 0.4, -0.3, 0.5])
    eff = dynamics.gearbox_effect(q0, q1, payload_kg=1.2, rotor_inertia_kgm2=1e-4,
                                  ratios=(50.0,), samples=11, k_hi=4.0)
    row = eff["rows"][0]
    assert abs(row["reflected_kgm2"] - 2500.0 * 1e-4) < 1e-12, row["reflected_kgm2"]
    assert abs(row["share_of_base"] - row["reflected_kgm2"] / eff["own_inertia_kgm2"][0]) < 1e-9
    # a heavier joint-space inertia cannot make the same move faster, and a lossy mesh never helps
    assert row["scale_inertia_only"] is None or \
        row["scale_inertia_only"] >= eff["scale_without_gearbox"] - 1e-9
    assert row["scale"] is None or row["scale"] >= row["scale_inertia_only"] - 1e-9


def test_a_loop_that_only_compensates_gravity_does_not_follow_the_move():
    """Computed torque tracks the plan; PD plus gravity does not, and by a wide margin."""
    q0 = np.zeros(6)
    q1 = np.array([0.6, -0.5, 0.7, 0.4, -0.3, 0.5])
    kw = dict(payload_kg=1.2, time_scale=1.66, hz=200.0, samples=101)
    pd = control.track(q0, q1, bandwidth_hz=10.0, law="pd_gravity", **kw)
    ct = control.track(q0, q1, bandwidth_hz=10.0, law="computed_torque", **kw)
    assert pd["peak_tool_error_mm"] > 20.0, pd["peak_tool_error_mm"]
    assert ct["peak_tool_error_mm"] < 1.0, ct["peak_tool_error_mm"]
    assert ct["peak_tool_error_mm"] < 0.1 * pd["peak_tool_error_mm"]
    assert pd["peak_torque_usage"] <= 1.0 + 1e-9 and ct["peak_torque_usage"] <= 1.0 + 1e-9


def test_the_joint_box_is_not_all_usable():
    """The base spins the arm and keeps its whole range; the shoulder folds it and does not."""
    rep = collision.box_usage(poses=12, steps=9, margin=0.05)
    by = {r["joint"]: r for r in rep["rows"]}
    assert by[1]["usable_fraction"] > 0.98, by[1]
    assert by[2]["usable_fraction"] < by[1]["usable_fraction"] - 0.05, by[2]
    assert 0 < rep["corners_free"] < rep["corners_checked"], rep["corners_free"]
    assert rep["draws"] >= rep["poses"]


def test_the_readme_box_usage_table_is_the_commands_own_output():
    import subprocess
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out = subprocess.run([sys.executable, "-m", "armlab", "collide", "--box-usage", "--poses", "200"],
                         cwd=root, capture_output=True, text=True, check=True).stdout
    text = open(os.path.join(root, "README.md")).read()
    assert "```\n" + out.rstrip("\n") + "\n```" in text


def test_the_readme_carries_the_gearbox_table_verbatim():
    """The table is the command's own output, rebuilt from the numbers it writes."""
    import json
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with open(os.path.join(root, "results", "gearbox.json")) as fh:
        eff = json.load(fh)
    text = open(os.path.join(root, "README.md")).read()
    assert dynamics.gearbox_markdown(eff) in text


def test_the_readme_thermal_block_is_the_commands_own_output():
    rep = thermal.payload_table([0.0] * 6, [0.6, -0.5, 0.7, 0.4, -0.3, 0.5])
    text = thermal.payload_table_markdown(rep, "0 0 0 0 0 0 0.6 -0.5 0.7 0.4 -0.3 0.5")
    readme = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                               "README.md")).read()
    assert text in readme, "the thermal block in the README is not what the code prints"


def test_the_settled_rise_follows_the_mean_square_and_not_the_peak():
    # the claim the module rests on: what a winding settles at depends on the mean square of the
    # torque, so a move whose peak is well above its RMS can still be repeated continuously
    rep = thermal.move_thermal([0.0] * 6, [0.6, -0.5, 0.7, 0.4, -0.3, 0.5])
    row = rep["rows"][0]
    for j, (rise, rms) in enumerate(zip(row["settled_rise_k"], rep["rms_usage"])):
        assert abs(rise - rms ** 2 * rep["rated_rise_k"]) < 0.5, (j, rise, rms)
    assert max(rep["peak_usage"]) > 1.1 * max(rep["rms_usage"])


def test_the_flat_limit_refuses_a_move_the_winding_allows():
    rep = thermal.payload_table([0.0] * 6, [0.6, -0.5, 0.7, 0.4, -0.3, 0.5], payloads=(1.0,))
    row = rep["rows"][0]
    assert not row["peak_fits"], "the flat limit is supposed to refuse this payload"
    assert row["duty_allowed"] >= 1.0, "and the winding is supposed to allow it continuously"


def test_the_readme_hold_table_is_the_commands_own_output():
    rep = thermal.hold_table([0.0] * 6, [0.6, -0.5, 0.7, 0.4, -0.3, 0.5], [0.0] * 6, payload_kg=3.0)
    text = thermal.hold_table_markdown(rep, "0 0 0 0 0 0 0.6 -0.5 0.7 0.4 -0.3 0.5", "the zero pose")
    readme = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                               "README.md")).read()
    assert text in readme, "the hold table in the README is not what the code prints"


def test_a_dwell_cools_this_cycle_rather_than_heating_it():
    # the claim the section makes: adding a dwell raises the duty the cycle may run at, because the
    # held pose draws less than the move's own mean square
    rep = thermal.hold_table([0.0] * 6, [0.6, -0.5, 0.7, 0.4, -0.3, 0.5], [0.0] * 6, payload_kg=3.0)
    duties = [r["duty_allowed"] for r in rep["rows"]]
    assert duties[0] < duties[1], duties
    assert max(duties) < 1.0, "this payload is supposed to stay above the continuous rating"
    # and the held torque is what decides it: here it is just under the move's own RMS
    assert abs(rep["hold_usage"] - rep["rows"][0]["rms_usage"]) < 0.05, (rep["hold_usage"],
                                                                        rep["rows"][0]["rms_usage"])


def test_the_readme_park_table_is_the_commands_own_output():
    rep = thermal.park_search(payload_kg=3.0)
    text = thermal.park_markdown(rep)
    readme = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                               "README.md")).read()
    assert text in readme, "the park table in the README is not what the code prints"


def test_parking_where_the_arm_is_folded_costs_less_than_leaving_it_out():
    # the claim: at a payload near the limit the best sampled pose is cheaper than the zero pose by
    # enough to change the verdict, and the zero pose is not the cheapest place to stand
    rep = thermal.park_search(payload_kg=3.0)
    assert rep["best"]["max_usage"] < rep["zero"]["max_usage"] < rep["worst"]["max_usage"], (
        rep["best"]["max_usage"], rep["zero"]["max_usage"], rep["worst"]["max_usage"])
    assert rep["best"]["duty_allowed"] >= 1.0 > rep["zero"]["duty_allowed"]
    # and the search is reproducible from its seed, which is what makes the number quotable
    again = thermal.park_search(payload_kg=3.0)
    assert again["best"]["pose"] == rep["best"]["pose"]


def test_the_park_search_drops_the_poses_the_arm_cannot_stand_in():
    # the first version scored gravity alone, and its cheapest pose was folded through the base
    from armlab import collision
    rep = thermal.park_search(payload_kg=3.0)
    assert rep["checked_collision"] and 0 < rep["n_free"] < rep["samples"], rep["n_free"]
    assert collision.free(rep["best"]["pose"], margin=0.02), "the best park pose is in collision"
    # with both filters off, the cheapest pose in the whole sample is the one neither filter allows
    loose = thermal.park_search(payload_kg=3.0, check_collision=False, min_manip_frac=0.0)
    assert loose["best"]["max_usage"] < rep["best"]["max_usage"], (
        loose["best"]["max_usage"], rep["best"]["max_usage"])


def test_the_task_set_is_not_the_single_pick():
    """The section's correction: over two picks the cheap park is not the cheaper one to leave."""
    from armlab import thermal
    rep = thermal.park_search(payload_kg=3.0)
    a = thermal.park_travel(rep["best"]["pose"], [0.35, 0.10, 0.15])
    b = thermal.park_travel(rep["best"]["pose"], [0.30, -0.15, 0.25])
    za = thermal.park_travel([0.0] * 6, [0.35, 0.10, 0.15])
    zb = thermal.park_travel([0.0] * 6, [0.30, -0.15, 0.25])
    assert a["travel_rad"] < za["travel_rad"], "the single pick is where the park wins"
    mean_best = 0.5 * (a["travel_rad"] + b["travel_rad"])
    mean_zero = 0.5 * (za["travel_rad"] + zb["travel_rad"])
    assert mean_best > mean_zero, (mean_best, mean_zero)


def test_the_park_table_says_which_way_the_tool_points():
    """The section's claim: the direction is reported, and the cheap pose happens to point it down."""
    from armlab import thermal
    rep = thermal.park_search(payload_kg=3.0)
    assert rep["best"]["tool_up"] < -0.7, rep["best"]["tool_up"]
    assert rep["zero"]["tool_up"] > 0.7, rep["zero"]["tool_up"]
    assert thermal.tool_axis(-0.99) == "down" and thermal.tool_axis(0.99) == "up"
    assert thermal.tool_axis(0.0) == "level"


def test_the_cheap_park_is_not_expensive_to_leave():
    """The section's claim: the travel to a task pose is dominated by the task, not by the park."""
    from armlab import thermal
    rep = thermal.park_search(payload_kg=3.0)
    best = thermal.park_travel(rep["best"]["pose"], [0.35, 0.10, 0.15])
    zero = thermal.park_travel([0.0] * 6, [0.35, 0.10, 0.15])
    assert best["reachable"] and zero["reachable"]
    assert best["travel_rad"] <= zero["travel_rad"], (best["travel_rad"], zero["travel_rad"])
    assert zero["travel_rad"] - best["travel_rad"] < 0.5, "the park pose must not be what dominates"
    far = thermal.park_travel(rep["best"]["pose"], [0.45, 0.0, 0.10])
    assert not far["reachable"], "a pose outside the workspace is not reachable from any park"


def test_the_readme_park_task_block_is_the_commands_own_output():
    import subprocess
    import sys as _sys
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out = subprocess.run([_sys.executable, "-m", "armlab", "thermal", "--park", "--payload", "3.0",
                          "--task", "0.35", "0.10", "0.15"],
                         cwd=root, capture_output=True, text=True, check=True).stdout.rstrip("\n")
    readme = open(os.path.join(root, "README.md")).read()
    assert out in readme, "the park task block in the README is not what the command prints"


def test_the_manipulability_floor_already_keeps_the_wrist_out_of_its_singularity():
    """The section's claim: the wrist-singular poses are in the sample and the floor removes them all."""
    from armlab import thermal
    rep = thermal.park_search(payload_kg=3.0)
    assert rep["n_wrist_short_all"] > 0, "the sample must contain wrist-singular poses"
    assert rep["n_wrist_short"] == 0, rep["n_wrist_short"]
    assert rep["best"]["wrist_clear"] > 1.0, rep["best"]["wrist_clear"]
    assert rep["zero"]["wrist_clear"] == 0.0, "the zero pose is on the singularity"
    loose = thermal.park_search(payload_kg=3.0, min_manip_frac=0.0)
    assert loose["n_wrist_short"] > 0, "without the floor they survive, which is what the floor is for"


def test_the_readme_park_table_reports_the_wrist_clearance():
    import subprocess
    import sys as _sys
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out = subprocess.run([_sys.executable, "-m", "armlab", "thermal", "--park", "--payload", "3.0"],
                         cwd=root, capture_output=True, text=True, check=True).stdout.rstrip("\n")
    readme = open(os.path.join(root, "README.md")).read()
    assert out in readme, "the park table in the README is not what the command prints"
    assert "wrist from singular" in out


def test_the_park_search_credits_friction_and_still_says_what_the_motor_sees():
    """The section's claim: friction carries its share first, and both numbers are on the row."""
    rep = thermal.park_search(payload_kg=3.0, friction_frac=0.12)
    plain = thermal.park_search(payload_kg=3.0)
    best = rep["best"]
    assert abs(best["max_usage"] - max(best["max_usage_raw"] - 0.12, 0.0)) < 1e-12, best
    assert abs(rep["zero"]["max_usage_raw"] - plain["zero"]["max_usage"]) < 1e-12
    assert rep["zero"]["max_usage"] < rep["zero"]["max_usage_raw"], "friction must lower the motor's share"
    assert rep["zero"]["duty_allowed"] > plain["zero"]["duty_allowed"]
    # uniform friction cannot reorder the sample: the same pose wins, only cheaper
    assert best["pose"] == plain["best"]["pose"], (best["pose"], plain["best"]["pose"])
    assert plain["friction_frac"] == 0.0


def test_the_readme_park_friction_block_is_the_commands_own_output():
    import subprocess
    import sys as _sys
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out = subprocess.run([_sys.executable, "-m", "armlab", "thermal", "--park", "--payload", "3.0",
                          "--friction", "0.12"], cwd=root, capture_output=True, text=True,
                         check=True).stdout.rstrip("\n")
    readme = open(os.path.join(root, "README.md")).read()
    assert out in readme, "the park friction block in the README is not what the command prints"


def test_the_zero_pose_is_a_singularity_and_the_park_search_says_so():
    # the pose every example in this README starts from has zero manipulability, so a park search that
    # ignores it is recommending a singularity
    from armlab import robot as rb
    rep = thermal.park_search(payload_kg=3.0)
    assert rb.manipulability(np.zeros(6)) == 0.0
    assert rep["zero"]["manip"] == 0.0
    assert rep["best"]["manip"] >= rep["min_manip_frac"] * rep["best_manip"]
    assert rep["n_manip"] < rep["n_free"], (rep["n_manip"], rep["n_free"])


def test_relinearising_the_calibration_fit_is_what_fixes_a_large_zero_offset():
    """The linearised solve is first order: at 3 deg it leaves the error it was meant to remove."""
    linear = bench.calibrate_offsets(angles_deg=(3.0,), pose_counts=(3,), iterations=0)[0]
    iterated = bench.calibrate_offsets(angles_deg=(3.0,), pose_counts=(3,), iterations=3)[0]
    assert linear["median_after_mm"] > 1.0, linear["median_after_mm"]
    assert iterated["median_after_mm"] < 0.01, iterated["median_after_mm"]
    # and at the offsets the rest of the README uses, one linear solve is already enough
    small = bench.calibrate_offsets(angles_deg=(0.1,), pose_counts=(3,), iterations=0)[0]
    assert small["median_after_mm"] < 0.01, small["median_after_mm"]


def test_the_readme_quotes_the_iterated_calibration_table():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    text = " ".join(open(os.path.join(root, "README.md")).read().split())
    linear = bench.calibrate_offsets(angles_deg=(3.0,), pose_counts=(3,), iterations=0)[0]
    assert "%.3f mm" % linear["median_after_mm"] in text, linear["median_after_mm"]
    assert "3 deg and three poses the linearised fit leaves 2.2 mm" in text


def test_measurement_noise_sets_the_floor_of_a_calibration():
    """The noise-free tables are arithmetic; tracker noise is what a real calibration is left with."""
    clean = bench.calibrate_offsets(angles_deg=(1.0,), pose_counts=(3,), iterations=3)[0]
    three = bench.calibrate_offsets(angles_deg=(1.0,), pose_counts=(3,), iterations=3,
                                    noise_mm=0.5, noise_deg=0.1)[0]
    many = bench.calibrate_offsets(angles_deg=(1.0,), pose_counts=(24,), iterations=3,
                                   noise_mm=0.5, noise_deg=0.1)[0]
    assert clean["median_after_mm"] < 0.01, clean["median_after_mm"]
    assert three["median_after_mm"] > 0.3, three["median_after_mm"]
    # averaging helps, and it is the only thing that does: the same noise, more poses
    assert many["median_after_mm"] < three["median_after_mm"], (many, three)


def test_the_readme_quotes_the_noise_table():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    text = " ".join(open(os.path.join(root, "README.md")).read().split())
    rows = bench.calibrate_offsets(angles_deg=(1.0,), pose_counts=(3, 24), iterations=3,
                                   noise_mm=0.5, noise_deg=0.1)
    for r in rows:
        quoted = "| 0.5 mm, 0.10 deg | %d | %.3f mm | %.3f mm |" % (
            r["poses"], r["median_after_mm"], r["max_after_mm"])
        assert quoted in text, quoted


def test_the_refine_rule_finds_what_a_dense_sample_finds():
    """The path check's refine rule is a heuristic; this says how far off it can be."""
    rows = bench.refine_check(n_paths=4, samples=800)
    summ = bench.refine_summary(rows)
    assert summ["paths"] == 4
    # it is a bound in practice: no path may be overstated by more than a millimetre here
    assert summ["worst_overstated_m"] < 0.001, summ["worst_overstated_m"]
    # and it has to actually refine something rather than passing the coarse path through
    assert max(r["refined_points"] for r in rows) >= 6


def test_the_readme_quotes_the_refine_table():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    text = " ".join(open(os.path.join(root, "README.md")).read().split())
    assert "| path | points after refining | refined minimum clearance |" in text
    assert "0.62 mm" in text


def test_a_looped_cable_costs_its_own_arcs_and_nothing_else():
    q = np.zeros(6)
    assert abs(cable.cable_length(q) - cable.BASE_RUN) < 1e-12
    q[2] = 0.5
    extra = cable.cable_length(q) - cable.BASE_RUN
    assert abs(extra - cable.LOOP_RADIUS[2] * 0.5) < 1e-12, extra
    # the sign of the joint does not matter to a loop, which is what makes it a scaled box
    q[2] = -0.5
    assert abs(cable.cable_length(q) - cable.BASE_RUN - extra) < 1e-12


def test_the_cable_budget_is_a_scaled_box_not_a_coupling():
    rep = cable.slack_sweep(slacks=(0.05, 0.20))
    tight, loose = rep["rows"]
    # more slack, more range, on every joint
    assert all(a <= b for a, b in zip(tight["shares"], loose["shares"])), (tight, loose)
    # the wrist loops are small against a small range, so they keep the most
    assert tight["shares"][0] < tight["shares"][-1]
    # and the loss is the loop radius, not the geometry: joint 1 and 2 share a radius and a range
    assert abs(tight["shares"][1] - tight["shares"][2]) < 0.05, tight["shares"]


def test_the_readme_quotes_the_cable_table():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    text = open(os.path.join(root, "README.md")).read()
    assert "| cable slack |" in text
    assert cable.slack_markdown(cable.slack_sweep()) in text


def test_the_assumed_masses_do_not_move_the_timing_until_they_double():
    rows = bench.mass_sensitivity(scales=(0.5, 1.0, 2.0, 3.0))
    times = [r["duration_s"] for r in rows if r["fits"]]
    assert len(set(round(t, 6) for t in times)) == 1, times
    assert rows[-1]["fits"] is False, rows[-1]
    assert 2.0 < bench.mass_sensitivity_crossing(rows) < 3.0, bench.mass_sensitivity_crossing(rows)


def test_peak_usage_rises_with_the_mass():
    rows = bench.mass_sensitivity(scales=(0.5, 1.0, 2.0))
    usages = [r["usage"] for r in rows]
    assert usages[0] < usages[1] < usages[2], usages


def test_the_readme_quotes_the_mass_sensitivity_table():
    rows = bench.mass_sensitivity()
    text = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                             "README.md")).read()
    assert bench.mass_sensitivity_markdown(rows).splitlines()[2] in text


def test_a_shared_loop_costs_the_relative_angle_and_not_the_sum():
    q = np.zeros(6)
    q[4], q[5] = 0.7, 0.7
    assert abs(cable.cable_length_shared(q) - cable.BASE_RUN) < 1e-12
    q[5] = -0.7
    moved = cable.cable_length_shared(q) - cable.BASE_RUN
    assert abs(moved - cable.SHARED_RADIUS * 1.4) < 1e-12, moved
    # at equal loop radius a shared loop is never dearer than two separate ones
    same = np.full(6, cable.SHARED_RADIUS)
    for a, b in ((0.9, -0.9), (0.0, 1.2), (-1.0, -1.0), (2.0, 2.0)):
        qq = np.zeros(6)
        qq[4], qq[5] = a, b
        assert (cable.cable_length_shared(qq, radii=same)
                <= cable.cable_length(qq, radii=same) + 1e-12), (a, b)


def test_a_shared_loop_couples_the_two_joints_and_a_looped_one_cannot():
    rep = cable.shared_sweep(slacks=(0.05, 0.20))
    tight = rep["rows"][0]
    assert tight["spread"] >= 0.2, tight
    assert tight["reach_i"][1] > tight["reach_i"][0], tight
    # the looped model gives one number for joint 4 whatever joint 5 is doing
    assert abs(cable.joint_reach(4, 0.05) - tight["looped_reach"][0]) < 1e-12


def test_a_small_enough_shared_loop_buys_range_back_and_a_big_one_does_not():
    rep = {r["slack"]: r for r in cable.shared_sweep()["rows"]}
    # the bundle at the radius of the smaller loop it replaces beats both alternatives
    assert rep[0.05]["reach_tight_radius"] > rep[0.05]["looped_reach"][0]
    # the bundle that has to span both joint bodies does not
    assert rep[0.05]["reach_i"][1] < rep[0.05]["looped_reach"][0]
    assert rep[0.05]["spread"] > rep[0.50]["spread"]


def test_the_readme_quotes_the_shared_loop_table():
    rep = cable.shared_sweep()
    text = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                             "README.md")).read()
    assert cable.shared_markdown(rep).splitlines()[2] in text
    assert "shares length between joints does" in text


def test_the_offset_pattern_does_not_reach_the_calibration_answer():
    """Equal and independent joint zeros: the Limits called one the best case, and it is neither."""
    from armlab import bench
    rows = bench.calibrate_patterns(pose_counts=(3,), noise_mm=0.2, noise_deg=0.05)
    by = {(r["pattern"], r["noise_mm"]): r for r in rows}
    equal = by[("equal magnitude", 0.0)]
    indep = by[("independent", 0.0)]
    # over seeds, the equal-magnitude arm is the larger offset vector before calibration, not the
    # smaller - a single draw can go either way, which is why this is the median the table prints
    assert equal["median_before_mm"] > indep["median_before_mm"], (equal, indep)
    # in the arithmetic both fits are exact, and with a tracker's noise both read the same
    assert equal["median_after_mm"] < 0.02 and indep["median_after_mm"] < 0.02, (equal, indep)
    # with the tracker's noise the two patterns agree to the printed digit; in the arithmetic both
    # are at the rounding floor, which is what "the pattern does not reach the answer" means
    for noise in (0.0, 0.2):
        a = by[("equal magnitude", noise)]["median_after_mm"]
        b = by[("independent", noise)]["median_after_mm"]
        assert abs(a - b) <= 0.001, (noise, a, b)


def test_the_readme_quotes_the_offset_pattern_table():
    from armlab import bench
    text = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                             "README.md")).read()
    rows = bench.calibrate_patterns(noise_mm=0.2, noise_deg=0.05)
    assert bench.calibrate_patterns_markdown(rows) in text
    flat = " ".join(text.split())
    assert "0.736 mm against 0.634" in flat
    assert "0.284 mm from three poses and 0.111 mm" in flat


def test_the_encoder_costs_torque_before_it_costs_accuracy():
    from armlab import bench
    rep = bench.encoder_tracking()
    rows = {r["counts"]: r for r in rep["rows"]}
    # the reference loop is not against its limit, which is the only regime where this is about
    # resolution rather than about a saturated drive
    assert rows[None]["peak_torque_usage"] < 0.6, rows[None]
    # a 12-bit encoder leaves the error where it was and raises the torque the loop asks for
    assert abs(rows[4096]["peak_tool_error_mm"] - rows[None]["peak_tool_error_mm"]) < 0.5
    assert rows[4096]["peak_torque_usage"] > 1.4 * rows[None]["peak_torque_usage"]
    # and only when it is coarse enough to saturate does the error move
    assert rows[1024]["peak_torque_usage"] >= 0.99
    assert rows[1024]["peak_tool_error_mm"] > 1.05 * rows[None]["peak_tool_error_mm"]


def test_the_encoder_knob_leaves_the_committed_loop_numbers_alone():
    from armlab import bench, control
    rep = control.gain_sweep(*bench.SENSITIVITY_MOVE, bandwidths=(10.0, 40.0), payload_kg=1.2)
    by = {(r["bandwidth_hz"], r["law"]): r for r in rep["rows"]}
    # the message carries the value that was produced, not only the one that was expected: this
    # assertion is the one place where a machine that integrates the loop differently shows up
    got = {(k[0], k[1]): by[k]["peak_tool_error_mm"] for k in by}
    # The computed-torque rows come out bit-identical on every machine tried, so they are held to a
    # hundredth of a millimetre. The pd+gravity rows do not: the loop saturates, so a last-bit
    # difference in the integration moves the peak by about 0.03% - 139.602 mm here, 139.635 mm on a
    # CI runner. Holding them to 0.01 mm asserted a reproducibility this simulation does not have,
    # which is the same mistake as committing a wall-clock number. The tolerance is the part that
    # is real; the README says so in the Limits.
    assert abs(by[(10.0, "pd_gravity")]["peak_tool_error_mm"] - 139.60) < 0.1, got
    assert abs(by[(10.0, "computed_torque")]["peak_tool_error_mm"] - 0.08) < 0.01, got
    assert abs(by[(40.0, "pd_gravity")]["peak_tool_error_mm"] - 111.31) < 0.1, got
    assert abs(by[(40.0, "computed_torque")]["peak_tool_error_mm"] - 0.02) < 0.01, got


def test_the_readme_quotes_the_encoder_table():
    from armlab import bench
    text = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                             "README.md")).read()
    assert bench.encoder_tracking_markdown(bench.encoder_tracking()) in text
    flat = " ".join(text.split())
    assert "34.54 mm against 34.50 mm" in flat
    assert "39.11 mm, 13% worse" in flat


def test_the_clearance_bound_is_never_violated_by_a_dense_sampling():
    """The bound's whole claim: no pose between two samples can be closer than it says."""
    import numpy as np
    from armlab import collision, path
    qs = path.line(np.array([0.3, -0.4, 0.9, 0.0, 0.6, 0.0]),
                   np.array([0.8, 0.2, 1.3, 0.5, 1.0, 0.4]))
    rep = collision.path_clearance_bound(qs)
    # ten times as many poses, all of them between the ones the bound saw
    dense = path.line(np.array([0.3, -0.4, 0.9, 0.0, 0.6, 0.0]),
                      np.array([0.8, 0.2, 1.3, 0.5, 1.0, 0.4]), n=1001)
    dense_min = min(collision.worst(q)[1] for q in dense)
    assert dense_min >= rep["guaranteed_min_m"] - 1e-12, (dense_min, rep["guaranteed_min_m"])
    # and it is not vacuous: the guarantee is positive and below the sampled minimum
    assert 0.0 < rep["guaranteed_min_m"] < rep["sampled_min_m"]


def test_the_clearance_bound_scales_with_the_step_taken():
    import numpy as np
    from armlab import collision, path
    p0 = np.array([0.3, -0.4, 0.9, 0.0, 0.6, 0.0])
    p1 = np.array([0.8, 0.2, 1.3, 0.5, 1.0, 0.4])
    coarse = collision.path_clearance_bound(path.line(p0, p1, n=11))
    fine = collision.path_clearance_bound(path.line(p0, p1, n=101))
    # ten times the samples, a tenth of the per-interval bound
    assert coarse["worst_interval_bound_m"] > 5.0 * fine["worst_interval_bound_m"]
    assert fine["guaranteed_min_m"] > coarse["guaranteed_min_m"]


def test_the_sensitivity_is_the_chain_length_doubled():
    import numpy as np
    from armlab import collision, robot
    R = collision.clearance_sensitivity()
    assert R[0] == 2.0 * (robot.L1 + robot.L2 + robot.L3 + robot.L6 + np.max(collision.RADII))
    assert R[5] == 2.0 * (robot.L6 + np.max(collision.RADII))
    assert np.all(np.diff(R[:4]) < 0.0)          # each joint carries less of the chain than the one below
    assert np.all(np.diff(R) <= 0.0)             # and the three wrist joints carry the tool stub only


def test_the_readme_quotes_the_bound():
    from armlab import collision, path
    import numpy as np
    text = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                             "README.md")).read()
    qs = path.line(np.array([0.3, -0.4, 0.9, 0.0, 0.6, 0.0]),
                   np.array([0.8, 0.2, 1.3, 0.5, 1.0, 0.4]))
    md = collision.path_clearance_bound_markdown(collision.path_clearance_bound(qs))
    assert md in text
    flat = " ".join(text.split())
    assert "guaranteed to keep is 42.0 mm" in flat


def test_one_link_at_a_time_adds_up_to_the_uniform_scale():
    """The claim the section makes: at a fixed trajectory the torque is linear in the masses."""
    from armlab import bench
    rep = bench.mass_pattern_case()
    singles = [r for r in rep["rows"] if r["link"] != 0 and r["scale"] > 1.0]
    uniform = next(r for r in rep["rows"] if r["link"] == 0 and r["scale"] > 1.0)
    total = sum(r["usage_delta_pct"] for r in singles)
    assert abs(total - uniform["usage_delta_pct"]) < 0.05, (total, uniform["usage_delta_pct"])
    # and it is not vacuous: the shares differ, and one of them is zero
    shares = sorted(r["usage_delta_pct"] for r in singles)
    assert shares[0] < 0.01 and shares[-1] > 15.0, shares


def test_the_base_link_mass_cannot_change_the_answer():
    from armlab import bench
    rows = [r for r in bench.mass_pattern_case()["rows"] if r["link"] == 1]
    assert all(abs(r["usage_delta_pct"]) < 0.01 for r in rows), rows


def test_the_readme_quotes_the_mass_pattern_table():
    from armlab import bench
    text = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                             "README.md")).read()
    for line in bench.mass_pattern_markdown(bench.mass_pattern_case()).splitlines():
        if line.startswith("|"):
            assert line in text, line


def test_a_bundle_over_a_group_costs_the_spread_and_not_the_sum():
    # the physical control: turning the whole group together consumes no cable at all
    together = np.zeros(6)
    together[3:6] = 0.4
    apart = np.zeros(6)
    apart[3] = 0.4
    apart[4] = 0.2
    r = cable.LOOP_RADIUS
    same = cable.bundle_length(together, (3, 4, 5))
    split = cable.bundle_length(apart, (3, 4, 5))
    assert abs(same - cable.BASE_RUN) < 1e-12, same
    assert split > same, (same, split)


def test_the_bundle_volume_falls_with_every_joint_it_spans():
    small = cable.bundle_volume(0.05, (4, 5))
    middle = cable.bundle_volume(0.05, (3, 4, 5))
    big = cable.bundle_volume(0.05, (2, 3, 4, 5))
    assert small > 5.0 * middle > 25.0 * big, (small, middle, big)


def test_the_per_joint_reach_is_the_optimistic_half_of_the_answer():
    # the joint-space measure has to be no larger than the product of the marginal shares, or the two
    # columns are not measuring the same constraint
    rep = cable.bundle_sweep(slacks=(0.05,), groups=((3, 4, 5),))
    row = rep["rows"][0]
    assert row["volume"] <= float(np.prod(row["shares"])) + 1e-9, row


def test_the_readme_quotes_the_bundle_table():
    text = " ".join(open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                      "README.md")).read().split())
    for line in cable.bundle_markdown(cable.bundle_sweep()).splitlines():
        assert " ".join(line.split()) in text, line


# the shape of the motor curve, at the same stall and no-load endpoints
_MOTOR_SHAPE = {}


def _motor_shape():
    if "rows" not in _MOTOR_SHAPE:
        q0 = np.array([0.0, -0.6, 1.2, 0.0, 0.6, 0.0])
        q1 = np.array([0.6, 0.3, 0.6, 0.6, -0.3, 1.0])
        _MOTOR_SHAPE["rows"] = dynamics.motor_shape_sweep(q0, q1)
    return _MOTOR_SHAPE["rows"]


def test_the_straight_line_is_not_the_most_favourable_curve():
    rows = {r["corner_frac"]: r for r in _motor_shape()}
    assert rows[0.4]["scale"] < rows[None]["scale"], (rows[0.4], rows[None])


def test_a_low_corner_is_worse_than_the_line_which_is_the_other_direction():
    rows = {r["corner_frac"]: r for r in _motor_shape()}
    assert rows[0.2]["scale"] > rows[None]["scale"], (rows[0.2], rows[None])


def test_a_corner_at_no_load_is_the_flat_curve_and_fits_at_the_speed_limited_time():
    rows = {r["corner_frac"]: r for r in _motor_shape()}
    assert rows[1.0]["scale"] == 1.0 and rows[0.8]["scale"] == 1.0, rows[1.0]


def test_the_readme_quotes_the_motor_shape_table():
    text = " ".join(open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                      "README.md")).read().split())
    for line in dynamics.motor_shape_markdown(_motor_shape()).splitlines():
        assert " ".join(line.split()) in text, line


def test_the_derivative_filter_is_off_by_default():
    from armlab import bench
    q0, q1 = bench.SENSITIVITY_MOVE
    ts = dynamics.time_scale_for_torque(q0, q1, payload_kg=0.0, samples=51)["scale"]
    a = control.track(q0, q1, bandwidth_hz=bench.ENCODER_BANDWIDTH_HZ, law="pd_gravity",
                      time_scale=ts, encoder_counts=4096)
    b = control.track(q0, q1, bandwidth_hz=bench.ENCODER_BANDWIDTH_HZ, law="pd_gravity",
                      time_scale=ts, encoder_counts=4096, derivative_filter_s=0.0)
    assert a["peak_tool_error_mm"] == b["peak_tool_error_mm"]
    assert a["peak_torque_usage"] == b["peak_torque_usage"]


def test_the_derivative_filter_buys_back_the_torque_the_staircase_costs():
    from armlab import bench
    rep = bench.encoder_filter()
    torques = [r["peak_torque_usage"] for r in rep["rows"]]
    assert torques == sorted(torques, reverse=True), torques
    assert rep["rows"][0]["peak_torque_usage"] > 1.5 * rep["exact"]["peak_torque_usage"]
    assert rep["rows"][-1]["peak_torque_usage"] < 1.15 * rep["exact"]["peak_torque_usage"]


def test_the_error_falls_with_the_filter_too_which_is_not_what_was_expected():
    from armlab import bench
    rep = bench.encoder_filter()
    errs = [r["peak_tool_error_mm"] for r in rep["rows"]]
    assert errs == sorted(errs, reverse=True), errs
    assert rep["rows"][-1]["peak_tool_error_mm"] < rep["exact"]["peak_tool_error_mm"]


def test_less_damping_is_worse_so_the_error_gain_is_not_a_damping_change():
    from armlab import bench
    rows = bench.encoder_damping_control()
    assert all(a["exact_peak_mm"] < b["exact_peak_mm"] for a, b in zip(rows, rows[1:])), rows
    assert all(a["encoder_peak_mm"] < b["encoder_peak_mm"] for a, b in zip(rows, rows[1:])), rows


def test_the_joint_spring_is_proportional_to_the_compliance_and_to_nothing_else():
    """A joint is a spring: the error is tau / K through the Jacobian, and it is not noise."""
    rows = bench.joint_compliance_case()
    by = {r["stiffness_nm_per_rad"]: r for r in rows}
    # 1/K: ten times the stiffness is a tenth of the error, to the pose the worst point moves to
    assert abs(by[1000.0]["tool_error_mm"] / by[10000.0]["tool_error_mm"] - 10.0) < 0.2
    # an infinitely stiff joint moves the tool nowhere
    stiff = bench.joint_compliance_case(stiffnesses=(1e13,))[0]
    assert stiff["tool_error_mm"] < 1e-9
    # the mechanism, at one pose: the tool moves by the deflection and by nothing else, so doubling
    # the torque doubles the move and a joint that carries no load moves the tool not at all
    q = np.array([0.2, -0.3, 0.4, 0.1, -0.2, 0.3])
    tau = np.array([0.1, -4.0, 3.0, 0.4, 0.2, 0.1])
    k = 500.0

    def moved(t):
        return np.linalg.norm(rb.forward(q + t / k)[:3, 3] - rb.forward(q)[:3, 3])

    assert abs(moved(2.0 * tau) / moved(tau) - 2.0) < 1e-3
    # and a joint carrying nothing moves the tool nowhere
    assert moved(np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])) < 1e-12
    # and the resonance the section quotes is sqrt(K / M) on the inertia the model already has
    for r in rows[:2]:
        inertia = np.diag(dynamics.inertia_matrix(np.zeros(6)))[r["joint"] - 1]
        assert r["natural_hz"] > 0.0 and inertia > 0.0
    text = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                             "README.md")).read()
    for line in bench.joint_compliance_markdown(rows).splitlines():
        if line.startswith("|"):
            assert line in text, line


def test_the_readme_quotes_the_filter_tables():
    from armlab import bench
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with open(os.path.join(here, "README.md")) as fh:
        text = fh.read()
    for line in bench.encoder_filter_markdown(bench.encoder_filter()).splitlines():
        if line.startswith("|"):
            assert " ".join(line.split()) in text, line
    for line in bench.encoder_damping_markdown(bench.encoder_damping_control()).splitlines():
        if line.startswith("|"):
            assert " ".join(line.split()) in text, line


def test_interpolation_buys_the_torque_back_and_leaves_the_error_alone():
    from armlab import bench
    rep = bench.encoder_interpolation()
    rows = rep["rows"]
    # the resolution goes up by the factor, and the torque ask comes down with it
    assert [r["counts"] for r in rows] == [4096, 16384, 65536]
    assert rows[0]["torque_vs_exact"] > 1.6
    assert rows[1]["torque_vs_exact"] < 1.2
    assert rows[2]["torque_vs_exact"] < 1.05
    assert all(b["torque_vs_exact"] < a["torque_vs_exact"] for a, b in zip(rows, rows[1:]))
    # and the error does not move: it was never the resolution's to begin with
    assert max(abs(r["peak_tool_error_mm"] - rep["exact"]["peak_tool_error_mm"]) for r in rows) < 0.2


def test_the_readme_quotes_the_interpolation_table():
    from armlab import bench
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with open(os.path.join(here, "README.md")) as fh:
        text = fh.read()
    for line in bench.encoder_interpolation_markdown(bench.encoder_interpolation()).splitlines():
        if line.startswith("|"):
            assert " ".join(line.split()) in text, line


def test_a_stiffness_past_the_knee_of_one_is_the_linear_joint():
    # the control: with the whole stiffness left past the knee the model is the one the file already has
    for t in (1.0, 20.0, 40.0, 500.0):
        assert abs(bench.softened_deflection_rad(t, 1000.0, 20.0, 1.0) - t / 1000.0) < 1e-15


def test_the_deflection_is_continuous_at_the_knee():
    knee = 20.0
    below = bench.softened_deflection_rad(knee - 1e-9, 1000.0, knee, 0.5)
    at = bench.softened_deflection_rad(knee, 1000.0, knee, 0.5)
    assert abs(at - knee / 1000.0) < 1e-15
    assert abs(at - below) < 1e-9


def test_past_the_knee_the_deflection_follows_the_soft_slope():
    k, knee, ratio = 1000.0, 20.0, 0.25
    want = (knee + (60.0 - knee) / ratio) / k
    assert abs(bench.softened_deflection_rad(60.0, k, knee, ratio) - want) < 1e-15
    # and the slope past the knee is 1/(k*ratio), four times the linear one
    d = bench.softened_deflection_rad(60.0, k, knee, ratio) - bench.softened_deflection_rad(59.0, k, knee, ratio)
    assert abs(d - 1.0 / (k * ratio)) < 1e-12


def test_a_softer_joint_deflects_more_at_every_torque_past_the_knee():
    rows = bench.softening_compliance_rows()
    for r in rows:
        if r["ratio"] >= 1.0:
            assert abs(r["soft_rad"] - r["linear_rad"]) < 1e-15, r
        elif r["torque_nm"] <= 20.0:
            assert abs(r["soft_rad"] - r["linear_rad"]) < 1e-15, r
        else:
            assert r["soft_rad"] > r["linear_rad"], r
            assert r["extra_pct"] > 0.0, r


def test_the_softening_refuses_a_ratio_or_knee_it_cannot_use():
    for bad in ((0.0, 20.0, 0.5), (1000.0, 0.0, 0.5), (1000.0, 20.0, 0.0), (1000.0, 20.0, 1.5)):
        try:
            bench.softened_deflection_rad(10.0, bad[0], bad[1], bad[2])
        except ValueError:
            continue
        raise AssertionError("accepted %r" % (bad,))


def test_a_stiffness_ripple_swings_the_deflection_by_its_closed_form():
    rows = bench.stiffness_ripple_rows(ripples=(0.0, 0.2))
    assert rows[0]["swing_pct"] == 0.0
    want = 100.0 * (1.0 / (1.0 - 0.2) - 1.0 / (1.0 + 0.2))
    assert abs(rows[1]["swing_pct"] - want) < 1e-9, (rows[1]["swing_pct"], want)
    assert rows[1]["max_mrad"] > rows[1]["nominal_mrad"] > rows[1]["min_mrad"]


def test_the_swing_grows_with_the_ripple_and_the_nominal_does_not_move():
    rows = bench.stiffness_ripple_rows()
    assert all(b["swing_mrad"] > a["swing_mrad"] for a, b in zip(rows, rows[1:]))
    assert all(abs(r["nominal_mrad"] - rows[0]["nominal_mrad"]) < 1e-12 for r in rows)


def test_the_readme_quotes_the_ripple_table():
    rows = bench.stiffness_ripple_rows()
    block = open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                              "README.md")).read()
    for line in bench.stiffness_ripple_markdown(rows).splitlines():
        assert line in block, line


def test_the_readme_quotes_the_softening_table():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    text = open(os.path.join(root, "README.md")).read()
    block = text[text.index("| stiffness past the knee |"):]
    block = block[:block.index("<!-- softening:end -->")]
    for r in bench.softening_compliance_rows():
        want = ["%.0f%%" % (100.0 * r["ratio"]), "%.0f N m" % r["torque_nm"],
                "%.4f mrad" % (1000.0 * r["linear_rad"]), "%.4f mrad" % (1000.0 * r["soft_rad"]),
                "%+.1f%%" % r["extra_pct"]]
        assert " | ".join(want) in block, want


def test_the_park_trip_in_seconds_reverses_the_radian_ranking():
    """The section's finding: the shorter trip in radians is the slower one in seconds."""
    from armlab import thermal
    r = thermal.park_search(payload_kg=3.0, n=4000, seed=0)
    tasks = [(0.35, 0.10, 0.15), (0.30, -0.15, 0.25)]
    first = thermal.park_travel_time(r["best"]["pose"], tasks[0])
    first_zero = thermal.park_travel_time([0.0] * 6, tasks[0])
    # the reversal: fewer radians, more seconds
    assert first["travel_rad"] < first_zero["travel_rad"], (first, first_zero)
    assert first["duration_s"] > first_zero["duration_s"], (first, first_zero)
    # and on the second pick it is slower both ways, which is not a reversal but the same mechanism
    second = thermal.park_travel_time(r["best"]["pose"], tasks[1])
    second_zero = thermal.park_travel_time([0.0] * 6, tasks[1])
    assert second["travel_rad"] > second_zero["travel_rad"], (second, second_zero)
    assert second["duration_s"] > second_zero["duration_s"], (second, second_zero)
    assert second["binding_joint"] == 0 and second_zero["binding_joint"] == 5


def test_the_seconds_come_from_the_timing_model_and_not_from_the_angle_sum():
    from armlab import thermal, timing
    r = thermal.park_search(payload_kg=3.0, n=4000, seed=0)
    t_xyz = (0.30, -0.15, 0.25)
    trip = thermal.park_travel_time(r["best"]["pose"], t_xyz)
    mv = timing.move(np.asarray(r["best"]["pose"], dtype=float),
                     np.asarray(trip["task_pose"], dtype=float))
    assert abs(trip["duration_s"] - mv["duration_s"]) < 1e-12
    assert trip["binding_joint"] == mv["binding_joint"]
    # and the radian sum alone would not have picked that joint: it is not the largest single move
    dq = np.abs(np.asarray(trip["task_pose"], float) - np.asarray(r["best"]["pose"], float))
    assert int(np.argmax(dq)) != trip["binding_joint"] or dq[trip["binding_joint"]] < dq.sum()


def test_the_readme_quotes_the_park_time_table():
    from armlab import thermal
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    text = open(os.path.join(root, "README.md")).read()
    r = thermal.park_search(payload_kg=3.0, n=4000, seed=0)
    tasks = [(0.35, 0.10, 0.15), (0.30, -0.15, 0.25)]
    rows = [{"task_xyz": list(t_xyz),
             "cheapest": thermal.park_travel_time(r["best"]["pose"], t_xyz),
             "zero": thermal.park_travel_time([0.0] * 6, t_xyz)} for t_xyz in tasks]
    for line in thermal.park_time_markdown(rows).splitlines():
        assert line in text, line


def test_the_plant_carries_the_payload_the_controller_was_not_told_about():
    # the parameter has to reach the plant, or the table is a table of nothing: same reference, same
    # gains, and the only difference is what the plant is carrying
    from armlab import bench, control
    q0, q1 = bench.SENSITIVITY_MOVE
    told = control.track(q0, q1, bandwidth_hz=2.0, law="computed_torque", payload_kg=0.5,
                         plant_payload_kg=0.5, time_scale=1.0)
    blind = control.track(q0, q1, bandwidth_hz=2.0, law="computed_torque", payload_kg=0.0,
                          plant_payload_kg=0.5, time_scale=1.0)
    assert blind["final_tool_error_mm"] > 10.0 * told["final_tool_error_mm"]
    # and the default is still the plant the controller thinks it has
    plain = control.track(q0, q1, bandwidth_hz=2.0, law="computed_torque", payload_kg=0.5,
                          time_scale=1.0)
    assert abs(plain["peak_tool_error_mm"] - told["peak_tool_error_mm"]) < 1e-12


def test_what_not_knowing_a_payload_costs_is_the_difference_between_the_two_runs():
    from armlab import bench
    r = bench.payload_mismatch(payloads=(0.5,), laws=("computed_torque",))
    row = r["rows"][0]
    assert abs(row["price_mm"] - (row["blind_peak_mm"] - row["known_peak_mm"])) < 1e-9
    # the claim the README makes: half a kilo the model never heard about is tens of millimetres at
    # the tool, not microns, and the loop is not saturated while it happens
    assert 50.0 < row["price_mm"] < 120.0
    assert row["blind_torque"] < 1.0


def test_the_readme_quotes_the_payload_mismatch_table():
    from armlab import bench
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    text = open(os.path.join(root, "README.md")).read()
    for line in bench.payload_mismatch_markdown(bench.payload_mismatch()).splitlines():
        assert line in text, line


def test_the_duty_floor_is_the_thermal_section_s_own_number():
    """The control that ties the new table to the one above: at no payload the timed RMS is the same
    number the thermal section publishes for this move, and the floor is measured, not argued."""
    import numpy as np
    from armlab import thermal
    q0 = np.zeros(6)
    q1 = np.array([0.6, -0.5, 0.7, 0.4, -0.3, 0.5])
    rows = thermal.duty_floor_rows(q0, q1, payloads=(0.0, 1.5, 2.0))
    assert abs(100.0 * rows[0]["rms_timed"] - 38.0) < 0.6, rows[0]["rms_timed"]
    # the floor is below the timed RMS at every payload: gravity is not free, but it is not the move
    assert all(r["rms_held"] < r["rms_timed"] for r in rows), [r["rms_held"] for r in rows]
    # and at 1.5 kg and above no duty cycle reaches continuity, whatever the speed
    assert rows[1]["duty_floor"] < 1.0 and rows[2]["duty_floor"] < 1.0, rows[1]


def test_slowing_the_move_buys_almost_nothing():
    import numpy as np
    from armlab import thermal
    q0 = np.zeros(6)
    q1 = np.array([0.6, -0.5, 0.7, 0.4, -0.3, 0.5])
    rows = thermal.duty_floor_rows(q0, q1, payloads=(0.0, 0.5, 1.0, 1.5, 2.0))
    gains = [r["duty_floor"] / r["duty_timed"] for r in rows]
    assert all(1.0 <= g < 1.25 for g in gains), gains


def test_the_readme_quotes_the_duty_floor_table():
    import numpy as np
    from armlab import thermal
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    readme = open(os.path.join(root, "README.md")).read()
    q0 = np.zeros(6)
    q1 = np.array([0.6, -0.5, 0.7, 0.4, -0.3, 0.5])
    md = thermal.duty_floor_markdown(thermal.duty_floor_rows(q0, q1))
    for line in md.splitlines():
        if line.startswith("|"):
            assert line in readme, line


def test_the_duty_floor_has_converged_in_the_sample_count():
    """The table quotes two decimals, so the integral behind it has to stop moving at that size.

    At the 41 samples the other tables use, the no-payload duty reads 7.109 and at 641 it reads
    7.083: the second decimal is the sample count, not the answer. This holds the default to twice
    its own sample count, which is the check that would have caught the table being quoted from a
    mesh that had not converged.
    """
    import numpy as np
    from armlab import thermal
    q0 = np.zeros(6)
    q1 = np.array([0.6, -0.5, 0.7, 0.4, -0.3, 0.5])
    one = thermal.duty_floor_rows(q0, q1, payloads=(0.0,))[0]["duty_timed"]
    two = thermal.duty_floor_rows(q0, q1, payloads=(0.0,), samples=1282)[0]["duty_timed"]
    assert abs(one - two) / two < 5e-4, (one, two)


def test_the_demo_page_is_the_one_build_demo_writes():
    # build_demo reads results/bench.json, and that file has the wall-clock numbers stripped, so a
    # placeholder filled from one of them fails the build rather than printing a stale page. This is
    # the check that says so: no marker left in the page, and the one number it takes from the
    # committed results is the band the strip keeps.
    import json
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    page = open(os.path.join(root, "demo", "index.html")).read()
    for marker in ("__ENGINE__", "__N__", "__POS__", "__ROT__", "__SPEEDUP__", "__MS__"):
        assert marker not in page, marker
    b = json.load(open(os.path.join(root, "results", "bench.json")))
    assert b["timing"]["speedup_band"] in page



def test_the_spherical_closed_form_is_exact_with_no_offset():
    """The control: at zero offset every pose is answered and answered exactly."""
    from armlab import bench, ik, robot
    for pose in bench.OFFSET_WRIST_POSES:
        T = robot.forward(np.array(pose, dtype=float))
        sols = ik.analytic(T)
        assert len(sols) == 8, len(sols)
        for s in sols:
            assert np.linalg.norm(robot.forward(np.array(s))[:3, 3] - T[:3, 3]) < 1e-9


def test_an_offset_wrist_is_wrong_by_exactly_the_offset():
    """The finding: the closed form places the wrist centre and loses the tool by exactly d."""
    from armlab import bench, ik, robot
    for offset in (0.002, 0.005, 0.010):
        for pose in bench.OFFSET_WRIST_POSES:
            T = robot.forward(np.array(pose, dtype=float), offset)
            sols = ik.analytic(T)
            assert sols, (offset, pose)
            errs = [np.linalg.norm(robot.forward(np.array(s), offset)[:3, 3] - T[:3, 3])
                    for s in sols]
            assert abs(min(errs) - offset) < 1e-9, (offset, min(errs))


def test_the_closed_form_stops_answering_at_a_large_enough_offset():
    """Past the threshold it returns nothing on some poses, which is a failure a caller must check."""
    from armlab import bench, ik, robot
    rows = bench.offset_wrist_rows()
    assert all(r["solved_of"] == "3/3" for r in rows[:4]), [r["solved_of"] for r in rows[:4]]
    assert any(r["solved_of"] != "3/3" for r in rows), [r["solved_of"] for r in rows]
    assert not ik.analytic(robot.forward(np.array(bench.OFFSET_WRIST_POSES[2], dtype=float), 0.020))

if __name__ == "__main__":
    main()
