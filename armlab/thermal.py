"""What a joint limit does not say: how often the move can be repeated.

Every torque number in this repository is checked against a flat joint limit, and a flat limit is
read as if it were there forever. A winding is not a torque source: copper loss heats it, the heat
leaves through a thermal resistance, and what a drive can do continuously is set by the temperature
it settles at, not by the torque it can reach for a second. This is the one limit the rest of the
package leaves out.

Both constants are assumed and both are stated, because the point of the module is the shape of the
answer rather than its absolute temperature: the joint torque limit is read as the **continuous**
rating, so holding it forever is exactly what reaches ``RATED_RISE_K``, and the winding's time
constant is ``TAU_THERMAL_S``. Copper loss goes as torque squared, so the first-order model is

    d(theta)/dt = (u^2 * RATED_RISE_K - theta) / TAU_THERMAL_S

with ``u`` the torque as a fraction of the joint's own limit. Two consequences fall out of that
equation and both are checked in the tests: the temperature a repeated move settles at depends on
the *mean square* of the torque and not on its peak, so the continuous rating is an RMS criterion;
and the peak of a move can be far above the limit while the RMS is not, which is the whole reason a
drive can do a short move it could not hold.
"""
import textwrap

import numpy as np

from . import collision, dynamics

#: the winding's temperature rise at the joint's own torque limit, K. Assumed: the limit is read as
#: the continuous rating, so holding the limit forever is what reaches this rise.
RATED_RISE_K = 100.0

#: thermal time constant of a small joint's winding, s. Assumed, and it is the number that decides
#: how much a burst buys: a move shorter than this is nearly adiabatic.
TAU_THERMAL_S = 60.0

#: rise at which the winding is at its insulation class limit and the drive has to back off, K
MAX_RISE_K = 130.0

#: duty cycles to report, as the fraction of wall-clock time the move runs
DUTIES = (1.0, 0.5, 0.25)


def _u2_profile(taus, limits):
    """Torque squared as a fraction of the limit, per sample, per joint."""
    a = np.asarray(taus, dtype=float) / np.asarray(limits, dtype=float)
    return a ** 2


def duty_floor_rows(q0, q1, payloads=(0.0, 0.5, 1.0, 1.5, 2.0), limits=None, samples=641,
                    vmax=None, amax=None):
    """Whether slowing the move can buy a duty cycle at all, and where the floor is.

    The Limits say "there is still no thermal limit in the dynamics itself - `thermal` prices it
    separately". The thermal section answers how often this move may run; the planner's question is
    the other direction, how slow the move has to be to run at the duty the task needs. The answer is
    usually *it cannot be made slow enough*, and the reason is in the torque's two halves: the
    inertial part falls as the square of the speed and the gravity part does not fall at all. A move
    run arbitrarily slowly still holds the payload up, so the mean square has a floor and the duty
    cycle has a ceiling that no amount of slowing reaches.

    The holding floor is measured rather than argued: the same trajectory run at a speed so low the
    inertial torque is nothing, which leaves the gravity torque on its own. The control is the first
    row's timed RMS, which has to be the thermal section's own number for this move at no payload.

    ``samples`` is 641 rather than the 41 the other tables use because the duty is an integral of a
    torque profile with kinks in it, and at 41 points it has not converged: the no-payload duty reads
    7.109 at 41, 7.095 at 81, 7.088 at 161, 7.085 at 321, 7.083 at 641 and 7.083 at 1281. Two decimal
    places is what the table quotes and 641 is where the second of them stops moving; a check holds
    the value at twice the sample count to 0.05%, which is what makes the quoted number a number the
    code produces rather than a number this machine produced.
    """
    from . import timing
    vmax = timing.VMAX if vmax is None else np.asarray(vmax, dtype=float)
    amax = timing.AMAX if amax is None else np.asarray(amax, dtype=float)
    rows = []
    for payload in payloads:
        timed = dynamics.torque_along_move(q0, q1, samples=samples, payload_kg=payload,
                                           limits=limits, vmax=vmax, amax=amax)
        held = dynamics.torque_along_move(q0, q1, samples=samples, payload_kg=payload,
                                          limits=limits, vmax=vmax / 1e6, amax=amax / 1e12)
        lim = np.asarray(timed["limits"], dtype=float)

        def _worst_rms(rep):
            # the same aggregation `move_thermal` uses: mean square per joint over the move, root,
            # then the worst joint - so the two sections cannot quote different numbers for one move
            ts = np.array([x["t"] for x in rep["samples"]], dtype=float)
            taus = np.array([x["torque"] for x in rep["samples"]], dtype=float)
            u2 = _u2_profile(taus, lim)
            span = float(ts[-1] - ts[0])
            mean_sq = np.trapz(u2, ts, axis=0) / span if span > 0 else np.mean(u2, axis=0)
            return float(np.max(np.sqrt(mean_sq)))

        rms_timed = _worst_rms(timed)
        rms_held = _worst_rms(held)
        u2_timed = rms_timed ** 2
        u2_held = rms_held ** 2
        peak = float(np.max(np.abs(np.array([x["torque"] for x in timed["samples"]], dtype=float))
                            / lim))
        rows.append({"payload_kg": payload, "rms_timed": u2_timed ** 0.5,
                     "rms_held": u2_held ** 0.5, "peak_timed": peak,
                     "duty_timed": 1.0 / u2_timed, "duty_floor": 1.0 / u2_held,
                     "settled_k": u2_timed * RATED_RISE_K})
    return rows


def duty_floor_markdown(rows) -> str:
    import textwrap
    out = ["| payload | RMS at the timed move | peak | duty it allows | RMS holding it still | the duty that floor allows | what slowing the move buys |",
           "| ---: | ---: | ---: | ---: | ---: | ---: | --- |"]
    for r in rows:
        gain = r["duty_floor"] / r["duty_timed"]
        out.append("| %.1f kg | %.0f%% | %.0f%% | %.2f | %.0f%% | %.2f | %s |" % (
            r["payload_kg"], 100.0 * r["rms_timed"], 100.0 * r["peak_timed"], r["duty_timed"],
            100.0 * r["rms_held"], r["duty_floor"],
            "%.1fx" % gain if gain > 1.05 else "nothing"))
    out.append("")
    first, last = rows[0], rows[-1]
    out.append(textwrap.fill(
        "The first row is the control: at no payload the timed move's RMS is %.0f%%, which is the "
        "thermal section's own number for this move, and it allows a duty of %.2f - the move is not "
        "the problem. Slowing the move helps only where the acceleration is what breaks the limit. It "
        "is not, at any payload in this table: holding the arm and its load still is %.0f%% of the "
        "joint limit at no payload and %.0f%% at %.1f kg, so the duty a very slow move allows is "
        "%.2f at %.1f kg against %.2f for the timed one - the planner can buy %.1f times the duty by "
        "making the move infinitely slow, and no more. That is the thermal limit the dynamics cannot "
        "have: a payload the arm can only just hold has no duty cycle that makes it continuous, "
        "because the torque is the weight and the weight does not care how fast the arm moves." % (
            first["rms_timed"] * 100.0, first["duty_timed"], first["rms_held"] * 100.0,
            last["rms_held"] * 100.0, last["payload_kg"], last["duty_floor"], last["payload_kg"],
            last["duty_timed"], last["duty_floor"] / last["duty_timed"]), width=92))
    return "\n".join(out)


def move_thermal(q0, q1, samples=101, payload_kg=0.0, limits=None, duties=DUTIES,
                 tau_thermal_s=TAU_THERMAL_S, rated_rise_k=RATED_RISE_K,
                 max_rise_k=MAX_RISE_K, dt=0.02, horizons=10.0, hold_pose=None, hold_s=0.0):
    """A repeated move: peak and RMS usage, the duty cycle it may run at, and where it settles.

    ``horizons`` is how many thermal time constants to integrate for, so the last number in each
    row is a settled temperature and not a transient.

    ``hold_pose`` and ``hold_s`` add a dwell to the cycle: the arm stops at that pose for that long
    between moves, holding the payload against gravity. That is not free, which is why the parameters
    exist - a pose held under load draws current that produces no motion and no work, and the first
    version of this module charged nothing for it, so a pick-and-place that dwells looked cooler than
    a move-only cycle at the same payload.
    """
    rep = dynamics.torque_along_move(q0, q1, samples=samples, payload_kg=payload_kg, limits=limits)
    limits = np.asarray(rep["limits"], dtype=float)
    ts = np.array([s["t"] for s in rep["samples"]], dtype=float)
    taus = np.array([s["torque"] for s in rep["samples"]], dtype=float)
    u2 = _u2_profile(taus, limits)
    t_cycle = float(rep["duration_s"])
    if hold_pose is not None and hold_s > 0.0:
        # the dwell is one more segment of the cycle: the gravity torque at the held pose, constant
        # for hold_s seconds. The payload does not help here - it is the load being held.
        hold_tau = dynamics.gravity_torque(np.asarray(hold_pose, dtype=float), payload_kg=payload_kg)
        hold_u2 = _u2_profile([hold_tau], limits)[0]
        ts = np.concatenate([ts, [ts[-1] + hold_s]])
        u2 = np.vstack([u2, hold_u2])
        t_cycle = t_cycle + hold_s
    t_move = t_cycle
    peak_usage = np.max(np.abs(taus), axis=0) / limits
    # the mean square is over the whole cycle, dwell included and weighted by its duration: with a
    # dwell at a lower torque than the move's own RMS the cycle is cooler than the move alone, and
    # taking the average over the move samples would miss that entirely
    span = float(ts[-1] - ts[0])
    mean_sq = (np.trapz(u2, ts, axis=0) / span) if span > 0 else np.mean(u2, axis=0)
    rms_usage = np.sqrt(mean_sq)
    # the duty cycle whose mean-square torque is exactly the continuous rating
    worst_rms = float(np.max(rms_usage))
    duty_allowed = 1.0 / (worst_rms ** 2) if worst_rms > 0 else float("inf")
    rows = []
    for duty in duties:
        period = t_move / duty if duty > 0 else float("inf")
        n = int(horizons * tau_thermal_s / dt)
        t = np.arange(n) * dt
        phase = np.mod(t, period) if np.isfinite(period) else np.full(n, np.inf)
        # inside the move the torque is the move's; outside it the joint is holding, which this
        # model charges nothing for, so the dwell is free - the assumption is named in the README
        drive = np.where(phase <= t_move, np.interp(phase, ts, np.ones_like(ts)), 0.0)
        u2_t = np.empty((n, u2.shape[1]))
        for j in range(u2.shape[1]):
            u2_t[:, j] = np.interp(phase, ts, u2[:, j], right=0.0) * drive
        theta = np.zeros(u2.shape[1])
        crossed = np.full(u2.shape[1], np.inf)
        for i in range(n):
            theta = theta + dt * (u2_t[i] * rated_rise_k - theta) / tau_thermal_s
            if np.isfinite(period):
                for j in np.where((crossed == np.inf) & (theta > max_rise_k))[0]:
                    crossed[j] = t[i]
        rows.append({"duty": duty, "period_s": period,
                     "settled_rise_k": theta.tolist(),
                     "crossed_at_s": [None if not np.isfinite(c) else float(c) for c in crossed],
                     "repeats_to_limit": [None if not np.isfinite(c) else float(c / period)
                                          if np.isfinite(period) else None for c in crossed]})
    return {"duration_s": t_move, "hold_s": float(hold_s), "limits": limits.tolist(),
            "peak_usage": peak_usage.tolist(), "rms_usage": rms_usage.tolist(),
            "duty_allowed": float(duty_allowed), "worst_joint": int(np.argmax(rms_usage)),
            "rows": rows, "tau_thermal_s": tau_thermal_s, "rated_rise_k": rated_rise_k,
            "max_rise_k": max_rise_k, "samples": rep["samples"]}


#: poses to sample when looking for a place to park, so the answer is reproducible from the seed
PARK_SAMPLES = 4000


#: how close to the wrist singularity counts as on it, rad. Assumed: 0.2 rad is 11 degrees of wrist
#: pitch, which is a pose a cell can hold and a controller would rather not command.
WRIST_CLEAR_RAD = 0.2


def park_search(payload_kg=1.0, n=PARK_SAMPLES, seed=0, limits=None, margin=0.05,
                check_collision=True, min_manip_frac=0.25, friction_frac=0.0):
    """Where to leave the arm standing, if the winding's heat is what you are saving.

    A held pose draws its gravity torque and nothing else, and that torque depends entirely on the
    pose: the same payload held with the arm stretched costs the shoulder far more than the same
    payload held folded over the base. So "park it anywhere" is not neutral - it is a choice about
    which joint stays hot while the cell waits, and the difference is worth measuring rather than
    assuming. Poses are sampled uniformly inside the joint limits with a margin, and only the gravity
    torque is scored: a park pose also has to be collision free, which this does not check.

    ``friction_frac`` is Coulomb friction in the joints, as a fraction of each joint's torque limit,
    the same convention ``dyn --friction`` uses. It belongs in a park in a way it does not belong in a
    move: the arm is not going anywhere, so every joint's friction is fully engaged and carries its
    share of the gravity torque before the motor has to. What it cannot do is guarantee anything -
    friction breaks away when the arm moves, it depends on temperature and lubrication, and a pose
    whose load sits inside the friction band is a pose the arm is resting in rather than holding.
    The row therefore carries both numbers: what the motor sees with friction, and what it would see
    without.
    """
    from . import robot as rb
    limits = np.asarray(dynamics.TORQUE_LIMITS if limits is None else limits, dtype=float)
    lo = rb.LIMITS[:, 0] + margin
    hi = rb.LIMITS[:, 1] - margin
    rng = np.random.default_rng(seed)
    poses = rng.uniform(lo, hi, size=(n, 6))
    scored = []
    n_free = 0
    for q in poses:
        if check_collision and not collision.free(q, margin=0.02):
            # a pose the arm cannot stand in is not a place to park, however cheap it is to hold:
            # the first version of this scored gravity alone
            continue
        n_free += 1
        manip = float(rb.manipulability(q))
        tau = dynamics.gravity_torque(q, payload_kg=payload_kg)
        usage = np.abs(tau) / limits
        # friction carries up to friction_frac of each limit before the motor has to, and it can only
        # help: a joint already inside its friction band costs nothing to hold
        usage_f = np.maximum(usage - friction_frac, 0.0)
        scored.append((float(np.max(usage_f)), int(np.argmax(usage_f)), q.tolist(), manip,
                       float(np.max(usage))))
    if not scored:
        raise SystemExit("no collision-free pose in %d samples" % n)
    # a park pose also has to be a pose the arm can start a move from, so the sample is cut to those
    # with at least this fraction of the best manipulability found. The fraction is a choice; what it
    # costs is reported beside it.
    n_wrist_all = sum(1 for e in scored if abs(float(e[2][4])) < WRIST_CLEAR_RAD)
    best_manip = max(e[3] for e in scored)
    n_manip = sum(1 for e in scored if e[3] >= min_manip_frac * best_manip)
    scored = [e for e in scored if e[3] >= min_manip_frac * best_manip]
    if not scored:
        raise SystemExit("no collision-free pose in %d samples" % n)
    scored.sort(key=lambda t: t[0])
    zero = dynamics.gravity_torque(np.zeros(6), payload_kg=payload_kg)
    zero_usage = float(np.max(np.abs(zero) / limits))
    zero_manip = float(rb.manipulability(np.zeros(6)))

    def pack(entry, tag):
        u, j, q, manip, u_raw = entry
        return {"tag": tag, "pose": q, "max_usage": u, "worst_joint": j + 1, "manip": manip,
                # |q5| is the distance to the wrist singularity, where axes 4 and 6 line up: at that
                # pose the wrist can hold a load but cannot move the tool sideways at all, so a park
                # there is cheap and useless. The manipulability column already collapses there, but
                # it collapses for the whole arm, so this says which of the two is responsible.
                "wrist_clear": abs(float(q[4])),
                # which way the flange's own z axis points in the world: a park that leaves the tool
                # pointing down is a pose a tool changer or a camera can use, one pointing up is a
                # pose the arm is only resting in. +1 is straight up, -1 straight down.
                "tool_up": float(rb.forward(q)[2, 2]),
                "max_usage_raw": u_raw,
                "duty_allowed": 1.0 / (u ** 2) if u > 0 else float("inf"),
                "duty_allowed_raw": 1.0 / (u_raw ** 2) if u_raw > 0 else float("inf")}

    n_wrist = sum(1 for e in scored if abs(float(e[2][4])) < WRIST_CLEAR_RAD)
    return {"payload_kg": payload_kg, "samples": n, "n_free": n_free,
            "n_wrist_short": n_wrist, "n_wrist_short_all": n_wrist_all,
            "wrist_clear_rad": WRIST_CLEAR_RAD,
            "checked_collision": bool(check_collision), "seed": seed,
            "best": pack(scored[0], "least heat"), "worst": pack(scored[-1], "most heat"),
            "n_manip": n_manip, "min_manip_frac": min_manip_frac, "best_manip": best_manip,
            "friction_frac": float(friction_frac),
            "zero": {"tag": "zero pose", "pose": [0.0] * 6,
                     "max_usage": max(zero_usage - friction_frac, 0.0),
                     "max_usage_raw": zero_usage,
                     "worst_joint": int(np.argmax(np.abs(zero) / limits)) + 1, "manip": zero_manip,
                     "wrist_clear": 0.0, "tool_up": float(rb.forward(np.zeros(6))[2, 2]),
                     "duty_allowed": (1.0 / ((zero_usage - friction_frac) ** 2)
                                      if zero_usage > friction_frac else float("inf")),
                     "duty_allowed_raw": (1.0 / (zero_usage ** 2) if zero_usage > 0
                                          else float("inf"))}}


def park_travel(park_pose, task_xyz, limits=None):
    """How far the joints have to move to get from a park pose to a task pose, in radians.

    The park table scores the heat of holding a pose and says nothing about leaving it. A cheap park
    is not free: the arm still has to get to the part, and a pose folded under the base can be two
    radians from every task the cell has. This solves the task pose with the closed-form IK, seeded
    from the park pose, and adds up the joint travel it would take to get there - the cost the park
    table has been leaving out.

    The task pose is the tool pointing straight down at ``task_xyz``, which is the usual pick
    orientation and a choice this function makes rather than one it measures.
    """
    from . import ik, robot as rb
    # tool z axis down, tool x along world x: a pick from above
    T = np.eye(4)
    T[:3, :3] = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])
    T[:3, 3] = np.asarray(task_xyz, dtype=float)
    sol = ik.solve(T, seed=np.asarray(park_pose, dtype=float))
    if not sol or not sol.get("ok"):
        return {"task_xyz": list(map(float, task_xyz)), "reachable": False,
                "reason": None if not sol else sol.get("reason")}
    q = np.asarray(sol["q"], dtype=float)
    travel = float(np.sum(np.abs(ik.wrap(q - np.asarray(park_pose, dtype=float)))))
    return {"task_xyz": list(map(float, task_xyz)), "reachable": True,
            "task_pose": q.tolist(), "travel_rad": travel}


def park_travel_time(park_pose, task_xyz, limits=None):
    """The same trip in seconds, which is the number the travel in radians is standing in for.

    The park section says its travel is the sum of the joint angles moved and not the time it takes,
    so a joint moving 3 rad slowly costs more than the sum says. The timing model already answers
    that: ``timing.move`` paces the whole path by the tightest joint, so the duration is the move's
    own number and the joint that binds it is named. This is the same trip as :func:`park_travel`,
    measured the way a cell measures it.
    """
    from . import timing
    base = park_travel(park_pose, task_xyz, limits)
    if not base.get("reachable"):
        return base
    mv = timing.move(np.asarray(park_pose, dtype=float),
                     np.asarray(base["task_pose"], dtype=float))
    out = dict(base)
    out["duration_s"] = mv["duration_s"]
    out["binding_joint"] = mv["binding_joint"]
    return out


def park_time_markdown(travel):
    """The park travel table, with the seconds beside the radians and the joint that sets them."""
    lines = ["| task pose | from the cheapest park | from the zero pose |",
             "| --- | --- | --- |"]
    for row in travel:
        cells = []
        for key in ("cheapest", "zero"):
            r = row[key]
            if not r.get("reachable"):
                cells.append("unreachable")
            else:
                cells.append("%.2f rad, %.2f s (joint %d)" % (
                    r["travel_rad"], r["duration_s"], r["binding_joint"]))
        lines.append("| %s | %s | %s |" % (
            "(%s)" % " ".join("%.2f" % v for v in row["task_xyz"]), cells[0], cells[1]))
    return "\n".join(lines)


def park_tasks_markdown(travel):
    """The travel lines for a cell's task set: the mean and the worst, not one pick's number."""
    lines = ["| task pose | travel from the cheapest park | from the zero pose |",
             "| --- | --- | --- |"]
    for r in travel["tasks"]:
        xyz = " ".join("%.2f" % v for v in r["task_xyz"])
        lines.append("| (%s) | %s | %s |" % (
            xyz,
            "unreachable" if not r["best"]["reachable"] else "%.2f rad" % r["best"]["travel_rad"],
            "unreachable" if not r["zero"]["reachable"] else "%.2f rad" % r["zero"]["travel_rad"]))
    lines.append("")
    lines.append(textwrap.fill(
        "%d of the %d task poses are reachable. Where they are, the travel averages %.2f rad from the "
        "cheapest park and %.2f rad from the zero pose, and the worst is %.2f rad. Across this set the "
        "park pose %s %.2f rad, which is the number a cell with more than one pick needs - and it is "
        "not the single-pose answer, where the same pose came out cheaper to leave."
        % (travel["n_reachable"], travel["n"], travel["mean_best_rad"], travel["mean_zero_rad"],
           travel["worst_best_rad"] or 0.0,
           "saves" if travel["mean_zero_rad"] > travel["mean_best_rad"] else "costs",
           abs(travel["mean_zero_rad"] - travel["mean_best_rad"])), width=100))
    return "\n".join(lines)


def park_travel_markdown(travel):
    """The travel line under the park table: what leaving the pose costs."""
    best, zero = travel["best"], travel["zero"]
    xyz = " ".join("%.2f" % v for v in travel["task_xyz"])
    if not best["reachable"]:
        return textwrap.fill(
            "The task pose at (%s) with the tool pointing down is not reachable at all (%s), so the "
            "travel to it is not a number: the park pose does not decide that." % (xyz, best.get("reason")), width=100)
    return textwrap.fill(
        "Getting from the park pose to a task pose at (%s) with the tool pointing down takes %.2f rad "
        "of joint travel from the cheapest park and %.2f rad from the zero pose. So the heat-optimal "
        "park costs %.2f rad less travel than the pose the table calls a bad park - which is the "
        "answer to the question the table cannot ask, and it is small: what dominates the travel is "
        "the task pose's own wrist roll, not the pose the arm waits in."
        % (xyz, best["travel_rad"], zero["travel_rad"],
           zero["travel_rad"] - best["travel_rad"]), width=100)


def tool_axis(up):
    """Which way the tool points, in words a cell would use rather than a cosine."""
    if up > 0.7:
        return "up"
    if up < -0.7:
        return "down"
    if abs(up) < 0.05:
        return "level"
    return "level (%+.1f)" % up


def park_markdown(rep):
    def duty(d):
        return "continuous" if d >= 1.0 else "%.0f%%" % (100.0 * d)

    fric = rep.get("friction_frac", 0.0)
    lines = [textwrap.fill(
        "Where to leave the arm standing, %.1f kg held: %d poses sampled inside the joint limits, "
        "%d collision free, %d of those with at least %.0f%% of the best manipulability in the "
        "sample, scored by the largest gravity torque as a fraction of its joint's limit. A pose the "
        "arm cannot stand in, or cannot start a move from, is not a park pose. %d of the collision-free "
        "samples sit within %.1f rad of the wrist singularity, where the tool cannot move sideways at "
        "all, and %d of them survive the floor.%s"
        % (rep["payload_kg"], rep["samples"], rep["n_free"], rep["n_manip"],
           100.0 * rep["min_manip_frac"], rep["n_wrist_short_all"], rep["wrist_clear_rad"],
           rep["n_wrist_short"],
           "" if fric <= 0.0 else
           " Joint friction worth %.0f%% of each limit carries its share of that torque first, "
           "which is the second number in each row." % (100.0 * fric)), width=100), ""]
    if fric > 0.0:
        lines += ["| pose | held torque, with friction | without | worst joint | manipulability "
                  "| wrist from singular | tool axis | duty allowed there |",
                  "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    else:
        lines += ["| pose | held torque | worst joint | manipulability | wrist from singular "
                  "| tool axis | duty allowed there |",
                  "| --- | --- | --- | --- | --- | --- | --- |"]
    for key in ("best", "zero", "worst"):
        r = rep[key]
        if fric > 0.0:
            lines.append("| %s | %.0f%% | %.0f%% | %d | %.4f | %.2f rad | %s | %s |"
                         % (r["tag"], 100.0 * r["max_usage"], 100.0 * r["max_usage_raw"],
                            r["worst_joint"], r["manip"], r["wrist_clear"],
                            tool_axis(r["tool_up"]), duty(r["duty_allowed"])))
        else:
            lines.append("| %s | %.0f%% | %d | %.4f | %.2f rad | %s | %s |"
                         % (r["tag"], 100.0 * r["max_usage"], r["worst_joint"], r["manip"],
                            r["wrist_clear"], tool_axis(r["tool_up"]), duty(r["duty_allowed"])))
    lines += ["", "Least heat at q = [%s]," % ", ".join("%.2f" % v for v in rep["best"]["pose"]),
              "most at q = [%s]." % ", ".join("%.2f" % v for v in rep["worst"]["pose"])]
    return "\n".join(lines)


#: dwell times to report, s. Zero is the move repeated back to back.
HOLDS = (0.0, 2.0, 5.0, 10.0)


def hold_table(q0, q1, hold_pose, holds=HOLDS, payload_kg=1.0, samples=101, limits=None,
               tau_thermal_s=TAU_THERMAL_S, rated_rise_k=RATED_RISE_K, **kw):
    """The same move with a dwell between repetitions: is the dwell the hot part, or the move?

    Intuition says a task that stops and holds is doing more work than one that does not. It is wrong
    whenever the held pose draws less than the move's own mean square, which is most poses at a light
    payload: a stationary joint at 71% of its limit heats less than a move whose RMS is 84%.
    """
    rows = []
    limits_arr = None
    for hs in holds:
        rep = move_thermal(q0, q1, samples=samples, payload_kg=payload_kg, limits=limits,
                           tau_thermal_s=tau_thermal_s, rated_rise_k=rated_rise_k,
                           hold_pose=hold_pose, hold_s=hs, **kw)
        limits_arr = np.asarray(rep["limits"], dtype=float)
        rows.append({"hold_s": hs, "duration_s": rep["duration_s"],
                     "rms_usage": float(np.max(rep["rms_usage"])),
                     "peak_usage": float(np.max(rep["peak_usage"])),
                     "duty_allowed": rep["duty_allowed"],
                     "settled_rise_k": max(rep["rows"][0]["settled_rise_k"]),
                     "worst_joint": rep["worst_joint"] + 1})
    hold_tau = dynamics.gravity_torque(np.asarray(hold_pose, dtype=float), payload_kg=payload_kg)
    return {"payload_kg": payload_kg, "rows": rows,
            "hold_usage": float(np.max(np.abs(hold_tau) / limits_arr)),
            "tau_thermal_s": tau_thermal_s, "rated_rise_k": rated_rise_k}


def hold_table_markdown(rep, move_text=None, hold_text=None):
    lines = [textwrap.fill(
        "The move %s repeated with a dwell at %s between repetitions, %.1f kg held. The move alone "
        "is %.2f s; each row adds that much dwell to the cycle."
        % (move_text or "", hold_text or "the held pose", rep["payload_kg"],
           rep["rows"][0]["duration_s"] - rep["rows"][0]["hold_s"]), width=100), "",
        "| dwell | cycle | held torque | RMS over the cycle | duty allowed | continuous settle |",
        "| --- | --- | --- | --- | --- | --- |"]
    for r in rep["rows"]:
        duty = ("continuous" if r["duty_allowed"] >= 1.0
                else "%.0f%%" % (100.0 * r["duty_allowed"]))
        lines.append("| %.0f s | %.2f s | %.0f%% | %.0f%% | %s | %.0f K |"
                     % (r["hold_s"], r["duration_s"], 100.0 * rep["hold_usage"],
                        100.0 * r["rms_usage"], duty, r["settled_rise_k"]))
    return "\n".join(lines)


#: payloads to report, kg. The question is what the arm can hold *repeatedly*, which is not the
#: same as what it can hold once.
PAYLOADS = (0.0, 0.5, 1.0, 1.5, 2.0, 3.0)


def payload_table(q0, q1, payloads=PAYLOADS, samples=101, limits=None, duties=DUTIES,
                  tau_thermal_s=TAU_THERMAL_S, rated_rise_k=RATED_RISE_K, **kw):
    """The same move at a range of payloads: what the flat limit refuses and what heat refuses.

    Two verdicts per row, and they are not the same question. The flat limit asks whether the peak
    torque anywhere in the move fits; the thermal model asks whether the *mean square* of it fits
    the duty cycle the move is repeated at. For a trapezoidal move the peak is only about 1.2 times
    the RMS, so the flat limit is the stricter of the two - which means a move it calls impossible
    can still be repeated forever, and that is worth knowing before a payload is refused.
    """
    rows = []
    duration = 0.0
    for payload in payloads:
        rep = move_thermal(q0, q1, samples=samples, payload_kg=payload, limits=limits,
                           duties=duties, tau_thermal_s=tau_thermal_s,
                           rated_rise_k=rated_rise_k, **kw)
        duration = rep["duration_s"]
        peak = float(np.max(rep["peak_usage"]))
        rms = float(np.max(rep["rms_usage"]))
        rows.append({"payload_kg": payload, "peak_usage": peak, "rms_usage": rms,
                     "peak_fits": peak <= 1.0, "duty_allowed": rep["duty_allowed"],
                     "worst_joint": rep["worst_joint"] + 1,
                     "settled_rise_k": rep["rows"][0]["settled_rise_k"],
                     "rows": rep["rows"]})
    return {"rows": rows, "duties": list(duties), "duration_s": duration,
            "tau_thermal_s": tau_thermal_s, "rated_rise_k": rated_rise_k}


def payload_table_markdown(rep, move_text=None):
    head = textwrap.fill(
        "The move %s, %.3f s of motion, repeated until its winding settles. Peak is the largest "
        "torque anywhere in the move as a fraction of its joint's limit; RMS is what the temperature "
        "settles from, and the duty cycle allowed is 1 over the RMS fraction squared. The last "
        "column is the rise the move would settle at if it were run back to back, which is the case "
        "the duty column exists to rule out."
        % (move_text or "", rep["duration_s"]), width=100)
    lines = [head, "",
             "| payload | peak | RMS | flat limit | duty allowed | continuous settle |",
             "| --- | --- | --- | --- | --- | --- |"]
    for r in rep["rows"]:
        verdict = "fits" if r["peak_fits"] else "refused"
        duty = ("continuous" if r["duty_allowed"] >= 1.0
                else "%.0f%%" % (100.0 * r["duty_allowed"]))
        settled = max(r["settled_rise_k"])
        lines.append("| %.1f kg | %.0f%% | %.0f%% | %s | %s | %.0f K |"
                     % (r["payload_kg"], 100.0 * r["peak_usage"], 100.0 * r["rms_usage"],
                        verdict, duty, settled))
    return "\n".join(lines)


def to_markdown(rep, move_text=None):
    """The table the README quotes: per joint the peak and RMS usage, then where the move settles."""
    lines = [textwrap.fill(
        "Move %s, %.3f s of motion, winding rated to %.0f K rise at the joint's own torque limit and "
        "a %.0f s time constant, both assumed."
        % (move_text or "", rep["duration_s"], rep["rated_rise_k"], rep["tau_thermal_s"]),
        width=100), "",
             "| joint | peak usage | RMS usage | duty cycle allowed |",
             "| --- | --- | --- | --- |"]
    for j in range(len(rep["peak_usage"])):
        lines.append("| %d | %.0f%% | %.0f%% | %s |"
                     % (j + 1, 100.0 * rep["peak_usage"][j], 100.0 * rep["rms_usage"][j],
                        ("%.0f%%" % (100.0 * rep["duty_allowed"]))
                        if rep["duty_allowed"] < 1.0 else "continuous"))
    lines += ["", "| duty | period | " + " | ".join("joint %d settles" % (j + 1)
                                                    for j in range(len(rep["peak_usage"])))
              + " |", "| --- | --- | " + " | ".join("---" for _ in rep["peak_usage"]) + " |"]
    for r in rep["rows"]:
        duty = "continuous" if r["duty"] >= 1.0 else "%.0f%%" % (100.0 * r["duty"])
        period = "%.2f s" % r["period_s"] if np.isfinite(r["period_s"]) else "-"
        cells = []
        for j, th in enumerate(r["settled_rise_k"]):
            cross = r["crossed_at_s"][j]
            mark = "" if cross is None else " (past the class limit after %.1f s)" % cross
            cells.append("%.0f K%s" % (th, mark))
        lines.append("| %s | %s | %s |" % (duty, period, " | ".join(cells)))
    return "\n".join(lines)
