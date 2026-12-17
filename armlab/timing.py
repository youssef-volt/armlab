"""Time scaling: how long a joint move takes once speed and acceleration are limited.

The solver returns joint vectors that satisfy the position limits. That says nothing about
whether the arm can travel between two of them: a step of 1.5 rad on the shoulder is a
position the arm can hold, not a move it can make in one control period. This module turns a
rest-to-rest joint move into a trajectory that respects a speed and an acceleration limit on
every joint, using the usual trapezoidal profile on a path parameter.

The path is a straight line in joint space, q(s) = q0 + s (q1 - q0), and s runs 0 to 1. With
that parametrisation each joint's speed is |dq_i| * sdot, so the limits collapse to one pair
on s:

    sdot  <= min_i( vmax_i / |dq_i| )
    sddot <= min_i( amax_i / |dq_i| )

whichever joint is the tightest sets the pace, which is why a single fast joint in an
otherwise slow move decides the timing. Everything here is kinematics: no torque, no inertia,
no gravity. A move that respects these limits can still be impossible for the motor.
"""
import math
import textwrap

import numpy as np

#: per-joint speed limit, rad/s, and acceleration limit, rad/s^2
VMAX = np.array([2.0, 2.0, 2.5, 3.0, 3.0, 3.0])
AMAX = np.array([12.0, 12.0, 15.0, 18.0, 18.0, 18.0])


def trapezoid(distance, vmax, amax):
    """Rest-to-rest move of `distance` under a speed and an acceleration limit.

    Returns the time spent accelerating, the time at full speed, the total time and the peak
    speed. A move too short to reach vmax is triangular, and the peak speed is lower than the
    limit, which is the honest answer rather than pretending the limit was reached.
    """
    if distance <= 0:
        return {"t_acc": 0.0, "t_flat": 0.0, "t_total": 0.0, "v_peak": 0.0, "triangular": True}
    if vmax <= 0 or amax <= 0:
        raise ValueError("speed and acceleration limits must be positive")
    t_acc = vmax / amax
    d_acc = 0.5 * amax * t_acc * t_acc
    if 2 * d_acc >= distance:
        t_acc = math.sqrt(distance / amax)
        return {"t_acc": t_acc, "t_flat": 0.0, "t_total": 2 * t_acc,
                "v_peak": amax * t_acc, "triangular": True}
    t_flat = (distance - 2 * d_acc) / vmax
    return {"t_acc": t_acc, "t_flat": t_flat, "t_total": 2 * t_acc + t_flat,
            "v_peak": vmax, "triangular": False}


def scurve(distance, vmax, amax, jmax):
    """Rest-to-rest move under speed, acceleration and jerk limits, as a symmetric S-curve.

    The acceleration cannot step: it ramps at ``jmax`` for ``amax / jmax`` seconds at each end of
    each acceleration phase. The peak speed therefore needs a longer acceleration phase than the
    trapezoid's, ``vmax / amax + amax / jmax``, and that extra time is what a smoother profile costs.
    A move too short to reach the speed limit is triangular in the same way.
    """
    if distance <= 0:
        return {"t_total": 0.0, "v_peak": 0.0, "triangular": True, "t_acc": 0.0, "t_flat": 0.0}
    if vmax <= 0 or amax <= 0 or jmax <= 0:
        raise ValueError("speed, acceleration and jerk limits must be positive")
    tj = amax / jmax
    t_acc = vmax / amax + tj
    d_acc = 0.5 * vmax * t_acc
    if 2 * d_acc <= distance:
        t_flat = (distance - 2 * d_acc) / vmax
        return {"t_total": 2 * t_acc + t_flat, "v_peak": vmax, "triangular": False,
                "t_acc": t_acc, "t_flat": t_flat}
    # triangular: the peak speed is where the two acceleration phases use the whole distance
    a, b = 1.0 / amax, tj
    v_peak = (-b + math.sqrt(b * b + 4.0 * a * distance)) / (2.0 * a)
    v_peak = min(v_peak, vmax)
    t_acc = v_peak / amax + tj
    return {"t_total": 2 * t_acc, "v_peak": v_peak, "triangular": True,
            "t_acc": t_acc, "t_flat": 0.0}


def smoothing(q0, q1, jerks=(40.0, 80.0, 160.0, 320.0), vmax=None, amax=None):
    """The same move as a trapezoid and as jerk-limited S-curves, so the smoothing cost is a number."""
    q0 = np.asarray(q0, dtype=float)
    q1 = np.asarray(q1, dtype=float)
    vmax = VMAX if vmax is None else np.asarray(vmax, dtype=float)
    amax = AMAX if amax is None else np.asarray(amax, dtype=float)
    dq = q1 - q0
    if not np.any(dq):
        return {"duration_trapezoid_s": 0.0, "rows": []}
    with np.errstate(divide="ignore"):
        v_s = float(np.min(np.where(np.abs(dq) > 0, vmax / np.abs(dq), np.inf)))
        a_s = float(np.min(np.where(np.abs(dq) > 0, amax / np.abs(dq), np.inf)))
    base = trapezoid(1.0, v_s, a_s)
    rows = []
    for jmax in jerks:
        prof = scurve(1.0, v_s, a_s, jmax)
        rows.append({"jerk_path": jmax, "duration_s": prof["t_total"],
                     "v_peak_path": prof["v_peak"], "triangular": prof["triangular"],
                     "over_trapezoid_pct": 100.0 * (prof["t_total"] / base["t_total"] - 1.0)})
    return {"duration_trapezoid_s": base["t_total"], "v_peak_path": base["v_peak"],
            "v_limit_path": v_s, "a_limit_path": a_s, "rows": rows}


def smoothing_markdown(rep):
    lines = ["| jerk limit (rad/s3) | move time | against the trapezoid | peak path speed |",
             "| --- | --- | --- | --- |"]
    for r in rep["rows"]:
        lines.append("| %.0f | %.3f s | %+.1f%% | %.3f |"
                     % (r["jerk_path"], r["duration_s"], r["over_trapezoid_pct"], r["v_peak_path"]))
    first, last = rep["rows"][0], rep["rows"][-1]
    lines.append("")
    lines.append(textwrap.fill(
        "The same joint move, timed twice: once as a trapezoid (acceleration steps straight to its "
        "limit) and once as a symmetric S-curve that ramps the acceleration at the jerk limit. The "
        "trapezoid takes %.3f s. At %.0f rad/s3 of jerk the move takes %.3f s (%+.1f%%) and at %.0f "
        "it takes %.3f s (%+.1f%%). The cost does not go to zero as the jerk limit rises - it "
        "converges on the trapezoid from above, because the acceleration ramp still has to be paid "
        "for - and at the tight end the profile is slow enough to be triangular, so the speed limit "
        "is never reached: %.3f against a limit of %.3f."
        % (rep["duration_trapezoid_s"], first["jerk_path"], first["duration_s"],
           first["over_trapezoid_pct"], last["jerk_path"], last["duration_s"],
           last["over_trapezoid_pct"], first["v_peak_path"], rep["v_limit_path"]), width=92))
    return "\n".join(lines)


def _s_of_t(t, prof, distance):
    """Path parameter at time t."""
    ta, tf = prof["t_acc"], prof["t_flat"]
    a = prof["v_peak"] / ta if ta > 0 else 0.0
    if t <= ta:
        return 0.5 * a * t * t
    if t <= ta + tf:
        return 0.5 * a * ta * ta + prof["v_peak"] * (t - ta)
    td = t - ta - tf
    return distance - 0.5 * a * max(ta - td, 0.0) ** 2


def _sdot_of_t(t, prof):
    ta, tf = prof["t_acc"], prof["t_flat"]
    a = prof["v_peak"] / ta if ta > 0 else 0.0
    if t <= ta:
        return a * t
    if t <= ta + tf:
        return prof["v_peak"]
    return max(prof["v_peak"] - a * (t - ta - tf), 0.0)


def move(q0, q1, vmax=None, amax=None, samples=101):
    """Trapezoidal joint-space move from q0 to q1, with the limits checked on every sample."""
    q0 = np.asarray(q0, dtype=float)
    q1 = np.asarray(q1, dtype=float)
    vmax = VMAX if vmax is None else np.asarray(vmax, dtype=float)
    amax = AMAX if amax is None else np.asarray(amax, dtype=float)
    dq = q1 - q0
    travel = float(np.max(np.abs(dq)))
    if travel == 0.0:
        return {"duration_s": 0.0, "q": [q0.tolist()], "t": [0.0], "s": [1.0],
                "binding_joint": None, "peak_speed": np.zeros(6).tolist(),
                "within_limits": True, "triangular": True}
    # the tightest joint sets the pace for the whole path
    with np.errstate(divide="ignore"):
        v_ratio = np.where(np.abs(dq) > 0, vmax / np.abs(dq), np.inf)
        a_ratio = np.where(np.abs(dq) > 0, amax / np.abs(dq), np.inf)
    v_s = float(np.min(v_ratio))
    a_s = float(np.min(a_ratio))
    binding = int(np.argmin(v_ratio))
    prof = trapezoid(1.0, v_s, a_s)

    ts = np.linspace(0.0, prof["t_total"], samples)
    s = np.array([_s_of_t(t, prof, 1.0) for t in ts])
    sdot = np.array([_sdot_of_t(t, prof) for t in ts])
    s = np.clip(s, 0.0, 1.0)
    qs = q0[None, :] + s[:, None] * dq[None, :]
    peak_speed = np.max(np.abs(dq[None, :] * sdot[:, None]), axis=0)
    return {
        "duration_s": float(prof["t_total"]),
        "t": ts.tolist(),
        "s": s.tolist(),
        "q": qs.tolist(),
        "binding_joint": binding,
        "peak_speed": peak_speed.tolist(),
        "within_limits": bool(np.all(peak_speed <= vmax + 1e-9)),
        "triangular": prof["triangular"],
        "v_peak_path": prof["v_peak"],
    }
