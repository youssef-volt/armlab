"""Measure the solver instead of asserting it.

Every number in the README comes from here, and every one of them has a ground truth behind
it: joint angles are drawn inside the limits, forward kinematics turns them into a pose, and
the solver is asked to get back. Nothing is compared against its own derivation.

  roundtrip     pose from a known q, solved back, compared with that q
  numeric       the same poses through damped least squares from a fixed seed
  seeds         numeric success against how good the starting guess is
  reachability  which targets in a vertical slice a limited-joint arm can actually reach
  singularity   manipulability along a straight path, and what the numeric solver does there
  timing        closed form against iterations, on the same machine, in the same run
"""
import json
import time

import math
import textwrap

import numpy as np

from . import dynamics, ik, path, robot as rb


def _pct(a, p):
    return float(np.percentile(a, p)) if len(a) else float("nan")


#: A 1 m arm has a double-precision floor near 2e-16 m, and an angle one near 1.3e-14 deg; through a
#: chain of 4x4 products the round-trip error lands a couple of decades above that, which is why the
#: floors are 1e-14 m and 1e-9 deg rather than one eps. Two machines that sum the same vectors in a
#: different order land on different last bits there. That is why results/bench.json used to differ between a laptop and a
#: CI runner in exactly these fields and nowhere else. A value below the floor is written as the
#: floor, so the committed file is one any machine reproduces.
POS_FLOOR_M = 1e-14
ANG_FLOOR_DEG = 1e-9


def _at_floor(v, floor):
    """Report a value that is the arithmetic's own round-off as the floor, not as a measurement."""
    return floor if v < floor else v


def roundtrip(n=2000, seed=0, margin=0.05):
    rng = np.random.default_rng(seed)
    pos_err, rot_err, joint_err, counts, found = [], [], [], [], 0
    for _ in range(n):
        q = rb.random_config(rng, margin=margin)
        T = rb.forward(q)
        sols = ik.analytic(T)
        counts.append(len(sols))
        sols = [s for s in sols if rb.in_limits(s)]
        if not sols:
            continue
        found += 1
        gaps = [float(np.abs(ik.wrap(s - q)).max()) for s in sols]
        joint_err.append(min(gaps))
        best = sols[int(np.argmin(gaps))]
        dp, dr = rb.pose_error(T, rb.forward(best))
        pos_err.append(dp)
        rot_err.append(dr)
    pos_err = np.array(pos_err)
    rot_err = np.array(rot_err)
    joint_err = np.array(joint_err)
    return {
        "poses": n,
        "solved_within_limits": found,
        "rate_within_limits": round(found / n, 4),
        "solutions_per_pose_mean": round(float(np.mean(counts)), 3),
        "solutions_histogram": dict((str(k), int(v)) for k, v in
                                    zip(*np.unique(counts, return_counts=True))),
        "pos_err_median_m": _at_floor(float(np.median(pos_err)), POS_FLOOR_M),
        "pos_err_p99_m": _at_floor(_pct(pos_err, 99), POS_FLOOR_M),
        "pos_err_max_m": _at_floor(float(pos_err.max()), POS_FLOOR_M),
        "rot_err_median_deg": _at_floor(float(np.degrees(np.median(rot_err))), ANG_FLOOR_DEG),
        "rot_err_max_deg": _at_floor(float(np.degrees(rot_err.max())), ANG_FLOOR_DEG),
        "joint_err_median_deg": _at_floor(float(np.degrees(np.median(joint_err))), ANG_FLOOR_DEG),
        "joint_err_p99_deg": _at_floor(float(np.degrees(np.percentile(joint_err, 99))),
                                       ANG_FLOOR_DEG),
        "floors": {"pos_m": POS_FLOOR_M, "angle_deg": ANG_FLOOR_DEG},
        "joint_recovered": int(sum(1 for e in joint_err if e < 1e-6)),
        "joint_recovered_rate": round(sum(1 for e in joint_err if e < 1e-6) / max(len(joint_err), 1), 4),
        "pos_err_sample": [_at_floor(v, POS_FLOOR_M) for v in pos_err[:400].tolist()],
    }


def numeric(n=1000, seed=0, margin=0.05, start="zeros", solver="dls"):
    rng = np.random.default_rng(seed + 7)
    iters, pos_err, rot_err, reasons = [], [], [], {}
    ok = 0
    t0 = time.perf_counter()
    for _ in range(n):
        q = rb.random_config(rng, margin=margin)
        T = rb.forward(q)
        if start == "zeros":
            s0 = np.zeros(6)
        elif start == "random":
            s0 = rb.random_config(rng)
        else:
            s0 = rb.clip(q + rng.normal(0, start, 6))
        r = (ik.solve_lm if solver == "lm" else ik.solve_numeric)(T, s0)
        reasons[r["reason"]] = reasons.get(r["reason"], 0) + 1
        if r["ok"]:
            ok += 1
            iters.append(r["iterations"])
            pos_err.append(r["pos_err"])
            rot_err.append(r["rot_err"])
    dt = time.perf_counter() - t0
    return {
        "poses": n, "start": start, "solver": solver, "success": ok, "rate": round(ok / n, 4),
        "iterations_median": float(np.median(iters)) if iters else None,
        "iterations_p99": _pct(iters, 99) if iters else None,
        "iterations_histogram": dict((str(k), int(v)) for k, v in
                                     zip(*np.unique(iters, return_counts=True))) if iters else {},
        "pos_err_median_m": float(np.median(pos_err)) if pos_err else None,
        "rot_err_median_deg": float(np.degrees(np.median(rot_err))) if rot_err else None,
        "reasons": reasons,
        # the per-solve time is wall clock: it is measured, printed, and deliberately not committed,
        # because a re-run on the same machine differs in the third digit and a committed number
        # that cannot be reproduced is worse than one that is not there. The ratio is what the
        # answer depends on, and that is what the results file keeps.
        "ms_per_solve": round(1000 * dt / n, 3),
    }


def numeric_multistart(n=400, seed=0, restarts=4, margin=0.05):
    """The same numeric solver, restarted from a few random seeds and keeping the best."""
    rng = np.random.default_rng(seed + 23)
    ok = 0
    iters = []
    for _ in range(n):
        q = rb.random_config(rng, margin=margin)
        T = rb.forward(q)
        best = None
        for k in range(restarts):
            s0 = np.zeros(6) if k == 0 else rb.random_config(rng)
            r = ik.solve_numeric(T, s0)
            if r["ok"]:
                best = r
                break
            if best is None or (r["pos_err"] + r["rot_err"]) < (best["pos_err"] + best["rot_err"]):
                best = r
        if best and best["ok"]:
            ok += 1
            iters.append(best["iterations"])
    return {"poses": n, "restarts": restarts, "rate": round(ok / n, 4),
            "iterations_median": float(np.median(iters)) if iters else None}


def seeds(n=400, seed=0):
    rng = np.random.default_rng(seed + 11)
    out = []
    for label, spread in (("exact", None), ("near 0.1 rad", 0.1), ("near 0.5 rad", 0.5),
                          ("near 1.0 rad", 1.0), ("zeros", "zeros"), ("random", "random")):
        ok = 0
        iters = []
        for _ in range(n):
            q = rb.random_config(rng, margin=0.05)
            T = rb.forward(q)
            if spread is None:
                s0 = q.copy()
            elif spread == "zeros":
                s0 = np.zeros(6)
            elif spread == "random":
                s0 = rb.random_config(rng)
            else:
                s0 = rb.clip(q + rng.normal(0, spread, 6))
            r = ik.solve_numeric(T, s0)
            if r["ok"]:
                ok += 1
                iters.append(r["iterations"])
        out.append({"start": label, "rate": round(ok / n, 4),
                    "iterations_median": float(np.median(iters)) if iters else None})
    return out


def tool_orientation(pitch_deg=0.0):
    """The tool frame for a given pitch about the world y axis, 0 being straight down."""
    down = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])
    if abs(pitch_deg) < 1e-12:
        return down
    t = np.radians(pitch_deg)
    ry = np.array([[math.cos(t), 0.0, math.sin(t)], [0.0, 1.0, 0.0],
                   [-math.sin(t), 0.0, math.cos(t)]])
    return ry @ down


def reachability(nx=61, nz=49, x_range=(-0.75, 0.75), z_range=(-0.40, 0.95), margin=0.0,
                 tool_pitch_deg=0.0):
    """A vertical slice at y=0 with the tool pointing straight down, solved exactly.

    Reachable is the kinematic answer: some IK branch inside the joint limits. Free adds the
    collision answer on top: at least one of those branches also clears the floor and the arm's own
    links by ``margin``. The slice now runs below the pedestal plane, so the floor is visible in the
    map instead of being a caveat under it.
    """
    from . import collision
    down = tool_orientation(tool_pitch_deg)
    xs = np.linspace(x_range[0], x_range[1], nx)
    zs = np.linspace(z_range[0], z_range[1], nz)
    reach = np.zeros((nz, nx))
    free = np.zeros((nz, nx))
    for j, z in enumerate(zs):
        for i, x in enumerate(xs):
            T = np.eye(4)
            T[:3, :3] = down
            T[:3, 3] = [x, 0.0, z]
            sols = [s for s in ik.analytic(T) if rb.in_limits(s)]
            if not sols:
                continue
            reach[j, i] = 1.0
            if any(collision.free(s, margin=margin) for s in sols):
                free[j, i] = 1.0
    n_reach = float(reach.sum())
    n_free = float(free.sum())
    blocked = [{"x": round(float(xs[i]), 3), "z": round(float(zs[j]), 3)}
               for j in range(nz) for i in range(nx) if reach[j, i] > 0.5 and free[j, i] < 0.5]
    return {"x": xs.tolist(), "z": zs.tolist(),
            "reachable": reach.tolist(), "free": free.tolist(),
            "orientation": ("tool pointing straight down" if abs(tool_pitch_deg) < 1e-12 else
                            "tool pitched %.0f deg from straight down" % tool_pitch_deg),
            "tool_pitch_deg": tool_pitch_deg,
            "tool_axis": (down @ np.array([0.0, 0.0, 1.0])).round(3).tolist(),
            "floor_z": collision.FLOOR_Z, "margin_m": margin,
            "fraction": round(float(reach.mean()), 4),
            "fraction_free": round(float(free.mean()), 4),
            "reachable_cells": int(n_reach), "free_cells": int(n_free),
            "blocked_cells": len(blocked),
            "fraction_of_reachable_blocked": round(len(blocked) / n_reach, 4) if n_reach else None,
            "blocked": blocked}


def singularity(n=160):
    """Move the tool along a straight joint path through a stretched-out configuration."""
    q_start = np.array([0.0, 0.15, -0.10, 0.0, 0.0, 0.0])
    q_end = np.array([0.9, 1.05, -0.55, 0.6, 0.5, 0.2])
    path, w, iters = [], [], []
    for k in range(n):
        s = k / (n - 1.0)
        q = (1 - s) * q_start + s * q_end
        T = rb.forward(q)
        path.append([float(v) for v in T[:3, 3]])
        w.append(rb.manipulability(q))
        iters.append(ik.solve_numeric(T, np.zeros(6))["iterations"])
    return {"tool_path": path, "manipulability": w, "iterations": iters}


def encoder(counts=(1024, 4096, 16384), n=200, seed=5):
    """What the joint encoders cost: the tool position error from rounding the joint vector.

    A joint encoder reports a finite number of counts per revolution, so the joint vector the
    controller actually holds is the one it asked for, rounded to the nearest count. The tool pays
    for that through the Jacobian: a long stretched-out arm multiplies the same angle error into a
    longer distance, which is why the worst case is several times the median.
    """
    rng = np.random.default_rng(seed)
    qs = [rb.random_config(rng, margin=0.05) for _ in range(n)]
    rows = []
    for c in counts:
        step = 2.0 * np.pi / c
        err = []
        for q in qs:
            qq = np.round(q / step) * step
            err.append(1000.0 * float(np.linalg.norm(rb.forward(qq)[:3, 3] - rb.forward(q)[:3, 3])))
        err.sort()
        rows.append({"counts": c, "step_deg": 360.0 / c,
                     "median_mm": round(err[len(err) // 2], 3),
                     "p90_mm": round(err[int(0.9 * len(err))], 3),
                     "max_mm": round(err[-1], 3)})
    return rows



def encoder_on_path(counts=(1024, 4096, 16384), centre=(0.28, 0.0, 0.40), radius=0.08,
                    points=81, feed_mps=0.05, margin=0.02):
    """What the encoder costs on a path, not just at a pose.

    The pose table prices rounding at a random configuration; a path is a different question, because
    the solver hands back joints that put the tool exactly on the curve and the encoder then moves
    every one of them by up to half a count. This follows the README's circle, rounds the joint
    vector at every waypoint, and measures how far the tool lands from the point it was sent to.
    """
    from . import path as path_mod
    pts = path_mod.circle(centre, radius, points)
    res = path_mod.follow(pts, feed_mps=feed_mps, margin=margin)
    qs = np.array(res["q"])
    rows = []
    for c in counts:
        step = 2.0 * np.pi / c
        qq = np.round(qs / step) * step
        err = sorted(1000.0 * float(np.linalg.norm(rb.forward(a)[:3, 3] - b))
                     for a, b in zip(qq, pts))
        rows.append({"counts": c, "step_deg": 360.0 / c,
                     "median_mm": round(err[len(err) // 2], 3),
                     "p90_mm": round(err[int(0.9 * len(err))], 3),
                     "max_mm": round(err[-1], 3),
                     "points": len(err)})
    return rows


def zero_offset(angles_deg=(0.05, 0.1, 0.2), n=200, seed=5, *, joint=None):
    """Measure the tool consequence of one fixed offset vector over many poses.

    With no joint selected, use the same magnitude on all joints with fixed random signs.
    With a joint selected (1 to 6), report orientation error as well as tool-origin error.
    These are geometry errors, not repeated-measurement noise.
    """
    if n < 1 or any(not np.isfinite(a) or a < 0 for a in angles_deg):
        raise ValueError("use at least one pose and finite nonnegative offset magnitudes")
    if joint is not None and joint not in range(1, 7):
        raise ValueError("joint must be 1 through 6")
    rng = np.random.default_rng(seed)
    qs = [rb.random_config(rng, margin=0.05) for _ in range(n)]
    signs = rng.choice([-1.0, 1.0], size=6)
    if joint is not None:
        signs = np.where(np.arange(1, 7) == joint, signs, 0.)

    def stats(values, unit):
        values.sort()
        return {f"median_{unit}": round(values[len(values) // 2], 3),
                f"p90_{unit}": round(values[int(0.9 * len(values))], 3),
                f"max_{unit}": round(values[-1], 3)}

    rows = []
    for a in angles_deg:
        off = np.radians(a) * signs
        err, angle = [], []
        for q in qs:
            true, biased = rb.forward(q), rb.forward(q + off)
            err.append(1000.0 * float(np.linalg.norm(biased[:3, 3] - true[:3, 3])))
            if joint is not None:
                rel = true[:3, :3].T @ biased[:3, :3]
                theta = np.arccos(np.clip((np.trace(rel) - 1.0) / 2.0, -1.0, 1.0))
                angle.append(float(np.degrees(theta)))
        row = {"offset_deg": a, **stats(err, "mm")}
        if joint is not None:
            row.update(joint=joint, **stats(angle, "deg"))
        rows.append(row)
    return rows



def rotation_vector(R):
    """Axis times angle of a rotation matrix, the smallest rotation that takes I to R."""
    R = np.asarray(R, dtype=float)
    cos = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    theta = float(np.arccos(cos))
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if theta < 1e-9:
        return 0.5 * v
    if np.pi - theta < 1e-6:
        # Near a half turn the skew part vanishes; read the axis off the diagonal instead.
        w, V = np.linalg.eigh(0.5 * (R + np.eye(3)))
        return theta * V[:, int(np.argmax(w))]
    return theta * v / (2.0 * np.sin(theta))


def rotation_angle_deg(Ra, Rb):
    """The angle of the smallest rotation that takes Rb to Ra, in degrees."""
    rel = np.asarray(Ra, dtype=float)[:3, :3].T @ np.asarray(Rb, dtype=float)[:3, :3]
    return float(np.degrees(np.arccos(np.clip((np.trace(rel) - 1.0) / 2.0, -1.0, 1.0))))


def refine_check(n_paths=12, waypoints=6, samples=1200, seed=11, refine_m=1.0, tol_m=0.0005):
    """Does the path check's own refine rule find the tight spot a dense sample would?

    ``follow(..., refine_m=...)`` splits an interval until it is shorter than the clearance at its own
    ends, which is a heuristic on how fast clearance can change and not a proof - the Limits say so.
    This runs random straight-line paths twice: once refined from a few waypoints, once sampled so
    densely that the sampling is not the question, and reports every path where the refined answer
    claims more clearance than the dense one found.
    """
    rng = np.random.default_rng(seed)
    rows = []
    for k in range(n_paths):
        p0 = np.array([rng.uniform(0.12, 0.34), rng.uniform(-0.22, 0.22), rng.uniform(0.12, 0.40)])
        p1 = np.array([rng.uniform(0.12, 0.34), rng.uniform(-0.22, 0.22), rng.uniform(0.12, 0.40)])
        coarse = [p0 + (p1 - p0) * t for t in np.linspace(0.0, 1.0, waypoints)]
        dense = [p0 + (p1 - p0) * t for t in np.linspace(0.0, 1.0, samples)]
        ref = path.follow(coarse, refine_m=refine_m, orientation="down")
        ref_gap = float(ref["min_clearance_m"])
        ref_pts = len(ref["q"])
        dense_gap = float(path.follow(dense, orientation="down")["min_clearance_m"])
        rows.append({"path": k, "refined_points": ref_pts, "dense_points": samples,
                     "refined_min_m": ref_gap, "dense_min_m": dense_gap,
                     "overstated_m": ref_gap - dense_gap,
                     "missed": bool(ref_gap - dense_gap > tol_m)})
    return rows


def refine_summary(rows, tol_m=0.0005):
    missed = [r for r in rows if r["missed"]]
    return {"paths": len(rows), "missed": len(missed),
            "worst_overstated_m": max(r["overstated_m"] for r in rows) if rows else None,
            "median_refined_points": float(np.median([r["refined_points"] for r in rows]))
            if rows else None,
            "dense_points": rows[0]["dense_points"] if rows else None,
            "tolerance_m": tol_m,
            "missed_paths": [r["path"] for r in missed]}


def calibrate_offsets(angles_deg=(0.1,), pose_counts=(3, 6, 12, 24), n=200, seed=5,
                      use_orientation=False, rotation_weight_m=0.25, iterations=0,
                      noise_mm=0.0, noise_deg=0.0, independent=False):
    """What a set of measured poses buys back from a wrong joint zero.

    The offset is only observable through what the tool does, and one pose gives three numbers for six
    unknowns, so the question is how many poses make the fit well conditioned. This measures the tool
    at a few known configurations, solves the linearised relation dp = J(q) doff for the offsets, and
    then re-measures the tool error over the same 200 poses with the correction applied.

    With ``use_orientation`` the measurement is a full 6-D pose: the angular Jacobian rows join the
    position rows, so the fit sees rotation as well as translation. Rotation is weighted by
    ``rotation_weight_m`` (a length, so that a radian and a metre are comparable in one least-squares
    problem); the weight changes the conditioning, not the answer, because the residual is consistent.

    ``noise_mm`` and ``noise_deg`` put measurement noise on the calibration poses, which is what a
    tracker actually reports: the fit is then solved against a noisy measurement rather than the exact
    one, and the error that survives is the noise the fit could not average away. The noise is drawn
    once per calibration pose and reused by every Gauss-Newton pass, because the measurement does not
    change when the estimate does.

    ``independent`` draws each joint's offset from ``U(-a, a)`` instead of giving every joint the same
    magnitude ``a`` with a random sign. Every table in this README is the equal-magnitude case, and the
    Limits call that the best case; this is the other one, and it is what a real arm's zeros look like -
    six joints, six different mistakes.
    """
    rng = np.random.default_rng(seed)
    qs = [rb.random_config(rng, margin=0.05) for _ in range(n)]
    signs = rng.choice([-1.0, 1.0], size=6)
    rows = []
    for a in angles_deg:
        if independent:
            off = np.radians(a) * rng.uniform(-1.0, 1.0, size=6)
        else:
            off = np.radians(a) * signs
        before = sorted(1000.0 * float(np.linalg.norm(rb.forward(q + off)[:3, 3] - rb.forward(q)[:3, 3]))
                        for q in qs)
        for count in pose_counts:
            cal_rng = np.random.default_rng(seed + 1000 + count)
            cal = [rb.random_config(cal_rng, margin=0.05) for _ in range(count)]
            noise = [(cal_rng.normal(0.0, noise_mm / 1000.0, 3) if noise_mm else np.zeros(3),
                      cal_rng.normal(0.0, np.radians(noise_deg), 3) if noise_deg else np.zeros(3))
                     for _ in cal]
            blocks, rhs = [], []
            for k, q in enumerate(cal):
                J = rb.jacobian(q)
                Tb, Tt = rb.forward(q + off), rb.forward(q)
                blocks.append(J[:3, :])
                rhs.append(Tb[:3, 3] + noise[k][0] - Tt[:3, 3])
                if use_orientation:
                    blocks.append(rotation_weight_m * J[3:, :])
                    rhs.append(rotation_weight_m * (rotation_vector(Tb[:3, :3] @ Tt[:3, :3].T)
                                                    + noise[k][1]))
            off_hat, *_ = np.linalg.lstsq(np.vstack(blocks), np.concatenate(rhs), rcond=None)
            # The linearised fit is the best case only while the offsets are small enough for
            # dp = J doff to hold. Each extra pass re-linearises at the current estimate and solves
            # for the remainder, which is Gauss-Newton and costs one Jacobian per calibration pose.
            for _ in range(iterations):
                blocks, rhs = [], []
                for k, q in enumerate(cal):
                    J = rb.jacobian(q + off_hat)
                    Tb, Tt = rb.forward(q + off), rb.forward(q + off_hat)
                    blocks.append(J[:3, :])
                    rhs.append(Tb[:3, 3] + noise[k][0] - Tt[:3, 3])
                    if use_orientation:
                        blocks.append(rotation_weight_m * J[3:, :])
                        rhs.append(rotation_weight_m * (rotation_vector(Tb[:3, :3] @ Tt[:3, :3].T)
                                                        + noise[k][1]))
                step, *_ = np.linalg.lstsq(np.vstack(blocks), np.concatenate(rhs), rcond=None)
                off_hat = off_hat + step
            after, turn = [], []
            for q in qs:
                true, fixed = rb.forward(q), rb.forward(q + off - off_hat)
                after.append(1000.0 * float(np.linalg.norm(fixed[:3, 3] - true[:3, 3])))
                turn.append(rotation_angle_deg(true, fixed))
            after.sort()
            turn.sort()
            rows.append({"offset_deg": a, "poses": count, "iterations": iterations,
                         "independent": bool(independent),
                         "noise_mm": noise_mm, "noise_deg": noise_deg,
                         "measurement": "pose" if use_orientation else "position",
                         "median_before_mm": round(before[len(before) // 2], 3),
                         "median_after_mm": round(after[len(after) // 2], 3),
                         "max_after_mm": round(after[-1], 3),
                         "median_rot_after_deg": round(turn[len(turn) // 2], 4),
                         "max_rot_after_deg": round(turn[-1], 4),
                         "worst_residual_deg": round(float(np.degrees(np.abs(off - off_hat).max())), 4),
                         "worst_residual_mm": round(1000.0 * float(np.abs(off - off_hat).max() * rb.L6), 4)})
    return rows


#: the seeds the offset-pattern sweep averages over
PATTERN_SEEDS = tuple(range(5, 11))


def calibrate_patterns(angle_deg=0.1, pose_counts=(3, 24), n=120, seeds=PATTERN_SEEDS,
                       noise_mm=0.0, noise_deg=0.0):
    """Whether the *pattern* of joint zeros matters, at one magnitude.

    Every table in this README gives all six joints the same offset magnitude with random signs, and
    the Limits call that the best case rather than a worst one. This measures the other pattern - each
    joint drawing its own offset from the same magnitude - and averages the answer over seeds, so the
    claim can be checked instead of asserted. Two cases: the arithmetic, where the measurement is
    exact, and a real tracker's 0.2 mm.
    """
    rows = []
    for label, independent in (("equal magnitude", False), ("independent", True)):
        noise_cases = [(0.0, 0.0)] if not noise_mm else [(0.0, 0.0), (noise_mm, noise_deg)]
        for noise in noise_cases:
            medians, worst = {c: [] for c in pose_counts}, {c: [] for c in pose_counts}
            before = []
            for seed in seeds:
                rep = calibrate_offsets(angles_deg=(angle_deg,), pose_counts=pose_counts, n=n,
                                        seed=seed, noise_mm=noise[0], noise_deg=noise[1],
                                        independent=independent)
                for r in rep:
                    medians[r["poses"]].append(r["median_after_mm"])
                    worst[r["poses"]].append(r["max_after_mm"])
                    before.append(r["median_before_mm"])
            for count in pose_counts:
                rows.append({"pattern": label, "poses": count, "noise_mm": noise[0],
                             "median_before_mm": round(sorted(before)[len(before) // 2], 3),
                             "median_after_mm": round(float(np.median(medians[count])), 3),
                             "worst_after_mm": round(max(worst[count]), 3)})
    return rows


def calibrate_patterns_markdown(rows) -> str:
    out = ["| zero pattern | poses | tracker noise | before | after | worst of the seeds |",
           "| --- | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %s | %d | %s | %.3f mm | %.3f mm | %.3f mm |" % (
            r["pattern"], r["poses"],
            "-" if not r["noise_mm"] else "%.1f mm" % r["noise_mm"],
            r["median_before_mm"], r["median_after_mm"], r["worst_after_mm"]))
    return "\n".join(out)


def calibrate_compare(angles_deg=(0.1,), pose_counts=(3, 6, 12), n=200, seed=5):
    """The same measured poses fitted twice: once as points, once as full 6-D poses."""
    point = calibrate_offsets(angles_deg=angles_deg, pose_counts=pose_counts, n=n, seed=seed)
    pose = calibrate_offsets(angles_deg=angles_deg, pose_counts=pose_counts, n=n, seed=seed,
                             use_orientation=True)
    rows = []
    for p, f in zip(point, pose):
        rows.append({"offset_deg": p["offset_deg"], "poses": p["poses"],
                     "median_after_mm_point": p["median_after_mm"],
                     "rot_after_deg_point": p["median_rot_after_deg"],
                     "median_after_mm_pose": f["median_after_mm"],
                     "rot_after_deg_pose": f["median_rot_after_deg"],
                     "worst_offset_deg_point": p["worst_residual_deg"],
                     "worst_offset_deg_pose": f["worst_residual_deg"]})
    return rows


def orientation_effect(nx=21, nz=15, pitches=(0.0, 30.0, 60.0, 90.0), margin=0.0):
    """How much of the slice survives when the tool is not pointing straight down.

    The reach map is one orientation, which the Limits have always said. This measures the sentence:
    the same window, the same solver, the tool pitched about the world y axis, and the share of the
    down-facing reachable set that is still reachable at each pitch.
    """
    rows = []
    base = None
    for pitch in pitches:
        r = reachability(nx=nx, nz=nz, margin=margin, tool_pitch_deg=pitch)
        grid = np.asarray(r["reachable"])
        if base is None:
            base = grid
            overlap = 1.0
        else:
            overlap = float((grid * base).sum() / max(1.0, base.sum()))
        rows.append({"pitch_deg": pitch, "fraction": r["fraction"],
                     "fraction_free": r["fraction_free"],
                     "reachable_cells": r["reachable_cells"],
                     "overlap_with_down": round(overlap, 4),
                     "tool_axis": r["tool_axis"],
                     "orientation": r["orientation"]})
    return {"nx": nx, "nz": nz, "margin_m": margin, "rows": rows}


def orientation_markdown(rep):
    lines = ["| tool pitch | tool axis | reachable | of that, collision free | still reachable "
             "at 0 deg |", "| --- | --- | --- | --- | --- |"]
    for r in rep["rows"]:
        lines.append("| %.0f deg | (%.2f, %.2f, %.2f) | %.1f%% | %.1f%% | %.1f%% |"
                     % (r["pitch_deg"], r["tool_axis"][0], r["tool_axis"][1], r["tool_axis"][2],
                        100 * r["fraction"], 100 * r["fraction_free"],
                        100 * r["overlap_with_down"]))
    down = rep["rows"][0]
    other = rep["rows"][-1]
    lines.append("")
    lines.append(textwrap.fill(
        "The same %.2f by %.2f m window, the same solver, the tool pitched about the world y axis. "
        "Straight down reaches %.1f%% of the window; at %.0f deg it reaches %.1f%%, and %.1f%% of the "
        "cells that were reachable facing down are still reachable. So the map is not the workspace: "
        "it is one slice of it, and a tool that has to arrive at an angle sees a different one."
        % (max(0.0, 1.5), max(0.0, 1.35), 100 * down["fraction"], other["pitch_deg"],
           100 * other["fraction"], 100 * other["overlap_with_down"]), width=92))
    return "\n".join(lines)


def timing(n=300, seed=3):
    rng = np.random.default_rng(seed)
    poses = [rb.forward(rb.random_config(rng, margin=0.05)) for _ in range(n)]
    t0 = time.perf_counter()
    for T in poses:
        ik.analytic(T)
    analytic_ms = 1000 * (time.perf_counter() - t0) / n
    t0 = time.perf_counter()
    for T in poses:
        ik.solve_numeric(T, np.zeros(6))
    numeric_ms = 1000 * (time.perf_counter() - t0) / n
    return {"closed_form_ms": round(analytic_ms, 3), "numeric_ms": round(numeric_ms, 3),
            "speedup": round(numeric_ms / analytic_ms, 1) if analytic_ms else None}


def run(full=True):
    return {
        "roundtrip": roundtrip(n=2000 if full else 200),
        "numeric": numeric(n=1000 if full else 100),
        "numeric_lm": numeric(n=1000 if full else 100, solver="lm"),
        "seeds": seeds(n=400 if full else 40),
        "numeric_multistart": numeric_multistart(n=300 if full else 40),
        "reachability": reachability(nx=61 if full else 21, nz=49 if full else 15),
        "singularity": singularity(n=160 if full else 40),
        "timing": timing(n=300 if full else 40),
        "encoder": encoder(n=200 if full else 40),
        "zero_offset": zero_offset(n=200 if full else 40),
        "geometry": {"L1": rb.L1, "L2": rb.L2, "L3": rb.L3, "L6": rb.L6,
                     "limits_deg": np.degrees(rb.LIMITS).round(1).tolist()},
    }


def to_markdown(b):
    r, nu, t = b["roundtrip"], b["numeric"], b["timing"]
    lines = [
        "# Benchmark", "",
        "| measure | value |", "| --- | --- |",
        "| poses tested | %d |" % r["poses"],
        "| solved inside joint limits | %d (%.1f%%) |" % (
            r["solved_within_limits"], 100 * r["rate_within_limits"]),
        "| closed-form solutions per pose | %.1f |" % r["solutions_per_pose_mean"],
        "| position error, median | %.2e m |" % r["pos_err_median_m"],
        "| position error, max | %.2e m |" % r["pos_err_max_m"],
        "| orientation error, max | %.2e deg |" % r["rot_err_max_deg"],
        "| joint vector recovered exactly | %d of %d (%.1f%%) |" % (
            r["joint_recovered"], r["poses"], 100 * r["joint_recovered_rate"]),
        "| joint error where not exact, p99 | %.2e deg |" % r["joint_err_p99_deg"],
        "| round-off floor, written as the floor | %.0e m, %.0e deg |" % (
            POS_FLOOR_M, ANG_FLOOR_DEG),
        "| numeric IK success from zeros | %.1f%% |" % (100 * nu["rate"]),
        "| Levenberg-Marquardt success from zeros | %s |" % (
            "%.1f%%" % (100 * b["numeric_lm"]["rate"]) if b.get("numeric_lm") else "not run"),
        "| numeric IK success with %d restarts | %.1f%% |" % (
            b["numeric_multistart"]["restarts"], 100 * b["numeric_multistart"]["rate"]),
        "| numeric iterations, median | %s |" % nu["iterations_median"],
        "| numeric per solve, against the closed form | %s |" % speedup_band(
            t["numeric_ms"] / t["closed_form_ms"]),
        "| encoder counts per rev, tool error median | %s |" % (
            ", ".join("%d: %.3f mm" % (e["counts"], e["median_mm"]) for e in b["encoder"])
            if b.get("encoder") else "not run"),
        "| joint zero offset, tool error median | %s |" % (
            ", ".join("%.2f deg: %.2f mm" % (z["offset_deg"], z["median_mm"])
                      for z in b["zero_offset"]) if b.get("zero_offset") else "not run"),
        "| reachable slice | %.1f%% of the window |" % (100 * b["reachability"]["fraction"]),
        "| of that, blocked by the floor or itself | %.1f%% |"
        % (100 * (b["reachability"].get("fraction_of_reachable_blocked") or 0.0)),
        "", "## Numeric solver outcomes", "",
        "| reason | count |", "| --- | --- |",
    ]
    for k, v in sorted(nu["reasons"].items(), key=lambda kv: -kv[1]):
        lines.append("| %s | %d |" % (k, v))
    lines += ["", "## Start guess", "", "| start | success | iterations (median) |",
              "| --- | --- | --- |"]
    for s in b["seeds"]:
        lines.append("| %s | %.1f%% | %s |" % (s["start"], 100 * s["rate"], s["iterations_median"]))
    return "\n".join(lines) + "\n"


#: the move the timing tables use
SENSITIVITY_MOVE = (np.zeros(6), np.array([0.6, -0.5, 0.7, 0.4, -0.3, 0.5]))

#: mass scales to visit: how wrong the assumed masses would have to be to matter
MASS_SCALES = (0.5, 0.7, 1.0, 1.4, 2.0, 3.0)


def mass_sensitivity(scales=MASS_SCALES, move=SENSITIVITY_MOVE):
    """How wrong the assumed masses would have to be before the timing of a move changed.

    The Limits say the masses and the inertias are assumed, nothing measured. That is only a limit if
    the answer depends on them, so this scales every mass together - the inertia of each link is
    computed from its mass, so one factor moves both - and re-times the same move. The move fits its
    torques at the speed-limited time throughout, so the column that moves is the peak usage, and the
    question is how far the scale has to go before that crosses one.
    """
    q0, q1 = move
    rows = []
    for scale in scales:
        out = dynamics.time_scale_for_torque(q0, q1, masses=dynamics.MASSES * scale)
        rows.append({"mass_scale": scale, "duration_s": out["duration_s"],
                     "usage": out["usage"], "fits": bool(out["fits"]),
                     "worst_joint": out["worst_joint"]})
    return rows


#: torsional stiffness of one joint, N m/rad. A harmonic drive of this size is somewhere in the
#: hundreds to thousands and nothing here was measured, so the sweep covers two orders of magnitude.
JOINT_STIFFNESS = (200.0, 500.0, 1000.0, 2000.0, 5000.0, 10000.0)


def softened_deflection_rad(torque_nm, stiffness_nm_per_rad, knee_nm, ratio):
    """Joint deflection when the stiffness softens past a knee, rad.

    The Limits say the joint is a spring of one stiffness. A harmonic drive's is not: the flexspline's
    teeth engage over a short arc at low torque and the stiffness falls once the load takes up the
    backlash-free region, which is the shape a manufacturer's stiffness curve has. Two slopes are the
    smallest model of it - linear to ``knee_nm``, then ``ratio`` times softer - and the deflection stays
    continuous at the knee, which is what makes it a model of the joint rather than of the test.
    """
    if stiffness_nm_per_rad <= 0.0:
        raise ValueError("a stiffness is positive")
    if knee_nm <= 0.0 or not 0.0 < ratio <= 1.0:
        raise ValueError("a knee is positive and a ratio is in (0, 1]")
    t = abs(torque_nm)
    if t <= knee_nm:
        return t / stiffness_nm_per_rad
    return (knee_nm + (t - knee_nm) / ratio) / stiffness_nm_per_rad


def softening_compliance_rows(stiffness_nm_per_rad=1000.0, knee_nm=20.0, ratios=(1.0, 0.5, 0.25),
                              torques=(10.0, 20.0, 40.0, 80.0)):
    """The linear joint against a joint that softens past a knee, at four torques.

    ``ratio`` is how much of the stiffness is left past the knee; 1.0 is the linear joint the tables
    above assume, and it is the control. What the table reports is the deflection, and beside it the
    deflection the linear model would have claimed at the same torque - so the error a one-stiffness
    model carries is the difference, in radians and as a share of the linear answer.
    """
    rows = []
    for r in ratios:
        for t in torques:
            linear = t / stiffness_nm_per_rad
            soft = softened_deflection_rad(t, stiffness_nm_per_rad, knee_nm, r)
            rows.append({"ratio": r, "torque_nm": t, "linear_rad": linear, "soft_rad": soft,
                         "extra_rad": soft - linear,
                         "extra_pct": 100.0 * (soft / linear - 1.0) if linear > 0 else 0.0})
    return rows


def softening_markdown(rows) -> str:
    out = ["<!-- softening:start -->",
           "| stiffness past the knee | torque | linear joint | softened joint | extra deflection |",
           "| ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %.0f%% | %.0f N m | %.4f mrad | %.4f mrad | %+.1f%% |" % (
            100.0 * r["ratio"], r["torque_nm"], 1000.0 * r["linear_rad"],
            1000.0 * r["soft_rad"], r["extra_pct"]))
    out.append("<!-- softening:end -->")
    return "\n".join(out)


def speedup_band(ratio):
    """The closed form against the numeric solve, as a band the current code can always produce.

    A wall-clock ratio moves with the machine and with what else is running, so committing it to a
    number - even to the nearest 5 - is a claim the generator cannot keep: this repository's own
    artifact check caught it flipping between 35x and 30x. The band is the part that is stable, and
    the exact milliseconds stay in the run's own output for whoever wants them.
    """
    if ratio >= 100.0:
        return "over 100x"
    if ratio >= 10.0:
        return "over 10x"
    return "under 10x"


def stiffness_ripple_rows(stiffness_nm_per_rad=1000.0, ripples=(0.0, 0.05, 0.10, 0.20),
                          torque_nm=30.0, cycles=2):
    """What a stiffness that varies with the joint's angle does, at one fixed torque.

    The Limits say the stiffness varies with the load, which the section above prices, and with the
    angle, which is this one. A harmonic drive's stiffness is not constant around a revolution either:
    the wave generator's elliptical shape gives two stiffness cycles per turn, so
    ``k(theta) = k0 (1 + eps cos(2 theta))``. Hold the torque and turn the joint and the deflection
    swings between ``tau / (k0 (1 + eps))`` and ``tau / (k0 (1 - eps))`` - which is the one shape a
    calibration measured at a single pose cannot take out, because it is neither a scale error nor an
    offset but a function of where the joint is.

    ``eps`` is the fraction the stiffness swings either way. It is an assumption like the stiffness
    itself, so it is swept.
    """
    if not 0.0 <= min(ripples) and max(ripples) < 1.0:
        raise ValueError("a ripple is a fraction below one")
    rows = []
    for eps in ripples:
        stiff = stiffness_nm_per_rad * (1.0 + eps * np.cos(np.linspace(0.0, 2.0 * np.pi, 721)))
        stiff = np.maximum(stiff, 1e-9)
        defl = torque_nm / stiff
        nominal = torque_nm / stiffness_nm_per_rad
        rows.append({"ripple": eps, "nominal_mrad": 1000.0 * nominal,
                     "min_mrad": 1000.0 * float(defl.min()),
                     "max_mrad": 1000.0 * float(defl.max()),
                     "swing_mrad": 1000.0 * float(defl.max() - defl.min()),
                     "swing_pct": 100.0 * float((defl.max() - defl.min()) / nominal),
                     "cycles_per_rev": cycles})
    return rows


def stiffness_ripple_markdown(rows) -> str:
    out = ["| stiffness ripple | deflection at the nominal stiffness | smallest over a turn | largest | swing |",
           "| ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %.0f%% | %.3f mrad | %.3f mrad | %.3f mrad | %.1f%% of nominal |" % (
            100.0 * r["ripple"], r["nominal_mrad"], r["min_mrad"], r["max_mrad"], r["swing_pct"]))
    return "\n".join(out)


def joint_compliance_case(stiffnesses=JOINT_STIFFNESS, move=SENSITIVITY_MOVE, samples=41,
                          payload_kg=0.0):
    """What the joint's own torsional stiffness costs at the tool.

    The Limits say the encoder model has no compliance between the joint and the sensor, and the
    coupling section prices what a real harness does. This is the other half: a harmonic drive is a
    spring, so the torque the dynamics already computes deflects the joint by ``tau / K``, and the
    tool moves by that deflection through the arm's own Jacobian. It is the one error in this
    repository that is proportional to the torque, which means it is largest exactly where the arm is
    working hardest and no calibration can take it out - a calibration is measured at low torque.

    The stiffness is an assumption, so it is swept rather than asserted. The joint's own natural
    frequency is reported with it, because a resonance below the loop's bandwidth is a different
    problem from an error: ``sqrt(K / M)`` with ``M`` the link-side inertia this model already has.
    """
    from . import timing
    q0, q1 = move
    mv = timing.move(q0, q1, samples=samples)
    ts = np.asarray(mv["t"], dtype=float)
    qs = np.asarray(mv["q"], dtype=float)
    qd = np.gradient(qs, ts, axis=0)
    qdd = np.gradient(qd, ts, axis=0)
    taus = np.asarray([dynamics.inverse_dynamics(qs[i], qd[i], qdd[i], payload_kg=payload_kg)
                       for i in range(len(ts))])
    rows = []
    for k in stiffnesses:
        worst = 0.0
        worst_joint = 0
        worst_pose = qs[0]
        worst_tau = taus[0]
        for i in range(len(ts)):
            dq = taus[i] / k
            moved = rb.forward(qs[i] + dq)[:3, 3] - rb.forward(qs[i])[:3, 3]
            err = float(np.linalg.norm(moved))
            if err > worst:
                worst = err
                worst_joint = int(np.argmax(np.abs(taus[i])))
                worst_pose = qs[i]
                worst_tau = taus[i]
        inertia = np.diag(dynamics.inertia_matrix(worst_pose))
        w = float(np.sqrt(k / inertia[worst_joint]))
        rows.append({"stiffness_nm_per_rad": k, "tool_error_mm": 1000.0 * worst,
                     "joint": worst_joint + 1,
                     "joint_deflection_deg": np.degrees(float(np.max(np.abs(worst_tau))) / k),
                     "peak_torque_nm": float(np.max(np.abs(worst_tau))),
                     "natural_hz": w / (2.0 * np.pi),
                     "link_inertia_kgm2": float(inertia[worst_joint])})
    return rows


def joint_compliance_markdown(rows):
    import textwrap
    out = ["| joint stiffness | worst tool error | worst joint | its deflection | peak torque | the joint's own resonance |",
           "| ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %.0f N m/rad | %.2f mm | %d | %.3f deg | %.1f N m | %.1f Hz |" % (
            r["stiffness_nm_per_rad"], r["tool_error_mm"], r["joint"],
            r["joint_deflection_deg"], r["peak_torque_nm"], r["natural_hz"]))
    out.append("")
    stiff, soft = rows[-1], rows[0]
    out.append(textwrap.fill(
        "The error is exactly proportional to the compliance, which is what makes it a different kind "
        "of number from everything else in this README: at %.0f N m/rad it is %.2f mm and at %.0f it "
        "is %.2f mm, and no amount of averaging takes it out because it is not noise. Compare the "
        "encoder's 0.22 mm and the calibration's 2 um: even at the stiffest joint in this sweep the "
        "spring is worth %.2f mm, which is more than the encoder costs, and it is the one error a "
        "calibration cannot touch - a calibration is measured at the torque it is measured at." % (
            stiff["stiffness_nm_per_rad"], stiff["tool_error_mm"], soft["stiffness_nm_per_rad"],
            soft["tool_error_mm"], stiff["tool_error_mm"]),
        width=92))
    out.append("")
    out.append(textwrap.fill(
        "The resonance column is the part that is not an error at all. At %.0f N m/rad the joint the "
        "arm works hardest rings at %.1f Hz with the rest of the arm locked. The rotor sits on the far "
        "side of that spring, so it cannot move this frequency at all - what it adds is a second mode "
        "above it, priced in the section below (`two_inertia_rows`). A spring below the loop's "
        "bandwidth is a stability question; the millimetres above are the accuracy one." % (
            soft["stiffness_nm_per_rad"], soft["natural_hz"]), width=92))
    return "\n".join(out)


def mass_pattern_case(scales=(0.5, 1.5), move=None, masses=None):
    """Which link's mass the answer actually depends on, one link at a time.

    The mass section scales every link together, which is the easy mistake to analyse and not the
    likely one: a real error is one link machined from the wrong stock or modelled with the wrong
    section, not all six wrong by the same factor. This moves one link's mass at a time and re-times
    the same move, so the answer is which link to weigh and which to guess.

    A uniform scale is included for comparison, and the individual rows are not additive - the mass
    matrix is not diagonal in the joint accelerations, so two links wrong at once is not the sum of
    the two rows.
    """
    q0, q1 = SENSITIVITY_MOVE if move is None else move
    base_masses = dynamics.MASSES if masses is None else np.asarray(masses, dtype=float)
    rows = []
    base = dynamics.time_scale_for_torque(q0, q1, masses=base_masses)
    for k in range(len(base_masses)):
        for scale in scales:
            m = base_masses.copy()
            m[k] = m[k] * scale
            out = dynamics.time_scale_for_torque(q0, q1, masses=m)
            rows.append({"link": k + 1, "scale": scale, "duration_s": out["duration_s"],
                         "usage": out["usage"], "fits": bool(out["fits"]),
                         "worst_joint": out["worst_joint"],
                         "usage_delta_pct": 100.0 * (out["usage"] / base["usage"] - 1.0)})
    for scale in scales:
        out = dynamics.time_scale_for_torque(q0, q1, masses=base_masses * scale)
        rows.append({"link": 0, "scale": scale, "duration_s": out["duration_s"],
                     "usage": out["usage"], "fits": bool(out["fits"]),
                     "worst_joint": out["worst_joint"],
                     "usage_delta_pct": 100.0 * (out["usage"] / base["usage"] - 1.0)})
    return {"rows": rows, "base_usage": base["usage"], "base_duration_s": base["duration_s"]}


def mass_pattern_markdown(rep):
    lines = ["| link scaled | scale | move time | peak torque usage | against the assumed masses |",
             "| :--- | ---: | ---: | ---: | ---: |"]
    for r in rep["rows"]:
        label = "every link" if r["link"] == 0 else "link %d" % r["link"]
        lines.append("| %s | %.1fx | %s | %.2f | %+.1f%% |" % (
            label, r["scale"], "%.3f s" % r["duration_s"] if r["fits"] else "does not fit",
            r["usage"], r["usage_delta_pct"]))
    lines.append("")
    single = [r for r in rep["rows"] if r["link"] != 0 and r["scale"] > 1.0]
    worst = max(single, key=lambda r: r["usage_delta_pct"])
    uniform = next(r for r in rep["rows"] if r["link"] == 0 and r["scale"] > 1.0)
    total = sum(r["usage_delta_pct"] for r in single)
    lines.append(textwrap.fill(
        "Making one link half again as heavy costs %.1f%% of the peak torque usage on link %d, which "
        "is the largest share; link 1 costs nothing at all, because it turns about its own axis and "
        "never has to accelerate itself. The six rows add up to %.1f%%, and making every link half "
        "again as heavy costs %.1f%% - the same number, because at a fixed trajectory the torque is "
        "linear in the masses. So the uniform scale in the section above is not a worst case and not "
        "a stand-in: it is the sum, and each link's share is its own weight in the answer. The useful "
        "reading for a design is the split rather than the total - link 3 carries %.0f%% of it, so "
        "that is the one to weigh, and link 1 is the one that can be guessed."
        % (worst["usage_delta_pct"], worst["link"], total, uniform["usage_delta_pct"],
           100.0 * worst["usage_delta_pct"] / uniform["usage_delta_pct"]), width=92))
    return "\n".join(lines)


def mass_sensitivity_crossing(rows):
    """The mass scale at which the move stops fitting its torques, by linear interpolation on usage.

    Usage is close to linear in the mass here, so the crossing is read off the two rows either side of
    one rather than by another bisection of the whole timing.
    """
    below = [r for r in rows if r["fits"]]
    above = [r for r in rows if not r["fits"]]
    if not below or not above:
        return None
    lo = max(below, key=lambda r: r["mass_scale"])
    hi = min(above, key=lambda r: r["mass_scale"])
    span = hi["usage"] - lo["usage"]
    if span <= 0:
        return None
    return lo["mass_scale"] + (1.0 - lo["usage"]) * (hi["mass_scale"] - lo["mass_scale"]) / span


def mass_sensitivity_markdown(rows):
    lines = ["| mass scale | move time | peak torque usage | worst joint |",
             "| ---: | ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| %.1fx | %s | %.2f | %d |" % (
            r["mass_scale"],
            ("%.3f s" % r["duration_s"]) if r["duration_s"] else "does not fit",
            r["usage"], r["worst_joint"]))
    return "\n".join(lines)


def _strip_wall_clock(rep):
    """Drop the per-solve milliseconds from what gets committed, keeping them in the printout.

    ``results/bench.json`` is the artifact a fresh clone has to reproduce, and a wall-clock
    measurement is the one number in it that a re-run cannot. The ratio between the two solvers is
    stable to a few percent and is what the timing section argues from, so it stays. This walks the
    whole document rather than the three places the times are written today, because a key that moves
    is exactly how this got missed the first time.
    """
    if isinstance(rep, dict):
        out = {}
        for k, v in rep.items():
            if k in ("ms_per_solve", "closed_form_ms", "numeric_ms"):
                continue
            if k == "speedup":
                # a wall-clock ratio cannot be committed as a number: it moved from 35x to 30x between
                # two runs of the same code on the same machine, so a committed "about 35x" was a claim
                # the generator itself could not reproduce. A band is what the code does produce.
                out["speedup_band"] = speedup_band(float(v))
                continue
            out[k] = _strip_wall_clock(v)
        return out
    if isinstance(rep, list):
        return [_strip_wall_clock(v) for v in rep]
    return rep


def main():
    import os
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    b = run()
    markdown = to_markdown(b)          # the tables are built while the wall-clock numbers are here
    with open(os.path.join(root, "results", "bench.json"), "w") as fh:
        json.dump(_strip_wall_clock(b), fh, indent=1)
    with open(os.path.join(root, "results", "bench.md"), "w") as fh:
        fh.write(markdown)
    print(markdown)



#: encoder resolutions to price in the closed loop, counts per revolution
ENCODER_COUNTS = (None, 16384, 4096, 1024)
#: the bandwidth the encoder comparison runs at, Hz. Low on purpose: at 10 Hz this loop is already at
#: its torque limit with exact feedback, so resolution is not separable from saturation there.
ENCODER_BANDWIDTH_HZ = 2.0


def encoder_tracking(move=SENSITIVITY_MOVE, counts=ENCODER_COUNTS,
                     bandwidth_hz=ENCODER_BANDWIDTH_HZ, payload_kg=0.0):
    """What the encoder does inside the loop, not only outside it.

    The Limits price joint resolution in the solver, the path check and the demo, and say it is not
    modelled anywhere else. The controller is that elsewhere, and it is a different kind of cost: a
    drive with an encoder has no true velocity, it differentiates the position it measures, so a
    quantised encoder puts steps into the damping term as well as into the error.

    The loop here is not at its torque limit with exact feedback (peak usage below 1), which is the
    only regime where the comparison is about resolution rather than about a saturated drive: on the
    loaded move above, at 10 Hz, the exact loop already sits at 100% and every row would say 100%.
    """
    from . import control
    q0, q1 = move
    ts = dynamics.time_scale_for_torque(q0, q1, payload_kg=payload_kg, samples=51)["scale"]
    if ts is None:
        raise ValueError("this move does not fit the torque limits at any pace this sweeps")
    rows = []
    for c in counts:
        r = control.track(q0, q1, bandwidth_hz=bandwidth_hz, law="pd_gravity", payload_kg=payload_kg,
                          time_scale=ts, encoder_counts=c)
        rows.append({"counts": c, "bandwidth_hz": bandwidth_hz,
                     "peak_tool_error_mm": r["peak_tool_error_mm"],
                     "rms_tool_error_mm": r["rms_tool_error_mm"],
                     "peak_torque_usage": r["peak_torque_usage"]})
    base = rows[0]
    for r in rows:
        r["peak_vs_exact"] = r["peak_tool_error_mm"] / base["peak_tool_error_mm"]
        r["rms_vs_exact"] = r["rms_tool_error_mm"] / base["rms_tool_error_mm"]
        r["torque_vs_exact"] = r["peak_torque_usage"] / base["peak_torque_usage"]
    return {"rows": rows, "time_scale": float(ts), "bandwidth_hz": bandwidth_hz,
            "payload_kg": float(payload_kg)}


def encoder_filter(counts=4096, taus=(0.0, 0.001, 0.002, 0.005, 0.010),
                   move=SENSITIVITY_MOVE, bandwidth_hz=ENCODER_BANDWIDTH_HZ, payload_kg=0.0):
    """The filter a real drive puts between the encoder and its damping term.

    The section above shows what a quantised encoder costs the loop when the velocity is a difference
    of two rounded counts divided by the loop period: 66% more torque at 4096 counts and the same tool
    error. That is a property of the differentiator, not of the encoder, so the fix a drive actually
    uses is a filter on the measured velocity. This is that filter: first order, time constant ``tau``,
    and the trade is a lag of ``tau`` against the steps it removes.
    """
    from . import control
    q0, q1 = move
    ts = dynamics.time_scale_for_torque(q0, q1, payload_kg=payload_kg, samples=51)["scale"]
    if ts is None:
        raise ValueError("this move does not fit the torque limits at any pace this sweeps")
    exact = control.track(q0, q1, bandwidth_hz=bandwidth_hz, law="pd_gravity",
                          payload_kg=payload_kg, time_scale=ts)
    rows = []
    for tau in taus:
        r = control.track(q0, q1, bandwidth_hz=bandwidth_hz, law="pd_gravity", payload_kg=payload_kg,
                          time_scale=ts, encoder_counts=counts, derivative_filter_s=tau)
        rows.append({"tau_s": tau, "counts": counts,
                     "peak_tool_error_mm": r["peak_tool_error_mm"],
                     "rms_tool_error_mm": r["rms_tool_error_mm"],
                     "peak_torque_usage": r["peak_torque_usage"],
                     "torque_vs_exact": r["peak_torque_usage"] / exact["peak_torque_usage"],
                     "peak_vs_exact": r["peak_tool_error_mm"] / exact["peak_tool_error_mm"]})
    return {"counts": counts, "bandwidth_hz": bandwidth_hz, "rows": rows,
            "exact": {"peak_tool_error_mm": exact["peak_tool_error_mm"],
                      "rms_tool_error_mm": exact["rms_tool_error_mm"],
                      "peak_torque_usage": exact["peak_torque_usage"]}}


def encoder_interpolation(counts=4096, factors=(1, 4, 16), move=SENSITIVITY_MOVE,
                          bandwidth_hz=ENCODER_BANDWIDTH_HZ, payload_kg=0.0):
    """What interpolating inside a count buys, against what the count itself costs.

    The Limits said the encoder model had no interpolation. A drive that interpolates resolves the
    joint to ``counts * factor`` positions instead of ``counts``: quadrature gives 4 from the same
    two channels, and an interpolating drive reads the analog signals for 16 or more. This is that
    factor and nothing else - the rounding is still rounding, at a finer step - so the table answers
    one question and leaves the rest alone: does the loop's 66% torque ask at 4096 counts go away
    when the resolution does, and at what factor.
    """
    from . import control
    q0, q1 = move
    ts = dynamics.time_scale_for_torque(q0, q1, payload_kg=payload_kg, samples=51)["scale"]
    if ts is None:
        raise ValueError("this move does not fit the torque limits at any pace this sweeps")
    exact = control.track(q0, q1, bandwidth_hz=bandwidth_hz, law="pd_gravity",
                          payload_kg=payload_kg, time_scale=ts)
    rows = []
    for f in factors:
        r = control.track(q0, q1, bandwidth_hz=bandwidth_hz, law="pd_gravity", payload_kg=payload_kg,
                          time_scale=ts, encoder_counts=int(counts) * int(f))
        rows.append({"factor": f, "counts": int(counts) * int(f),
                     "step_rad": 2.0 * math.pi / (int(counts) * int(f)),
                     "peak_tool_error_mm": r["peak_tool_error_mm"],
                     "rms_tool_error_mm": r["rms_tool_error_mm"],
                     "peak_torque_usage": r["peak_torque_usage"],
                     "torque_vs_exact": r["peak_torque_usage"] / exact["peak_torque_usage"],
                     "error_vs_exact": r["peak_tool_error_mm"] / exact["peak_tool_error_mm"]})
    return {"counts": counts, "bandwidth_hz": bandwidth_hz, "rows": rows,
            "exact": {"peak_tool_error_mm": exact["peak_tool_error_mm"],
                      "peak_torque_usage": exact["peak_torque_usage"]}}


def encoder_interpolation_markdown(rep) -> str:
    lines = ["| interpolation | counts | joint step | peak tool error | peak torque usage | torque against the exact loop |",
             "| ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rep["rows"]:
        lines.append("| %dx | %d | %.2e rad | %.2f mm | %.2f | %.2fx |" % (
            r["factor"], r["counts"], r["step_rad"], r["peak_tool_error_mm"],
            r["peak_torque_usage"], r["torque_vs_exact"]))
    return "\n".join(lines)


def encoder_damping_control(zetas=(1.0, 0.8, 0.6, 0.4), counts=4096, move=SENSITIVITY_MOVE,
                            bandwidth_hz=ENCODER_BANDWIDTH_HZ, payload_kg=0.0):
    """The control for the filter's error gain: is it just less damping?

    A first-order filter on the measured velocity lowers the loop's damping at every frequency the
    reference has content at, so the obvious explanation for the smaller tool error is that the loop is
    less damped. This runs the same move at four damping ratios in both loops - exact feedback and the
    4096-count encoder unfiltered - so that explanation can be checked rather than assumed.
    """
    from . import control
    q0, q1 = move
    ts = dynamics.time_scale_for_torque(q0, q1, payload_kg=payload_kg, samples=51)["scale"]
    rows = []
    for z in zetas:
        e = control.track(q0, q1, bandwidth_hz=bandwidth_hz, zeta=z, law="pd_gravity",
                          payload_kg=payload_kg, time_scale=ts)
        u = control.track(q0, q1, bandwidth_hz=bandwidth_hz, zeta=z, law="pd_gravity",
                          payload_kg=payload_kg, time_scale=ts, encoder_counts=counts)
        rows.append({"zeta": z, "exact_peak_mm": e["peak_tool_error_mm"],
                     "exact_torque": e["peak_torque_usage"],
                     "encoder_peak_mm": u["peak_tool_error_mm"],
                     "encoder_torque": u["peak_torque_usage"]})
    return rows


def encoder_damping_markdown(rows):
    lines = ["| damping ratio | exact loop, peak error | unfiltered encoder, peak error |",
             "| ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| %.1f | %.2f mm | %.2f mm |" % (
            r["zeta"], r["exact_peak_mm"], r["encoder_peak_mm"]))
    return "\n".join(lines)


def encoder_filter_markdown(rep):
    lines = ["| derivative filter | peak tool error | rms tool error | peak torque usage | against the exact loop |",
             "| ---: | ---: | ---: | ---: | ---: |"]
    for r in rep["rows"]:
        lines.append("| %s | %.2f mm | %.2f mm | %.0f%% | %.2fx error, %.2fx torque |" % (
            "none" if r["tau_s"] == 0.0 else "%.0f ms" % (1000.0 * r["tau_s"]),
            r["peak_tool_error_mm"], r["rms_tool_error_mm"], 100.0 * r["peak_torque_usage"],
            r["peak_vs_exact"], r["torque_vs_exact"]))
    first, last = rep["rows"][0], rep["rows"][-1]
    lines.append("")
    lines.append(textwrap.fill(
        "Unfiltered, the loop spends %.0f%% of its torque budget on the steps the encoder puts into the "
        "damping term; a %.0f ms filter takes that to %.0f%% - the same budget the exact loop uses - and "
        "the peak tool error goes from %.2f to %.2f mm. The rms error falls too, %.2f to %.2f mm, "
        "because the chatter the steps excited is gone. So resolution is a torque budget only while "
        "nobody filters the derivative, and the price of not filtering is paid in torque rather than in "
        "accuracy." % (
            100.0 * first["peak_torque_usage"], 1000.0 * last["tau_s"],
            100.0 * last["peak_torque_usage"], first["peak_tool_error_mm"],
            last["peak_tool_error_mm"], first["rms_tool_error_mm"], last["rms_tool_error_mm"]),
        width=92))
    return "\n".join(lines)


def encoder_tracking_markdown(rep):
    lines = ["| encoder | peak tool error | rms tool error | peak torque usage | against the exact loop |",
             "| ---: | ---: | ---: | ---: | ---: |"]
    for r in rep["rows"]:
        label = "exact" if r["counts"] is None else "%d counts" % r["counts"]
        lines.append("| %s | %.2f mm | %.2f mm | %.0f%% | %.2fx error, %.2fx torque |" % (
            label, r["peak_tool_error_mm"], r["rms_tool_error_mm"],
            100.0 * r["peak_torque_usage"], r["peak_vs_exact"], r["torque_vs_exact"]))
    return "\n".join(lines)


#: a small servo rotor, reflected through the reduction: the number the compliance section leaves out
ROTOR_INERTIAS_KGM2 = (1e-5, 5e-5, 1e-4, 5e-4)
GEAR_RATIOS = (1.0, 10.0, 25.0, 50.0, 100.0)


def two_inertia_rows(stiffness_nm_per_rad: float = 1000.0, move=None,
                     rotor_inertias=ROTOR_INERTIAS_KGM2, ratios=GEAR_RATIOS,
                     payload_kg: float = 0.0, samples: int = 41):
    """The rotor on the far side of the joint's spring, which is the mode the section above leaves out.

    The compliance section computes the joint's own resonance as ``sqrt(K / Jl)`` with ``Jl`` the link
    inertia the dynamics already has, and says in its own prose that a reflected rotor would move it.
    It does not: the rotor is on the other side of the spring, so it cannot enter the joint's own
    antiresonance at all. What it adds is a second mode, ``sqrt(K (1/Jm + 1/Jl))`` with
    ``Jm = N^2 J_rotor``, and the pair is the whole of a two-inertia drive: the antiresonance the
    motor feels is the joint's, the resonance is above it by ``sqrt(1 + Jl/Jm)``, and a loop whose
    bandwidth lands between them is looking at the notch.

    The third frequency is the one a rigid-coupling model would give, ``sqrt(K / (Jl + Jm))``, and it
    is below both - which is why adding the rotor as extra inertia on the same node is not the same
    model as putting it behind the spring.
    """
    from . import timing
    if move is None:
        move = SENSITIVITY_MOVE
    q0, q1 = move
    mv = timing.move(q0, q1, samples=samples)
    ts = np.asarray(mv["t"], dtype=float)
    qs = np.asarray(mv["q"], dtype=float)
    qd = np.gradient(qs, ts, axis=0)
    qdd = np.gradient(qd, ts, axis=0)
    taus = np.asarray([dynamics.inverse_dynamics(qs[i], qd[i], qdd[i], payload_kg=payload_kg)
                       for i in range(len(ts))])
    worst = int(np.argmax(np.max(np.abs(taus), axis=0)))
    inertia = np.diag(dynamics.inertia_matrix(qs[int(np.argmax(np.abs(taus[:, worst])))],
                                              payload_kg=payload_kg))
    jl = float(inertia[worst])
    rows = []
    for n in ratios:
        for jr in rotor_inertias:
            jm = n * n * jr
            w_a = math.sqrt(stiffness_nm_per_rad / jl)
            w_r = math.sqrt(stiffness_nm_per_rad * (1.0 / jm + 1.0 / jl))
            w_rigid = math.sqrt(stiffness_nm_per_rad / (jl + jm))
            rows.append({"ratio": n, "rotor_kgm2": jr, "motor_kgm2": jm, "link_kgm2": jl,
                         "joint": worst + 1,
                         "antiresonance_hz": w_a / (2.0 * math.pi),
                         "resonance_hz": w_r / (2.0 * math.pi),
                         "rigid_hz": w_rigid / (2.0 * math.pi),
                         "split": math.sqrt(1.0 + jl / jm),
                         "motor_over_link": jm / jl})
    return rows


def two_inertia_markdown(rows):
    import textwrap
    out = ["| reduction | rotor | reflected to the joint | link | antiresonance | resonance | split | a rigid coupling would say |",
           "| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %.0f:1 | %.0f g cm2 | %.3f kg m2 | %.4f kg m2 | %.1f Hz | %.1f Hz | %.2f | %.1f Hz |" % (
            r["ratio"], 1e7 * r["rotor_kgm2"], r["motor_kgm2"], r["link_kgm2"],
            r["antiresonance_hz"], r["resonance_hz"], r["split"], r["rigid_hz"]))
    out.append("")
    def pick(ratio, rotor):
        return next(r for r in rows
                    if abs(r["ratio"] - ratio) < 1e-9 and abs(r["rotor_kgm2"] - rotor) < 1e-15)
    direct = pick(1.0, 1e-4)
    geared = pick(50.0, 1e-4)
    out.append(textwrap.fill(
        "The antiresonance is %.1f Hz in every row, because it is the joint's spring against the link "
        "and the rotor sits on the far side of that spring, where it cannot change it. What the "
        "reduction buys is the split above it. A %.0f g cm2 rotor direct-driven is %.4f of the link's "
        "inertia, so the second mode is at %.0f Hz and the drive is a motor on a soft joint; the same "
        "rotor at %.0f:1 reflects %.3f kg m2, %.2f times the link, and the two modes collapse to "
        "%.1f and %.1f Hz. So a gearbox does not lower the joint's resonance - it fills in the notch "
        "above it, and past about 25:1 the pair is a single rigid body on the joint's spring." % (
            rows[0]["antiresonance_hz"], 1e7 * direct["rotor_kgm2"], direct["motor_over_link"],
            direct["resonance_hz"], geared["ratio"], geared["motor_kgm2"],
            geared["motor_over_link"], geared["antiresonance_hz"], geared["resonance_hz"]),
        width=92))
    out.append("")
    out.append(textwrap.fill(
        "The last column is the model this replaces. Adding the reflected rotor to the link's own node "
        "- the obvious way to include it - gives %.1f Hz at %.0f:1, %.0f%% below the antiresonance "
        "and nowhere near the resonance, because a mass on the same node can only slow the joint down "
        "while a mass behind the spring adds a mode above it. Neither frequency is in the loop this "
        "repository simulates: its bandwidth is 2 Hz, well under the %.1f Hz antiresonance, so the "
        "notch is a design constraint here only for an arm asked to run faster than its joint." % (
            geared["rigid_hz"], geared["ratio"],
            100.0 * (1.0 - geared["rigid_hz"] / geared["antiresonance_hz"]),
            rows[0]["antiresonance_hz"]), width=92))
    return "\n".join(out)


#: the links as tubes: outer radius is the capsule radius the collision model already assumes, and
#: the wall and the material are what would have to be true for the links to be aluminium tubes
LINK_TUBES = (("base column", 0.12, 0.055), ("upper arm", 0.30, 0.045),
              ("forearm", 0.26, 0.035), ("wrist housing", 0.08, 0.030))
LINK_WALL_M = 0.002
LINK_MODULUS_PA = 70.0e9
LINK_DENSITY_KG_M3 = 2700.0


def link_second_moment_m4(outer_m: float, wall_m: float = LINK_WALL_M) -> float:
    """``pi/4 (ro^4 - ri^4)``: a tube's bending second moment about a diameter."""
    if outer_m <= wall_m:
        raise ValueError("the wall has to be thinner than the tube")
    return math.pi / 4.0 * (outer_m ** 4 - (outer_m - wall_m) ** 4)


#: a belt between the motor and the joint. Both are supplied, like the rotor's inertia and the
#: friction: the tensile stiffness EA of an HTD-5M belt of a plausible width, N, and the pulley radius
#: it runs on, m. Nothing in this repository knows which belt the design has, which is why this is a
#: sweep and not a value.
BELT_EA_N = (2.0e4, 5.0e4, 1.0e5, 2.0e5, 5.0e5)
BELT_RADII_M = (0.015, 0.025, 0.040)
BELT_LENGTH_M = 0.25


def belt_stiffness_nm_per_rad(ea_n: float, length_m: float, radius_m: float) -> float:
    """A belt is a spring in series with the joint: ``EA / L`` along the belt, times ``r^2`` at the pulley.

    The belt's own tensile stiffness is a force per unit stretch; wrapped round a pulley of radius
    ``r``, a joint rotation ``q`` stretches it by ``r q``, so the torque it takes is
    ``EA r^2 q / L`` and its rotational stiffness is ``EA r^2 / L``. Two springs in series is
    ``k1 k2 / (k1 + k2)``, and the softer one carries the deflection.
    """
    if ea_n <= 0.0 or length_m <= 0.0 or radius_m < 0.0:
        raise ValueError("a belt has a positive stiffness, a positive length and a radius")
    return ea_n / length_m * radius_m ** 2


#: a belt's mass per metre, for a 9 to 25 mm HTD-5M: supplied, like every other belt number here, and
#: swept rather than picked because no belt is specified
BELT_MASS_PER_M = (0.05, 0.10, 0.20)
#: the tension in the tight span, from the joint's own rated torque of 12 N m through the pulley radii
#: above - 12 / 0.025 = 480 N at the 25 mm pulley - down to a slack belt
BELT_TENSIONS_N = (480.0, 240.0, 120.0, 60.0, 30.0)


def belt_span_hz(tension_n: float, mass_per_m: float, span_m: float) -> float:
    """A belt span is a string: ``f = sqrt(T / mu) / (2 L)``.

    The belt section prices the belt as a spring, which is what it is for the joint's mode - but a span
    between two pulleys is also a stretched string, and a string has a transverse mode of its own. The
    Limits name both halves as absent ("its span mode and its tension"), and neither needs a new
    measurement: the tension is the joint's torque over the pulley radius, and the mass per metre is a
    belt's, which is supplied and swept.
    """
    if tension_n <= 0.0 or mass_per_m <= 0.0 or span_m <= 0.0:
        raise ValueError("a string has a positive tension, mass and length")
    return math.sqrt(tension_n / mass_per_m) / (2.0 * span_m)


def belt_span_rows(tensions=BELT_TENSIONS_N, masses=BELT_MASS_PER_M,
                   length_m: float = BELT_LENGTH_M, joint_mode_hz: float = 11.4) -> list[dict]:
    """Where a belt stops being a spring and starts being a string.

    The span is taken as half the belt's pitch length, which is the free length between two equal
    pulleys, and the belt's own mode is compared with the joint's - the mode the belt section reports
    for the same joint, 11.4 Hz at the joint's assumed 1000 N m/rad. If the span mode is an order of
    magnitude above it, the belt is a spring and the section above is the whole story; the bottom of
    the sweep is where that stops being true.
    """
    span = 0.5 * length_m
    rows = []
    for tension in tensions:
        for mass in masses:
            hz = belt_span_hz(tension, mass, span)
            rows.append({"tension_n": tension, "mass_per_m": mass, "span_m": span,
                         "span_hz": hz, "over_joint": hz / joint_mode_hz})
    return rows


def belt_span_markdown(rows) -> str:
    import textwrap
    out = ["| tension in the tight span | belt mass per metre | span | the span's own mode | against the joint's 11.4 Hz |",
           "| ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %.0f N | %.2f kg/m | %.0f mm | %.0f Hz | %.0fx |" % (
            r["tension_n"], r["mass_per_m"], 1000.0 * r["span_m"], r["span_hz"],
            r["over_joint"]))
    out.append("")
    lo = min(rows, key=lambda r: r["span_hz"])
    hi = max(rows, key=lambda r: r["span_hz"])
    out.append(textwrap.fill(
        "Across the sweep the span's own mode runs from %.0f Hz - a slack belt at 30 N on the heaviest "
        "one - to %.0f Hz, against the joint's 11.4 Hz mode and the 2.0 to 13.3 Hz the belt section "
        "reports for the joint on a 50:1 drive. So over the range a drive actually runs at, the belt is "
        "a spring and not a string: at the top of the sweep its transverse mode is %.0f times the "
        "joint's, which is why the stiffness section's single spring is the right model. The bottom of "
        "the sweep is where that thins out - a slack belt on a heavy one is %.0f times the joint's mode "
        "rather than %.0f - and the scaling is a square root, so halving the tension costs 29%% of the "
        "frequency and doubling the belt's mass the same. A slack belt is therefore the thing to watch, "
        "not a heavy one, and a tensioned one never gets near the joint's own mode." % (
            lo["span_hz"], hi["span_hz"], hi["over_joint"], lo["over_joint"],
            hi["over_joint"]), width=92))
    return "\n".join(out)


def belt_rows(eas=BELT_EA_N, radii=BELT_RADII_M, length_m: float = BELT_LENGTH_M,
              joint_nm_per_rad: float = 1000.0, ratio: float = 50.0,
              rotor_kgm2: float = 1e-4) -> list[dict]:
    """Where a belt stops being a coupling and becomes the joint's spring.

    The Limits name the belt and the coupling as what is not modelled, and the honest way to put one in
    is not to pick a stiffness: no belt is measured here and none is specified. What is swept is the
    range an HTD-5M belt of a plausible width spans, on the pulley radii that fit this joint, against
    the 1000 N m/rad the sections above assume the joint's own compliance to be.

    The link inertia comes from the two-inertia section rather than from a second computation, so the
    resonance below is the same mode that section reports.
    """
    above = two_inertia_rows(ratios=(ratio,), rotor_inertias=(rotor_kgm2,))[0]
    jl = above["link_kgm2"]
    jm = above["motor_kgm2"]
    rows = []
    for ea in eas:
        for radius in radii:
            k_belt = belt_stiffness_nm_per_rad(ea, length_m, radius)
            k_series = k_belt * joint_nm_per_rad / (k_belt + joint_nm_per_rad)
            omega = math.sqrt(k_series * (1.0 / jm + 1.0 / jl))
            rows.append({"ea_n": ea, "radius_m": radius, "belt_nm_per_rad": k_belt,
                         "series_nm_per_rad": k_series,
                         "belt_share": (1.0 / k_belt) / (1.0 / k_belt + 1.0 / joint_nm_per_rad),
                         "resonance_hz": omega / (2.0 * math.pi),
                         "joint_only_hz": above["resonance_hz"]})
    return rows


def belt_markdown(rows, joint_nm_per_rad: float = 1000.0, ratio: float = 50.0) -> str:
    out = ["| belt EA | pulley radius | the belt's stiffness | in series with the joint | the belt's share of the compliance | resonance at %.0f:1 | the joint alone |" % ratio,
           "| ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %.0f kN | %.0f mm | %.0f N m/rad | %.0f N m/rad | %.0f%% | %.1f Hz | %.1f Hz |" % (
            r["ea_n"] / 1e3, 1000.0 * r["radius_m"], r["belt_nm_per_rad"],
            r["series_nm_per_rad"], 100.0 * r["belt_share"], r["resonance_hz"],
            r["joint_only_hz"]))
    return "\n".join(out)


#: the tool the compliance section sweeps: a mass at a lever arm from the flange. Both are supplied,
#: because this package has no tool drawing - the payload elsewhere in the file is a mass added to the
#: last link, which is the same thing only at zero lever arm
TOOL_MASS_KG = 0.5
TOOL_LENGTHS_M = (0.05, 0.1, 0.2)
TOOL_STIFFNESS = (1.0e3, 1.0e4, 1.0e5, 1.0e6)

#: gravity, for the tool's own moment about the flange
GRAVITY_M_S2 = 9.81


#: the wrist offsets the section sweeps, m: the distance along the fourth axis between the wrist
#: centre and the roll joint, which is what an offset wrist has and this arm does not
WRIST_OFFSETS_M = (0.0, 0.002, 0.005, 0.010, 0.015, 0.020)

#: three poses to run each offset on, so a single unlucky configuration cannot carry the table
OFFSET_WRIST_POSES = (
    (0.3, -0.4, 0.5, 0.2, -0.3, 0.4),
    (0.0, 0.2, -0.6, 0.1, 0.5, -0.2),
    (-0.5, 0.3, 0.4, -0.2, 0.6, 0.1),
)


def offset_wrist_rows(offsets=WRIST_OFFSETS_M, poses=OFFSET_WRIST_POSES) -> list:
    """What the spherical closed form is worth on an arm whose wrist axes do not meet.

    The Limits say the closed form depends on the spherical wrist and that an offset wrist needs a
    different derivation. This prices the assumption instead of restating it: the arm is given an
    offset along the fourth axis, a pose is built from a known joint vector, and the closed form is
    asked for that pose as though the wrist were still spherical. What comes back is a joint vector,
    and the number is where its tool actually lands.
    """
    rows = []
    for offset in offsets:
        errors, solved, numeric = [], [], []
        for pose in poses:
            q = np.array(pose, dtype=float)
            T = rb.forward(q, offset)
            sols = ik.analytic(T)
            solved.append(len(sols))
            if sols:
                errs = [float(np.linalg.norm(rb.forward(np.array(s), offset)[:3, 3] - T[:3, 3]))
                        for s in sols]
                errors.append(min(errs))
            num = ik.solve_numeric(T, q + 0.1)
            qn = np.asarray(num["q"] if isinstance(num, dict) else num, dtype=float)
            numeric.append(float(np.linalg.norm(rb.forward(qn, offset)[:3, 3] - T[:3, 3])))
        rows.append({"offset_mm": 1000.0 * offset,
                     "solved_of": "%d/%d" % (sum(1 for n in solved if n), len(solved)),
                     "solutions": min(solved),
                     "error_mm": 1000.0 * max(errors) if errors else None,
                     "over_offset": (max(errors) / offset) if (errors and offset > 0.0) else None,
                     "numeric_mm": 1000.0 * max(numeric)})
    return rows


def offset_wrist_markdown(rows) -> str:
    out = ["| wrist offset (mm) | poses the closed form answers | worst tool error (mm) "
           "| error / offset | `solve_numeric`'s error (mm) |",
           "| ---: | :---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %.0f | %s | %s | %s | %.2f |"
                   % (r["offset_mm"], r["solved_of"],
                      "-" if r["error_mm"] is None else "%.2f" % r["error_mm"],
                      "-" if r["over_offset"] is None else "%.6f" % r["over_offset"],
                      r["numeric_mm"]))
    out.append("")
    import textwrap
    first = rows[0]
    worst = max(rows, key=lambda r: r["offset_mm"])
    exact = [r for r in rows if r["over_offset"] is not None]
    out.append(textwrap.fill(
        "The control is the first row: at zero offset the closed form is exact to the last digit and "
        "returns %d solutions on every pose, which is what every number in this file rests on. Give "
        "the wrist an offset and the answer is wrong by exactly the offset - %.6f times it on all "
        "three poses at every offset where a solution exists - because the spherical solver places "
        "the wrist centre correctly and then puts the tool a distance `d` from where it belongs. That "
        "is a property of the derivation rather than of this arm: the closed form solves for the "
        "wrist centre, and an offset moves the tool without moving the centre."
        % (first["solutions"], exact[1]["over_offset"] if len(exact) > 1 else 0.0), width=92))
    out.append("")
    out.append(textwrap.fill(
        "The second thing the table says is worse than a wrong answer: past %.0f mm of offset the "
        "closed form stops answering on some poses entirely - no joint vector satisfies the pose it "
        "was given - so a caller that checks for `None` and a caller that does not are both wrong, "
        "one silently and one loudly. And the numeric path is not a way out: `solve_numeric` fits the "
        "same spherical model, so its answer is displaced by the same `d`, which is why its column is "
        "the offset to two decimals rather than zero. An offset wrist needs a different derivation "
        "for both paths, which is what the Limits say and what this table now measures."
        % ([r for r in rows if r["solved_of"] != "3/3"][0]["offset_mm"]
           if any(r["solved_of"] != "3/3" for r in rows) else worst["offset_mm"]), width=92))
    return "\n".join(out)


def tool_compliance_rows(lengths=TOOL_LENGTHS_M, stiffnesses=TOOL_STIFFNESS,
                         mass_kg: float = TOOL_MASS_KG):
    """What the tool's own compliance costs, which the Limits say is absent.

    The Limits bound the link's bending against the joint's spring and leave the tool out. A tool is a
    mass at a lever arm from the flange, and it hangs on whatever holds it: a gripper, a force sensor,
    a tool changer. That is a second spring in series with the joint's, and it costs twice - statically,
    because the tool's own weight times its arm is a moment the tool's compliance turns into an angle,
    and dynamically, because the tool is a mass on that spring with its own mode.

    Both are swept rather than asserted: no tool is specified here, so the mass is a value and the arm
    and the stiffness are ranges. The stiffest row is the control - a rigid tool has to leave the
    joint's numbers alone.

    The joint's side of the comparison is the row this file already publishes at 1000 N m/rad, taken
    from ``joint_compliance_case`` rather than typed in.
    """
    joint = [r for r in joint_compliance_case(stiffnesses=(1000.0,))][0]
    rows = []
    for length in lengths:
        for k in stiffnesses:
            j_tool = mass_kg * length ** 2
            tip = mass_kg * GRAVITY_M_S2 * length ** 2 / k
            rows.append({"length_m": length, "stiffness_nm_per_rad": k, "mass_kg": mass_kg,
                         "tool_error_mm": 1000.0 * tip,
                         "tool_error_um": 1.0e6 * tip,
                         "against_joint": joint["tool_error_mm"] / (1000.0 * tip),
                         "tool_hz": float(np.sqrt(k / j_tool)) / (2.0 * np.pi),
                         "joint_hz": joint["natural_hz"],
                         "joint_error_mm": joint["tool_error_mm"],
                         "tool_inertia_kgm2": j_tool})
    return rows


def tool_compliance_markdown(rows) -> str:
    import textwrap
    out = ["| tool length | tool stiffness | tip error from the tool | the joint's own error against it "
           "| the tool's mode | the joint's mode | the tool's mode against it |",
           "| ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %.0f mm | %.0f N m/rad | %.1f um | %.0fx smaller | %.0f Hz | %.1f Hz | %.1fx |" % (
            1000.0 * r["length_m"], r["stiffness_nm_per_rad"], r["tool_error_um"],
            r["against_joint"], r["tool_hz"], r["joint_hz"], r["tool_hz"] / r["joint_hz"]))
    out.append("")
    soft = min(rows, key=lambda r: r["tool_hz"])
    stiff = max(rows, key=lambda r: (r["stiffness_nm_per_rad"], r["length_m"]))
    link_hz = min(r["bending_hz"] for r in link_bending_rows())
    worst_tip = max(rows, key=lambda r: r["tool_error_mm"])
    out.append(textwrap.fill(
        "The stiffest row is the control: at %.0f N m/rad the tool moves the tip by %.1f um, which is "
        "nothing, so anything the softer rows show is the tool and not the arithmetic. As an accuracy "
        "term the tool is never the story - the worst row in the sweep, %.0f mm on %.0f N m/rad, is "
        "%.0f times smaller than the %.2f mm the joint's own 1000 N m/rad spring puts there, and the "
        "tool is the one of the two you can change by choosing a different gripper. As a dynamic term "
        "it is the other way round: at the softest and longest it resonates at %.0f Hz, %.1f times the "
        "joint's %.1f Hz and below the %.0f Hz the link's own bending gives, so a soft tool is a mode "
        "between the joint spring and the structure - and it is the only mode in this file that a "
        "gripper choice moves by a factor of a hundred. Which of the two halves matters depends on the "
        "loop's bandwidth, which is a separate section; what is closed here is that the tool's "
        "compliance is negligible as an error at any stiffness this sweep covers and is not negligible "
        "as a mode at the soft end."
        % (stiff["stiffness_nm_per_rad"], stiff["tool_error_um"], 1000.0 * worst_tip["length_m"],
           worst_tip["stiffness_nm_per_rad"], worst_tip["against_joint"],
           worst_tip["joint_error_mm"], soft["tool_hz"], soft["tool_hz"] / soft["joint_hz"],
           soft["joint_hz"], link_hz), width=92))
    return "\n".join(out)



def link_bending_rows(tubes=LINK_TUBES, masses=None, wall_m: float = LINK_WALL_M,
                      modulus_pa: float = LINK_MODULUS_PA,
                      density_kg_m3: float = LINK_DENSITY_KG_M3,
                      payload_kg: float = 0.0) -> list[dict]:
    """The link as a spring, which the two-inertia section says is the one thing still not modelled.

    A link is a cantilever with the rest of the arm hanging off its end, so it has a first bending mode
    and a static droop, and both are computable from the geometry the collision model already assumes
    - the capsule radius as the tube's outer radius, a 2 mm wall, aluminium. Rayleigh's method with a
    tip mass gives ``w = sqrt(3 E I / (L^3 (m_tip + 0.24 m_link)))``, the 0.24 being the beam's own
    effective mass, and the droop under that mass is ``m_tip g L^3 / (3 E I)`` plus the link's own
    weight as a distributed load.

    The point is not the number but its size against the joint's: if the link is two orders of
    magnitude stiffer than the joint's spring, then the joint is the spring and the omission is a
    bounded one - and the bound is what this returns.
    """
    masses = dynamics.MASSES if masses is None else np.asarray(masses, dtype=float)
    rows = []
    for i, (name, length_m, radius_m) in enumerate(tubes):
        moment = link_second_moment_m4(radius_m, wall_m)
        area = math.pi * (radius_m ** 2 - (radius_m - wall_m) ** 2)
        m_link = density_kg_m3 * area * length_m
        tip = float(np.sum(masses[i + 1:])) + payload_kg
        effective = tip + 0.24 * m_link
        omega = math.sqrt(3.0 * modulus_pa * moment / (length_m ** 3 * effective))
        droop = (tip * dynamics.G * length_m ** 3 / (3.0 * modulus_pa * moment)
                 + m_link * dynamics.G * length_m ** 3 / (8.0 * modulus_pa * moment))
        rows.append({"link": name, "length_m": length_m, "radius_m": radius_m,
                     "moment_m4": moment, "link_mass_kg": m_link, "tip_mass_kg": tip,
                     "bending_hz": omega / (2.0 * math.pi), "droop_m": droop})
    return rows


def link_bending_markdown(rows) -> str:
    out = ["| link | length | tube | its own mass | the mass beyond it | bending frequency | droop at its tip |",
           "| --- | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %s | %.0f mm | %.0f mm od | %.2f kg | %.2f kg | %.0f Hz | %.4f mm |" % (
            r["link"], 1000.0 * r["length_m"], 2000.0 * r["radius_m"], r["link_mass_kg"],
            r["tip_mass_kg"], r["bending_hz"], 1000.0 * r["droop_m"]))
    out.append("")
    softest = min(rows, key=lambda r: r["bending_hz"])
    total = sum(r["droop_m"] for r in rows)
    out.append(textwrap.fill(
        "The softest link is the %s at %.0f Hz, and every one of them is far above the %.1f Hz the "
        "joint's own spring puts on this arm - so the joint is the spring and the link is a stiff "
        "member hanging off it, which is the answer the two-inertia section's omission needed. The "
        "droops are smaller still: %.4f mm at the tool for the four of them together, against the "
        "3.76 mm the joint's own compliance puts there at 1000 N m/rad and the 0.002 mm a "
        "three-pose calibration leaves. Link bending is the smallest of the four error sources in "
        "this file and the only one no calibration could remove." % (
            softest["link"], softest["bending_hz"], 11.4, 1000.0 * total), width=92))
    out.append("")
    out.append(textwrap.fill(
        "What would swap them is a link far more slender than this one: the upper arm's second "
        "moment would have to fall by a factor of about 900, which for the same wall is an 11 mm tube "
        "instead of a 90 mm one, before its bending mode reached the joint's 11.4 Hz. The place "
        "it does come close is the direct-drive row of the two-inertia table: at 1:1 with a 100 g cm2 "
        "rotor that resonance is 1592 Hz and with a 5000 g cm2 one 225, so the first of those is "
        "above the upper arm's %.0f Hz and the second below it - a direct-drive arm is link-limited "
        "before it is joint-limited, and a geared one is the other way round at every rotor in the "
        "table. This arm is the geared case." % (softest["bending_hz"],), width=92))
    return "\n".join(out)




#: gear ratios the arm's own modes are computed at
ARM_MODE_RATIOS = (10.0, 50.0, 100.0)


def _flexible_joint_modes(link_inertia, motor_kgm2: float, stiffness_nm_per_rad: float,
                          diagonal_only: bool = False, tool_kgm2: float = 0.0,
                          tool_stiffness_nm_per_rad=None):
    """The flexible modes of the whole arm as a flexible-joint chain, in Hz, ascending.

    ``link_inertia`` is the arm's own joint-space inertia at a pose, so the assembly is
    ``M = diag(Jm) + link inertia`` over the two sets of coordinates and ``K`` is the joint springs
    between each motor and its link. Joint 1's stator is bolted to the pedestal, so its motor is not a
    coordinate - which leaves five rigid-body modes, one per free joint, where a distal link swings
    about its own axis with its spring undeflected. Those are real and are not modes of interest; the
    six that remain are the arm's.
    """
    n = link_inertia.shape[0]
    m = n - 1
    has_tool = tool_kgm2 > 0.0 and tool_stiffness_nm_per_rad
    size = m + n + (1 if has_tool else 0)
    M = np.zeros((size, size))
    K = np.zeros((size, size))
    for i in range(m):
        M[i, i] = motor_kgm2
    M[m:m + n, m:m + n] = np.diag(np.diag(link_inertia)) if diagonal_only else link_inertia
    for i in range(n):
        K[m + i, m + i] += stiffness_nm_per_rad
        if i == 0:
            continue
        K[i - 1, i - 1] += stiffness_nm_per_rad
        K[i - 1, m + i] -= stiffness_nm_per_rad
        K[m + i, i - 1] -= stiffness_nm_per_rad
    if has_tool:
        #: the tool is one more coordinate on the far side of its own mount, hung off the last link:
        #: the flange is the last link's coordinate and the tool's stiffness ties the two together.
        tool = size - 1
        flange = m + n - 1
        M[tool, tool] = tool_kgm2
        K[tool, tool] += tool_stiffness_nm_per_rad
        K[flange, flange] += tool_stiffness_nm_per_rad
        K[tool, flange] -= tool_stiffness_nm_per_rad
        K[flange, tool] -= tool_stiffness_nm_per_rad
    w2 = np.sort(np.real(np.linalg.eigvals(np.linalg.solve(M, K))))
    hz = np.sqrt(np.maximum(w2, 0.0)) / (2.0 * math.pi)
    # the rigid-body modes come out at machine zero; they are the five free joints
    return hz[hz > 1e-6 * max(hz.max(), 1.0)]


def arm_mode_rows(move=None, stiffness_nm_per_rad: float = 1000.0, ratio: float = 50.0,
                  rotor_kgm2: float = 1e-4, payload_kg: float = 0.0) -> list[dict]:
    """The arm's own modes, beside the per-joint numbers the two-inertia section prints.

    The Limits say the coupling is still absent, and the sections either side of this one price the
    joint's spring and the link's bending one at a time. A flexible-joint arm is a chain of springs
    between the motor inertias and the links, and its modes are the eigenvalues of that chain, not one
    number per joint: the off-diagonal terms of the arm's inertia matrix couple the joints, and the
    same assembly with that matrix diagonalised is exactly the model the per-joint numbers imply. So
    the diagonal rows are the control - they have to reproduce the antiresonances and resonances the
    other section prints - and the difference between the two is the coupling.
    """
    if move is None:
        move = SENSITIVITY_MOVE
    q0 = np.asarray(move[0], dtype=float)
    link = dynamics.inertia_matrix(q0, payload_kg=payload_kg)
    motor = ratio * ratio * rotor_kgm2
    full = _flexible_joint_modes(link, motor, stiffness_nm_per_rad)
    diag = _flexible_joint_modes(link, motor, stiffness_nm_per_rad, diagonal_only=True)
    per_joint = np.sqrt(stiffness_nm_per_rad * (1.0 / motor + 1.0 / np.diag(link))) / (2.0 * math.pi)
    rows = []
    for i, (f, d) in enumerate(zip(full, diag)):
        rows.append({"mode": i + 1, "arm_hz": float(f), "diagonal_hz": float(d),
                     "shift_pct": 100.0 * (float(f) / float(d) - 1.0),
                     "ratio": ratio, "motor_kgm2": motor})
    return rows


#: the tool the compliance section sweeps, as an inertia about the flange axis: the same 0.5 kg on the
#: same three arms, since a mass at a lever is the inertia the chain wants.
TOOL_INERTIAS_KGM2 = tuple(TOOL_MASS_KG * L ** 2 for L in TOOL_LENGTHS_M)


def tool_mode_rows(move=None, stiffness_nm_per_rad: float = 1000.0, ratio: float = 50.0,
                   rotor_kgm2: float = 1e-4, inertias=TOOL_INERTIAS_KGM2,
                   mounts=TOOL_STIFFNESS) -> list:
    """The tool's mode in the arm, against the tool's mode on its own.

    The Limits say the tool's compliance is not in the arm's mode assembly, and the compliance section
    gives the tool a mode of ``sqrt(k / J)`` with the flange held fixed. That is the tool on its own,
    not the tool on this arm: the flange is the sixth link, it is on the far side of joint 6's spring,
    and it gives way. The chain is the same eigenvalue problem as the arm's own modes with one more
    coordinate hung off the last link, so the two numbers are comparable and the difference is the arm.

    The control is the arm with no tool: its own modes have to come back unchanged.
    """
    if move is None:
        move = SENSITIVITY_MOVE
    q0 = np.asarray(move[0], dtype=float)
    link = dynamics.inertia_matrix(q0)
    motor = ratio * ratio * rotor_kgm2
    base = _flexible_joint_modes(link, motor, stiffness_nm_per_rad)
    rows = []
    for j_tool in inertias:
        for mount in mounts:
            modes = _flexible_joint_modes(link, motor, stiffness_nm_per_rad,
                                          tool_kgm2=j_tool,
                                          tool_stiffness_nm_per_rad=mount)
            #: the tool's mode is the one the arm did not have: every frequency in the base set is
            #: still there, so the new one is the frequency with no partner.
            new_mode = min((m for m in modes if not any(abs(m / b - 1.0) < 1e-6 for b in base)),
                           default=float("nan"))
            alone = math.sqrt(mount / j_tool) / (2.0 * math.pi)
            rows.append({"tool_kgm2": j_tool, "mount_nm_per_rad": mount,
                         "tool_hz": float(new_mode), "alone_hz": alone,
                         "first_hz": float(base[0]), "third_hz": float(base[2]),
                         "flange_kgm2": float(np.diag(link)[-1]),
                         "pulled_pct": 100.0 * (float(new_mode) / alone - 1.0)})
    return rows


def tool_mode_markdown(rows) -> str:
    import textwrap
    out = ["| the tool's inertia | the mount's stiffness | the tool's mode on its own | the same tool on "
           "the arm | the arm pulls it by | the arm's own third mode |",
           "| ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %.2f g m2 | %.0e N m/rad | %.2f Hz | %.2f Hz | %+.1f%% | %.2f Hz |" % (
            1000.0 * r["tool_kgm2"], r["mount_nm_per_rad"], r["alone_hz"], r["tool_hz"],
            r["pulled_pct"], r["third_hz"]))
    out.append("")
    heaviest = max(rows, key=lambda r: r["tool_kgm2"])
    lightest = min(rows, key=lambda r: r["tool_kgm2"])
    stiffest = max(x["mount_nm_per_rad"] for x in rows)
    softest = [r for r in rows if r["tool_kgm2"] == heaviest["tool_kgm2"]
               and r["mount_nm_per_rad"] == min(x["mount_nm_per_rad"] for x in rows)][0]
    heavy_stiff = [r for r in rows if r["tool_kgm2"] == heaviest["tool_kgm2"]
                   and r["mount_nm_per_rad"] == stiffest][0]
    light_stiff = [r for r in rows if r["tool_kgm2"] == lightest["tool_kgm2"]
                   and r["mount_nm_per_rad"] == stiffest][0]
    out.append(textwrap.fill(
        "The third column is the compliance section's number and the fourth is the arm's, and they are "
        "not the same number: on its own the tool's mode has the flange held fixed, and the flange is "
        "joint 6's spring with the wrist's inertia behind it, so the two springs are in series and the "
        "arm always pulls the mode down. The heaviest tool on the softest mount is %.2f Hz on its own "
        "and %.2f Hz on the arm, %.0f%% lower. The stiff end is where it matters most, because the "
        "table above reads as though a stiff tool has no mode to worry about: the heaviest tool on "
        "%.0e N m/rad is %.2f Hz alone and %.2f Hz on the arm, and the lightest is %.2f alone against "
        "%.2f Hz. A mount above about 1e5 N m/rad buys almost nothing, because what limits the mode "
        "from there on is the flange, not the gripper - which is the one thing in this file a gripper "
        "choice cannot fix. So the honest statement of the compliance section's dynamic half is a "
        "ceiling, not a mode: %.0f to %.0f Hz over the whole sweep, whatever the mount, and the "
        "heaviest tool sits at %.2f Hz, between the arm's own first mode at %.2f and its third at "
        "%.2f Hz." % (
            softest["alone_hz"], softest["tool_hz"], -softest["pulled_pct"],
            stiffest, heavy_stiff["alone_hz"], heavy_stiff["tool_hz"],
            light_stiff["alone_hz"], light_stiff["tool_hz"],
            softest["tool_hz"], light_stiff["tool_hz"],
            softest["tool_hz"], softest["first_hz"], softest["third_hz"]), width=92))
    return "\n".join(out)


def arm_mode_markdown(rows) -> str:
    import textwrap
    out = ["| mode | the arm's own mode | the same assembly with the inertia matrix diagonal | the coupling moves it by |",
           "| ---: | ---: | ---: | ---: |"]
    for r in rows:
        out.append("| %d | %.2f Hz | %.2f Hz | %+.1f%% |" % (
            r["mode"], r["arm_hz"], r["diagonal_hz"], r["shift_pct"]))
    return "\n".join(out)

#: payloads the plant carries but the controller was never told about, kg
MISMATCH_PAYLOADS = (0.5, 1.0)
#: bandwidth the mismatch sweep runs at, Hz. 2 Hz, the same loop the encoder section runs, and for the
#: same reason: at 10 Hz this plan is already against the torque limit, so every row would read 100%
#: and the mismatch would be hidden behind the saturation.
MISMATCH_BANDWIDTH_HZ = 2.0


def payload_mismatch(move=SENSITIVITY_MOVE, payloads=MISMATCH_PAYLOADS,
                     bandwidth_hz=MISMATCH_BANDWIDTH_HZ, laws=("pd_gravity", "computed_torque"),
                     payload_kg=0.0, pace=1.0):
    """What the loop does when the arm is carrying something the model does not know about.

    The Limits' sentence is that the controller section closes a loop but only against this same
    model: the plant in every table above is the equations the gains were computed from, so the loop
    is being asked to track a reference on the arm that wrote it. This is the smallest honest step off
    that: the plant carries a payload, the controller believes it carries none. Inertia, Coriolis and
    gravity are all wrong by that mass, which is the shape of a real mismatch - a tool picked up after
    the gains were set, a cable's mass, a part that is not the one in the CAD.

    Each payload is run twice: once with the controller told (its model matches the plant, so the row
    is the control) and once with the controller blind. The difference between the two columns is the
    price of not knowing, separated from the price of the mass itself. The pace is set on the bare arm
    for both, so the same plan is run at every row and ``peak_torque_usage`` says when the plan has
    stopped being the question: a row above 1 is the drive saturating against a load it was not paced
    for, not the loop's tracking error.
    """
    from . import control
    q0, q1 = move
    ts = dynamics.time_scale_for_torque(q0, q1, payload_kg=payload_kg, samples=51)["scale"]
    if ts is None:
        raise ValueError("this move does not fit the torque limits at any pace this sweeps")
    ts = float(ts) * float(pace)
    rows = []
    for p in payloads:
        for law in laws:
            known = control.track(q0, q1, bandwidth_hz=bandwidth_hz, law=law, payload_kg=p,
                                  plant_payload_kg=p, time_scale=ts)
            blind = control.track(q0, q1, bandwidth_hz=bandwidth_hz, law=law, payload_kg=0.0,
                                  plant_payload_kg=p, time_scale=ts)
            rows.append({"plant_payload_kg": float(p), "law": law,
                         "known_peak_mm": known["peak_tool_error_mm"],
                         "known_rms_mm": known["rms_tool_error_mm"],
                         "known_final_mm": known["final_tool_error_mm"],
                         "known_torque": known["peak_torque_usage"],
                         "blind_peak_mm": blind["peak_tool_error_mm"],
                         "blind_rms_mm": blind["rms_tool_error_mm"],
                         "blind_final_mm": blind["final_tool_error_mm"],
                         "blind_torque": blind["peak_torque_usage"],
                         "price_mm": blind["peak_tool_error_mm"] - known["peak_tool_error_mm"]})
    return {"rows": rows, "time_scale": float(ts), "bandwidth_hz": bandwidth_hz,
            "move": [[float(v) for v in q0], [float(v) for v in q1]]}


def payload_mismatch_markdown(rep) -> str:
    lines = ["| payload on the plant | law | peak error, model matches | peak error, model blind | what not knowing costs | peak torque, blind |",
             "| ---: | --- | ---: | ---: | ---: | ---: |"]
    for r in rep["rows"]:
        lines.append("| %.2f kg | %s | %.2f mm | %.2f mm | %+.2f mm | %.0f%% |" % (
            r["plant_payload_kg"], r["law"].replace("_", " "), r["known_peak_mm"],
            r["blind_peak_mm"], r["price_mm"], 100.0 * r["blind_torque"]))
    return "\n".join(lines)


if __name__ == '__main__':
    main()
