"""Following a Cartesian path: a line or a circle, through the solver, with a feed rate.

The kinematics say where the tool can be. A path asks a harder question: can the arm walk from
here to there without the joints jumping to a different solution halfway? The closed form returns
up to eight solutions for every pose, and two adjacent points on a straight line can belong to
different branches, which on a real machine is a lurch that no path planner would accept.

So every point is solved with the previous joint vector as the preferred branch, which is what
keeps the arm on one solution. What comes out is the honest three-part answer: how far the tool
ends up from the path, whether any joint had to move faster than its limit to keep the feed rate,
and where the arm left its own workspace.
"""
import math

import numpy as np

from . import ik, robot as rb


def line(p0, p1, n=101):
    """n points from p0 to p1, both ends included."""
    p0 = np.asarray(p0, dtype=float)
    p1 = np.asarray(p1, dtype=float)
    if n < 2:
        return [p0]
    return [p0 + (p1 - p0) * (k / (n - 1.0)) for k in range(n)]


def circle(centre, radius, n=101, plane="xy", phase=0.0):
    """n points around a circle, the last one equal to the first so the loop closes."""
    c = np.asarray(centre, dtype=float)
    out = []
    for k in range(n):
        a = phase + 2.0 * math.pi * k / (n - 1.0)
        d = np.array([math.cos(a), math.sin(a), 0.0]) * radius
        if plane == "xz":
            d = np.array([d[0], 0.0, d[1]])
        elif plane == "yz":
            d = np.array([0.0, d[0], d[1]])
        out.append(c + d)
    return out


#: the orientation the reach map uses, so a path can be asked for in the same frame as the map
DOWN = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])


def polyline(waypoints, per_segment=21):
    """Straight segments through a list of waypoints, with the shared corner counted once.

    A pick-and-place move is rarely one line: it is a lift, a traverse and a lower, and the question
    is which of those three fails. Concatenating the segments into one point list and following it is
    the same computation `follow` already does, but the corners repeat, so the duplicate is dropped
    and the returned segment boundaries are indices into the list this returns.
    """
    pts = []
    edges = []
    wp = [np.asarray(w, dtype=float) for w in waypoints]
    if len(wp) < 2:
        raise ValueError("a polyline needs at least two waypoints")
    for k in range(len(wp) - 1):
        seg = line(wp[k], wp[k + 1], n=per_segment)
        if pts:
            seg = seg[1:]                       # the corner is already the previous segment's end
        edges.append((len(pts), len(pts) + len(seg) - 1))
        pts.extend(seg)
    return pts, edges


def by_segment(result, edges):
    """Per-segment slice of a ``follow`` result: the point range, and what went wrong inside it."""
    out = []
    for k, (a, b) in enumerate(edges):
        clears = result["clearances_m"][a:b + 1]
        blocked = [i for i in result["blocked"] if a <= i <= b]
        unreachable = [i for i in result["unreachable"] if a <= i <= b]
        out.append({
            "segment": k + 1, "from_point": a + 1, "to_point": b + 1,
            "points": b - a + 1,
            "min_clearance_m": min(clears) if clears else None,
            "blocked_points": len(blocked),
            "unreachable_points": len(unreachable),
            "ok": not blocked and not unreachable,
        })
    return out


def _solve_points(points, R, seed, radii, table=None):
    """Solve every point with the previous joint vector as the preferred branch."""
    q = np.asarray(seed, dtype=float).copy()
    qs, errs, unreachable, gaps = [], [], [], []
    tightest = (0, float("inf"), None)
    for k, p in enumerate(points):
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = p
        r = ik.solve(T, seed=q, prefer=q)
        qs.append(r["q"])
        errs.append(float(np.linalg.norm(rb.forward(r["q"])[:3, 3] - p)))
        if not r["ok"]:
            unreachable.append(k)
        pair, gap = collision_gap(r["q"], radii, table)
        gaps.append(gap)
        if gap < tightest[1]:
            tightest = (k, gap, pair)
        q = r["q"]
    return qs, errs, unreachable, gaps, tightest


def collision_gap(q, radii, table=None):
    """Clearance at one joint vector, imported lazily so this module stays importable alone."""
    from . import collision
    return collision.worst(q, radii, table)


def follow(points, seed=None, feed_mps=0.1, vmax=None, margin=0.0, radii=None,
           orientation=None, refine_m=None, min_step_m=0.002, max_points=2000, table=None):
    """Solve every point with the previous joint vector as the preferred branch.

    Returns the joint path plus what a machine would care about: the Cartesian error at each
    point, the largest joint step between neighbouring points, the joint speed the feed rate
    demands against the joint speed limit, and - because a path can be perfectly reachable and
    still drag the arm through itself or the floor - the clearance at every point.

    ``table`` puts the slab from ``collision`` in the world for the same reason it is there for the
    pose check: a path that clears the floor at every waypoint can still be inside the thing the arm
    is bolted to, and the clearance column is only about the world it was given.
    """
    from . import collision, timing
    seed = np.zeros(6) if seed is None else np.asarray(seed, dtype=float)
    vmax = timing.VMAX if vmax is None else np.asarray(vmax, dtype=float)
    # the tool orientation is a separate choice from the start configuration: without it the path
    # inherits whatever the seed happened to be holding, which is not something a caller can read off
    # the numbers. ``orientation`` (a 3x3 rotation) or ``orientation="down"`` sets it explicitly.
    if orientation is None:
        R = rb.forward(seed)[:3, :3]
    elif isinstance(orientation, str):
        if orientation != "down":
            raise ValueError("orientation must be a 3x3 rotation, 'down', or None")
        R = DOWN
    else:
        R = np.asarray(orientation, dtype=float)
        if R.shape != (3, 3):
            raise ValueError("orientation must be a 3x3 rotation, 'down', or None")
    points = [np.asarray(p, dtype=float) for p in points]
    qs, errs, unreachable, gaps, tightest = _solve_points(points, R, seed, radii, table)
    added = 0
    if refine_m is not None and len(points) > 1:
        # a path is only checked where it was sampled, so a tight spot between two samples is
        # invisible. The rule is the conservative one: keep splitting any interval that is longer
        # than the clearance at its own ends, because in that distance the arm can travel far enough
        # to close the gap. What is left at the end is a path where every interval is shorter than
        # its own clearance, so a collision that the samples miss has to be inside an interval no
        # longer than min_step_m.
        while True:
            cand = []
            for k in range(len(points) - 1):
                step = float(np.linalg.norm(points[k + 1] - points[k]))
                if step <= min_step_m:
                    continue
                if step <= refine_m * min(gaps[k], gaps[k + 1]):
                    continue
                cand.append(k)
            if not cand or len(points) + len(cand) > max_points:
                break
            new_points = []
            for k in range(len(points) - 1):
                new_points.append(points[k])
                if k in cand:
                    new_points.append(0.5 * (points[k] + points[k + 1]))
            new_points.append(points[-1])
            points = new_points
            added += len(cand)
            qs, errs, unreachable, gaps, tightest = _solve_points(points, R, seed, radii, table)
    # feed rate -> time per segment -> joint speed
    seg = [float(np.linalg.norm(np.asarray(points[k + 1]) - np.asarray(points[k])))
           for k in range(len(points) - 1)]
    length = float(sum(seg))
    speeds = np.zeros(6)
    steps = np.zeros(6)
    for k in range(len(seg)):
        if seg[k] <= 0:
            continue
        dt = seg[k] / feed_mps if feed_mps > 0 else float("inf")
        dq = np.abs(ik.wrap(qs[k + 1] - qs[k]))
        steps = np.maximum(steps, dq)
        if dt < float("inf"):
            speeds = np.maximum(speeds, dq / dt)
    ratio = speeds / vmax
    return {
        "points": len(points),
        "orientation": ("seed" if orientation is None else
                        (orientation if isinstance(orientation, str) else "explicit")),
        "path_length_m": length,
        "feed_mps": feed_mps,
        "duration_s": length / feed_mps if feed_mps > 0 else None,
        "q": [q.tolist() for q in qs],
        "max_pos_err_m": float(np.max(errs)) if errs else None,
        "mean_pos_err_m": float(np.mean(errs)) if errs else None,
        "unreachable": unreachable,
        "max_joint_step_rad": float(np.max(steps)) if len(steps) else 0.0,
        "max_joint_speed_rad_s": speeds.tolist(),
        "speed_ratio": ratio.tolist(),
        "worst_joint": int(np.argmax(ratio)),
        "worst_ratio": float(np.max(ratio)),
        "within_speed_limits": bool(np.all(ratio <= 1.0)),
        "continuous": bool(np.max(steps) < 0.5) if len(steps) else True,
        "closes": bool(np.all(np.abs(ik.wrap(qs[-1] - qs[0])) < 1e-6)) if len(qs) > 1 else True,
        "margin_m": margin,
        "table": None if table is None else {"half_xy_m": table[0], "top_z_m": table[1]},
        "min_clearance_m": tightest[1] if gaps else None,
        "min_clearance_pair": tightest[2],
        "min_clearance_index": tightest[0] if gaps else None,
        "blocked": [k for k, g in enumerate(gaps) if g <= margin],
        "collision_free": bool(all(g > margin for g in gaps)) if gaps else True,
        "clearances_m": [float(g) for g in gaps],
        "refine_ratio": refine_m,
        "min_step_m": min_step_m if refine_m is not None else None,
        "samples_added": added,
        "refined": refine_m is not None,
        "unrefined_intervals": [
            {"from_point": k + 1,
             "length_m": float(np.linalg.norm(np.asarray(points[k + 1]) - np.asarray(points[k])))}
            for k in range(len(points) - 1)
            if refine_m is not None
            and float(np.linalg.norm(np.asarray(points[k + 1]) - np.asarray(points[k]))) > min_step_m
            and float(np.linalg.norm(np.asarray(points[k + 1]) - np.asarray(points[k])))
            > refine_m * min(gaps[k], gaps[k + 1])],
    }


def to_markdown(kind, result):
    lines = ["%s: %d points, %.3f m, feed %.2f m/s%s, tool orientation %s" % (
        kind, result["points"], result["path_length_m"], result["feed_mps"],
        "" if result["duration_s"] is None else ", %.2f s" % result["duration_s"],
        result.get("orientation", "seed")), "",
        "| what | value |", "| --- | --- |",
        "| max path error | %.2e m |" % result["max_pos_err_m"],
        "| unreachable points | %d |" % len(result["unreachable"]),
        "| largest joint step | %.3f rad |" % result["max_joint_step_rad"],
        "| branch stayed put | %s |" % ("yes" if result["continuous"] else "no"),
        "| joint speeds inside limits | %s |" % ("yes" if result["within_speed_limits"] else "no"),
        "| worst joint | %d at %.0f%% of its limit |" % (result["worst_joint"] + 1,
                                                         100 * result["worst_ratio"])]
    if result.get("table"):
        lines.append("| table in the world | half extent %.2f m, top at %.2f m |"
                     % (result["table"]["half_xy_m"], result["table"]["top_z_m"]))
    if result.get("min_clearance_m") is not None:
        lines.append("| tightest clearance | %.0f mm (%s at point %d) |" % (
            1000 * result["min_clearance_m"], result["min_clearance_pair"],
            (result["min_clearance_index"] or 0) + 1))
        lines.append("| clear of the world | %s |" % (
            "yes" if result["collision_free"] else
            "no, %d of %d points inside the %.0f mm margin" % (
                len(result["blocked"]), result["points"], 1000 * result["margin_m"])))
    if result["duration_s"] is not None and not result["within_speed_limits"]:
        lines.append("")
        lines.append("At this feed the path is faster than the joints can move, so the timing has to "
                     "be slowed to about %.2f m/s." % (result["feed_mps"] / result["worst_ratio"]))
    return "\n".join(lines)


def segments_markdown(rows):
    lines = ["| segment | points | tightest clearance | blocked | unreachable | verdict |",
             "| --- | --- | --- | --- | --- | --- |"]
    for r in rows:
        lines.append("| %d | %d to %d | %.0f mm | %d | %d | %s |" % (
            r["segment"], r["from_point"], r["to_point"], 1000 * r["min_clearance_m"],
            r["blocked_points"], r["unreachable_points"], "ok" if r["ok"] else "fails"))
    bad = [r for r in rows if not r["ok"]]
    lines.append("")
    if bad:
        lines.append("%d of %d segments fail: %s. The point counts are into the same list the "
                     "summary above describes, so a failing segment can be looked up there." % (
                         len(bad), len(rows),
                         ", ".join("segment %d" % r["segment"] for r in bad)))
    else:
        lines.append("All %d segments run end to end. The corner between two segments is one point, "
                     "not two, so the joint step across it is checked like any other." % len(rows))
    return "\n".join(lines)
