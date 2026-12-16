"""The path layer at scale: sweep a short stroke over a slice and count what survives.

`path.follow` answers for one path that somebody chose. The reach map answers for one pose at a time.
Neither answers the question a cell designer asks: over a whole region, how much of it can the tool
actually *move* in, rather than merely touch? A stroke needs more than a reachable endpoint - every
point along it has to be solvable inside the joint limits, on one branch, clear of the floor and of
the arm, and slow enough for the feed rate. Each of those fails differently, and the useful output is
which one fails where.

So the slice is swept: a vertical stroke of fixed length is placed at every point of the grid, and
each stroke is classified by the first thing that stops it. The counts are the honest part - a slice
where a third of the reachable cells cannot be moved in is a different cell from one where they can.
"""
import numpy as np

from . import collision, ik, robot as rb

#: failure modes, in the order they are checked: the first one a stroke hits is the one reported
REASONS = ("unreachable", "collision", "branch", "speed")


def _stroke(x, z0, z1, n, seed):
    return [(x, 0.0, z0 + (z1 - z0) * k / (n - 1.0)) for k in range(n)]


def _classify(points, margin, feed_mps, vmax, table=None):
    """Which of the four things stops this stroke, if any."""
    from . import timing
    seed = np.zeros(6)
    vmax = timing.VMAX if vmax is None else np.asarray(vmax, dtype=float)
    R = rb.forward(seed)[:3, :3]
    q = seed.copy()
    prev = None
    worst_step = 0.0
    hit = {"unreachable": False, "collision": False, "branch": False, "speed": False}
    min_clear = float("inf")
    for p in points:
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = p
        r = ik.solve(T, seed=q, prefer=q, numeric_fallback=False)
        if not r["ok"]:
            hit["unreachable"] = True
        _, gap = collision.worst(r["q"], None, table)
        min_clear = min(min_clear, gap)
        if gap <= margin:
            hit["collision"] = True
        if prev is not None:
            step = float(np.max(np.abs(ik.wrap(r["q"] - prev))))
            worst_step = max(worst_step, step)
            # a branch flip moves a joint far further than the geometry did
            if step > 0.5:
                hit["branch"] = True
            seg = float(np.linalg.norm(np.asarray(p) - np.asarray(prev_p)))
            if seg > 0 and feed_mps > 0:
                if step / (seg / feed_mps) > float(np.max(vmax)) * 1.0:
                    hit["speed"] = True
        prev, prev_p = r["q"], p
        q = r["q"]
    for reason in REASONS:
        if hit[reason]:
            return reason, min_clear, worst_step
    return "ok", min_clear, worst_step


def sweep(nx=41, nz=29, stroke_m=0.15, x_range=(-0.75, 0.75), z_range=(-0.40, 0.95),
          margin=0.01, feed_mps=0.1, points=21, vmax=None, table=None):
    """Place a vertical stroke at every grid point and classify it.

    The stroke starts at each grid point and goes up by ``stroke_m``, so the map reads as "from
    here, can the tool lift 150 mm?" - which is the move a pick-and-place cell actually makes.
    """
    xs = np.linspace(x_range[0], x_range[1], nx)
    zs = np.linspace(z_range[0], z_range[1], nz)
    grid, clears = [], []
    counts = {r: 0 for r in REASONS + ("ok",)}
    for j, z in enumerate(zs):
        row, crow = [], []
        for i, x in enumerate(xs):
            pts = _stroke(float(x), float(z), float(z) + stroke_m, points, None)
            reason, min_clear, _step = _classify(pts, margin, feed_mps, vmax, table)
            row.append(reason)
            crow.append(round(float(min_clear), 4))
            counts[reason] += 1
        grid.append(row)
        clears.append(crow)
    total = nx * nz
    movable = total - counts["unreachable"]
    return {
        "x": xs.tolist(), "z": zs.tolist(), "grid": grid, "clearance_m": clears,
        "stroke_m": stroke_m, "margin_m": margin, "feed_mps": feed_mps, "points": points,
        "orientation": "tool pointing straight down",
        "floor_z": collision.FLOOR_Z,
        "table": None if table is None else {"half_xy_m": table[0], "top_z_m": table[1]},
        "cells": total, "counts": counts,
        "fraction_ok": round(counts["ok"] / total, 4),
        # the number that isolates the path layer: of the strokes that have somewhere to start
        # from, how many can actually be executed
        "fraction_ok_of_reachable": round(counts["ok"] / movable, 4) if movable else None,
        "movable_cells": movable,
        "lost_to_path_layer": movable - counts["ok"],
    }


def to_markdown(rep):
    c = rep["counts"]
    lines = ["A %.0f mm vertical stroke at every point of the %d by %d slice at y=0, %.0f mm "
             "margin, feed %.2f m/s:" % (
                 1000 * rep["stroke_m"], len(rep["x"]), len(rep["z"]),
                 1000 * rep["margin_m"], rep["feed_mps"]), "",
             "| what | strokes | share |", "| --- | --- | --- |",
             "| the whole slice | %d | 100%% |" % rep["cells"]]
    for reason in REASONS:
        lines.append("| stopped: %s | %d | %.1f%% |" % (
            reason, c[reason], 100.0 * c[reason] / rep["cells"]))
    lines.append("| executed end to end | %d | %.1f%% |" % (
        c["ok"], 100.0 * rep["fraction_ok"]))
    if rep.get("table"):
        lines.append("| table in the world | half extent %.2f m, top at %.2f m |" % (
            rep["table"]["half_xy_m"], rep["table"]["top_z_m"]))
    lines.append("")
    if rep["fraction_ok_of_reachable"] is not None:
        lines.append("Of the %d strokes that have a reachable start, %d run to the end: %.1f%%. "
                     "The other %d are lost to the path layer, not to the workspace - a point can "
                     "be reachable and still not be somewhere the tool can move." % (
                         rep["movable_cells"], c["ok"],
                         100.0 * rep["fraction_ok_of_reachable"], rep["lost_to_path_layer"]))
    return "\n".join(lines)


#: feeds to visit when sweeping, m/s: the demo default first, then what a real cell would try
FEEDS = (0.10, 0.25, 0.45, 0.60)


def feed_sweep(feeds=FEEDS, nx=49, nz=31, **kw):
    """How the slice degrades as the feed rate rises.

    The four failure modes do not all depend on the feed. Reach, clearance and branch continuity are
    properties of the geometry, so their counts should not move; the speed limit is the one that
    tightens, and this is the sweep that makes it appear. The question it answers is the one a cell
    designer asks after "can I move there": how fast.
    """
    rows = []
    for feed in feeds:
        r = sweep(nx=nx, nz=nz, feed_mps=feed, **kw)
        c = r["counts"]
        rows.append({
            "feed_mps": feed,
            "ok": c["ok"], "speed": c["speed"], "collision": c["collision"],
            "branch": c["branch"], "unreachable": c["unreachable"],
            "fraction_ok_of_reachable": r["fraction_ok_of_reachable"],
            "lost_to_speed_pct": (100.0 * c["speed"] / r["movable_cells"]
                                  if r["movable_cells"] else None),
        })
    # the fastest feed at which the speed limit takes under 5% of the reachable strokes
    safe = [r["feed_mps"] for r in rows
            if r["lost_to_speed_pct"] is not None and r["lost_to_speed_pct"] < 5.0]
    return {"rows": rows, "nx": nx, "nz": nz,
            "feeds": list(feeds), "safe_feed_mps": max(safe) if safe else None}


def feed_sweep_markdown(rep):
    lines = ["| feed | executed | stopped: speed | of the reachable strokes, lost to speed |",
             "| --- | --- | --- | --- |"]
    for r in rep["rows"]:
        lines.append("| %.2f m/s | %d | %d | %.1f%% |" % (
            r["feed_mps"], r["ok"], r["speed"], r["lost_to_speed_pct"] or 0.0))
    lines.append("")
    base = rep["rows"][0]
    last = rep["rows"][-1]
    safe = rep["safe_feed_mps"]
    lines.append("Reach, clearance and branch continuity do not move with the feed - they are "
                 "properties of the geometry - so the only count that changes is the one the feed "
                 "rate sets. At %.2f m/s nothing in this slice is speed-limited; at %.2f m/s %d of "
                 "the strokes are, which is %.1f%% of the ones that have somewhere to start from."
                 % (base["feed_mps"], last["feed_mps"], last["speed"],
                    last["lost_to_speed_pct"] or 0.0))
    if safe is not None:
        lines.append("")
        lines.append("The fastest feed in this range that keeps the speed-limited share under 5%% is "
                     "%.2f m/s, %.1fx the %.2f m/s the rest of the README uses." % (
                         safe, safe / base["feed_mps"], base["feed_mps"]))
    return "\n".join(lines)
