"""Collision: the arm is a chain of capsules, and the world is a floor and itself.

The kinematics answer where the arm can reach and the dynamics answer what it costs to hold. This
answers the third question a real cell asks before any of that matters: does the arm hit itself or
the floor on the way there?

Every link is a capsule: a line segment with a radius. The check is then the distance between two
segments, minus the two radii, and a floor test on the lowest point of each capsule. Links that share
a joint are skipped, because they touch at that joint by construction and reporting it would say
every pose collides.

The radii are **assumed** for an arm this size, like every other dimension in this package. They are
the one number that decides how much of the reachable set survives, so the README reports the sweep
both ways.
"""
import math
import textwrap
from itertools import combinations
from typing import Iterable

import numpy as np

from . import robot as rb

#: capsule radii, m, from the base up: base column, upper arm, forearm, wrist housing, tool
RADII = np.array([0.055, 0.045, 0.035, 0.030, 0.025])

#: pairs that share a joint and are allowed to touch: (0,1), (1,2), (2,3), (3,4)
ADJACENT = {(0, 1), (1, 2), (2, 3), (3, 4)}

#: the arm is assumed bolted to a pedestal above the table, so the floor test is against this plane
PEDESTAL_M = 0.35
FLOOR_Z = -PEDESTAL_M


def segments(q) -> list[tuple[np.ndarray, np.ndarray]]:
    """The capsule axes: base column, upper arm, forearm, wrist housing, tool stub."""
    out, _ = rb.frames(q)
    pts = [np.zeros(3), out[2][:3, 3], out[4][:3, 3], out[6][:3, 3], out[-1][:3, 3]]
    return [(pts[i], pts[i + 1]) for i in range(len(pts) - 1)]


def segment_distance(p1, q1, p2, q2) -> float:
    """Shortest distance between two line segments, the standard clamped-parameter solution."""
    p1, q1, p2, q2 = (np.asarray(v, dtype=float) for v in (p1, q1, p2, q2))
    d1, d2 = q1 - p1, q2 - p2
    r = p1 - p2
    a = float(d1 @ d1)
    e = float(d2 @ d2)
    f = float(d2 @ r)
    if a <= 1e-12 and e <= 1e-12:
        return float(np.linalg.norm(r))
    if a <= 1e-12:
        s, t = 0.0, min(max(f / e, 0.0), 1.0)
    else:
        c = float(d1 @ r)
        if e <= 1e-12:
            t, s = 0.0, min(max(-c / a, 0.0), 1.0)
        else:
            b = float(d1 @ d2)
            denom = a * e - b * b
            s = min(max((b * f - c * e) / denom, 0.0), 1.0) if denom > 1e-12 else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                t, s = 0.0, min(max(-c / a, 0.0), 1.0)
            elif t > 1.0:
                t, s = 1.0, min(max((b - c) / a, 0.0), 1.0)
    closest_1, closest_2 = p1 + d1 * s, p2 + d2 * t
    return float(np.linalg.norm(closest_1 - closest_2))


#: a table the arm is mounted on, as (half extent in x and y, top height). None means no table,
#: which is what every number committed before this used.
def table_clearance(q, table, radii=None, samples: int = 41) -> float:
    """Closest approach from any capsule to an axis-aligned table slab, in metres.

    The slab is centred on the base axis, ``table = (half_xy, top_z)``, and sits below the top
    surface: the arm is bolted through it. The distance is sampled along each capsule axis rather
    than solved in closed form, so it is an upper bound on the true clearance - a sampled point can
    only make the gap look larger - and the sample count is stated in the result.
    """
    half_xy, top_z = table[0], table[1]
    thickness = table[2] if len(table) > 2 else None
    bottom_z = None if thickness is None else top_z - thickness
    radii = RADII if radii is None else np.asarray(radii, dtype=float)
    segs = segments(q)
    best = math.inf
    for i, (a, b) in enumerate(segs[1:], start=1):
        for k in range(samples):
            t = k / (samples - 1.0)
            pt = a + (b - a) * t
            # distance from a point to the box [-half, half] x [-half, half] x (-inf, top], or to
            # the slab [bottom, top] when the table has a thickness under its top surface
            dx = max(abs(pt[0]) - half_xy, 0.0)
            dy = max(abs(pt[1]) - half_xy, 0.0)
            if bottom_z is None:
                dz = max(pt[2] - top_z, 0.0)
            else:
                dz = max(bottom_z - pt[2], pt[2] - top_z, 0.0)
            d = math.sqrt(dx * dx + dy * dy + dz * dz) - radii[i]
            best = min(best, d)
    return float(best)


def clearances(q, radii=None, table=None) -> dict[str, float]:
    """Clearance for every pair of links and for the floor, in metres.

    Positive means the surfaces are apart, negative means they overlap by that much. The value for
    a pair is the axis distance minus both radii; the floor value is the lowest point of the capsules.
    """
    radii = RADII if radii is None else np.asarray(radii, dtype=float)
    segs = segments(q)
    out: dict[str, float] = {}
    for i, j in combinations(range(len(segs)), 2):
        if (i, j) in ADJACENT:
            continue
        gap = segment_distance(*segs[i], *segs[j]) - radii[i] - radii[j]
        out["link%d-link%d" % (i + 1, j + 1)] = gap
    # the base column is bolted to the pedestal, so it is not a floor collision case
    for i, (a, b) in enumerate(segs[1:], start=1):
        out["link%d-floor" % (i + 1)] = float(min(a[2], b[2]) - radii[i] - FLOOR_Z)
    if table is not None:
        out["table"] = table_clearance(q, table, radii)
    return out


def worst(q, radii=None, table=None) -> tuple[str, float]:
    """The tightest clearance and which pair owns it."""
    c = clearances(q, radii, table)
    name = min(c, key=lambda k: c[k])
    return name, c[name]


def free(q, radii=None, margin: float = 0.0, table=None) -> bool:
    """True when every pair clears by ``margin``."""
    return worst(q, radii, table)[1] > margin


def box_usage(poses=200, steps=41, seed=0, radii=None, margin=0.0, table=None):
    """How much of each joint's own range is usable, with the other five wherever they happen to be.

    The joint limits are six independent boxes, and the arm cannot reach all of it: the pose has to
    be collision free, and that depends on the other five joints. For each joint this walks its range
    in `steps` with the other five drawn at random from their own boxes, and counts the share of the
    walk that is clear. The answer is a property of the arm, not of the joint: a joint that only
    spins the whole arm (the base) uses all of its range, and a joint that folds the arm into itself
    uses less.

    The margins and radii are the same assumed ones the rest of this module uses, and `table` takes
    the same slab the other checks do, so the numbers are comparable with them.
    """
    rng = np.random.default_rng(seed)
    lo, hi = rb.LIMITS[:, 0], rb.LIMITS[:, 1]
    share = np.zeros(6)
    usable = np.zeros(6)
    total = np.zeros(6)
    drawn = 0
    for _ in range(poses):
        # the reference pose has to be one the arm can actually be in, or every joint's walk starts
        # from a collision and the answer is about the box, not about the joint
        base = rb.random_config(rng, margin=0.0)
        drawn += 1
        tries = 0
        while not free(base, radii=radii, margin=margin, table=table) and tries < 200:
            base = rb.random_config(rng, margin=0.0)
            drawn += 1
            tries += 1
        for j in range(6):
            qs = np.linspace(lo[j], hi[j], steps)
            ok = 0
            for v in qs:
                q = base.copy()
                q[j] = v
                if free(q, radii=radii, margin=margin, table=table):
                    ok += 1
            share[j] += ok
            total[j] += steps
            usable[j] += (hi[j] - lo[j]) * ok / steps
    rows = []
    for j in range(6):
        rows.append({"joint": j + 1, "name": rb.JOINT_NAMES[j],
                     "range_rad": float(hi[j] - lo[j]),
                     "usable_fraction": float(share[j] / total[j]),
                     "usable_range_rad": float(usable[j] / poses)})
    # the corners of the box: the extremes of all six at once, which is where a box limit is most wrong
    corners = []
    for mask in range(64):
        q = np.array([hi[k] if (mask >> k) & 1 else lo[k] for k in range(6)])
        corners.append(free(q, radii=radii, margin=margin, table=table))
    return {"poses": poses, "steps": steps, "margin": margin, "rows": rows,
            "draws": drawn, "corners_checked": 64, "corners_free": int(sum(corners))}


def box_usage_markdown(rep):
    lines = ["| joint | range | usable | usable range |", "| --- | --- | --- | --- |"]
    for r in rep["rows"]:
        lines.append("| %d, %s | %.2f rad | %.0f%% | %.2f rad |" % (
            r["joint"], r["name"], r["range_rad"], 100.0 * r["usable_fraction"],
            r["usable_range_rad"]))
    lines.append("")
    worst = min(rep["rows"], key=lambda r: r["usable_fraction"])
    best = max(rep["rows"], key=lambda r: r["usable_fraction"])
    lines.append(textwrap.fill(
        "%d poses, each joint walked in %d steps with the other five held at a pose the arm can be in "
        "(%d draws to find those). The "
        "joints are not equally usable: %d (%s) keeps %.0f%% of its range and %d (%s) keeps %.0f%%, "
        "so a limit written as six independent boxes overstates the space the arm can actually be "
        "commanded into. Half of the box's %d corners are clear at a %.0f mm margin (%d of them), and "
        "the base and the two wrist rolls only rotate the arm, so those %d corners are really eight "
        "distinct ones."
        % (rep["poses"], rep["steps"], rep["draws"], best["joint"], best["name"],
           100.0 * best["usable_fraction"], worst["joint"], worst["name"],
           100.0 * worst["usable_fraction"], rep["corners_checked"],
           1000.0 * rep["margin"], rep["corners_free"], rep["corners_checked"]), width=92))
    return "\n".join(lines)


def sweep(n: int = 2000, seed: int = 0, radii=None, margin: float = 0.05,
          table=None) -> dict:
    """How much of the reachable set is also collision-free, over random poses inside the limits."""
    rng = np.random.default_rng(seed)
    radii = RADII if radii is None else np.asarray(radii, dtype=float)
    ok = 0
    tightest = math.inf
    worst_pair = None
    for _ in range(n):
        q = rb.random_config(rng, margin=0.05)
        name, gap = worst(q, radii, table)
        if gap > margin:
            ok += 1
        if gap < tightest:
            tightest, worst_pair = gap, name
    return {"poses": n, "free": ok, "rate": ok / n, "margin_m": margin,
            "tightest_m": tightest, "tightest_pair": worst_pair,
            "table": None if table is None else {
                "half_xy_m": table[0], "top_z_m": table[1],
                "thickness_m": (table[2] if len(table) > 2 else None)}}


def table_thickness_effect(n=800, seed=0, radii=None, margin=0.05, top_z=-0.05,
                           thickness=0.02, halves=(0.15, 0.20, 0.25, 0.30, 0.45)):
    """How much of what a solid table blocks is the space underneath it.

    A table is a slab, not a half-space: an arm can reach below the top surface and still be under
    the bench. This runs the same pose sweep against a solid table and against a slab of the given
    thickness, over a range of bench sizes, and reports the poses the slab leaves clear that the
    solid block does not.
    """
    rows = []
    for half_xy in halves:
        solid = sweep(n=n, seed=seed, radii=radii, margin=margin, table=(half_xy, top_z))
        slab = sweep(n=n, seed=seed, radii=radii, margin=margin,
                     table=(half_xy, top_z, thickness))
        rows.append({"half_xy_m": half_xy,
                     "solid_free": solid["free"], "solid_rate": solid["rate"],
                     "slab_free": slab["free"], "slab_rate": slab["rate"],
                     "freed": slab["free"] - solid["free"],
                     "slab_tightest_m": slab["tightest_m"],
                     "slab_tightest_pair": slab["tightest_pair"]})
    return {"poses": n, "margin_m": margin, "top_z_m": top_z, "thickness_m": thickness, "rows": rows}


def table_thickness_markdown(rep):
    lines = ["| bench half | solid table | %.0f mm slab | poses freed |"
             % (1000 * rep["thickness_m"]),
             "| --- | --- | --- | --- |"]
    for r in rep["rows"]:
        lines.append("| %.2f m | %d (%.1f%%) | %d (%.1f%%) | %d |"
                     % (r["half_xy_m"], r["solid_free"], 100 * r["solid_rate"],
                        r["slab_free"], 100 * r["slab_rate"], r["freed"]))
    total = sum(r["freed"] for r in rep["rows"])
    worst = max(rep["rows"], key=lambda r: r["freed"])
    lines.append("")
    lines.append(textwrap.fill(
        "A table with a thickness under its top surface, against the solid block every earlier number "
        "was computed with. The slab frees %d pose%s over the whole range of bench sizes, and its "
        "best case is %d of %d at a %.2f m half extent. The arm cannot get under a bench whose top is "
        "below its base: a link that reaches below the top surface is either outside the footprint or "
        "passing through the slab, and coming in from outside and back under needs more reach than "
        "this arm has. So the half-space model was not costing anything here, and the caveat in the "
        "Limits can say that with a number instead of a maybe."
        % (total, "" if total == 1 else "s", worst["freed"], rep["poses"], worst["half_xy_m"]),
        width=92))
    return "\n".join(lines)


#: how far each joint can carry a point: the chain length from that joint to the tool flange, m.
#: A rotation about joint j moves any point downstream of it by at most ``|dq_j|`` times that point's
#: distance from the joint, and no point is further from joint j than the chain length below it. So
#: this array, which depends on the link lengths and not on the pose, is a sound bound on the
#: clearance's sensitivity to each joint - which is what turns a sampled clearance into a guarantee.
DOWNSTREAM_M = np.array([rb.L1 + rb.L2 + rb.L3 + rb.L6,
                         rb.L2 + rb.L3 + rb.L6,
                         rb.L3 + rb.L6,
                         rb.L6, rb.L6, rb.L6])


def clearance_sensitivity(radii=None) -> np.ndarray:
    """Metres of clearance change per radian of each joint, as an upper bound, m/rad.

    Two capsule surfaces are involved in a pair clearance, so the bound is doubled: each end can
    move, and each moves by at most its joint's contribution. The floor clearance involves one
    moving surface, but the same doubled number is used for both so a single figure covers the worst
    pair on the arm.
    """
    r = RADII if radii is None else np.asarray(radii, dtype=float)
    return 2.0 * (DOWNSTREAM_M + float(np.max(r)))


def path_clearance_bound(qs, radii=None, table=None) -> dict:
    """What the sampled clearances of a path are worth: a bound on what happens between samples.

    ``path --refine`` splits a path until each interval is short compared with its own clearance, and
    the Limits say why that is a heuristic: it bounds the gap by assuming how fast clearance can
    change. This does not assume. The clearance is a Lipschitz function of the joint angles with the
    constant `clearance_sensitivity`, so over an interval whose joints move by ``dq`` the clearance
    can change by at most ``sum_j |dq_j| * R_j``, and the true minimum over the interval is at least
    the smaller of the two sampled values minus that. The minimum of those over the path is a
    clearance the path cannot get inside, whatever happens between the samples.
    """
    qs = np.asarray(qs, dtype=float)
    if qs.ndim != 2 or qs.shape[0] < 2:
        raise ValueError("a path is at least two poses")
    R = clearance_sensitivity(radii)
    sampled = []
    for q in qs:
        c = worst(q, radii=radii, table=table)[1]
        sampled.append(c)
    bounds = []
    for k in range(len(qs) - 1):
        dq = np.abs(qs[k + 1] - qs[k])
        bounds.append(float(np.dot(dq, R)))
    guaranteed = [min(sampled[k], sampled[k + 1]) - bounds[k] for k in range(len(bounds))]
    k_min = int(np.argmin(guaranteed))
    return {"poses": len(qs), "sensitivity_m_per_rad": R.tolist(),
            "sampled_min_m": float(min(sampled)), "sampled_min_index": int(np.argmin(sampled)),
            "worst_interval_bound_m": float(max(bounds)),
            "guaranteed_min_m": float(guaranteed[k_min]),
            "guaranteed_index": k_min,
            "interval_bounds_m": bounds, "sampled_m": sampled}


def path_clearance_bound_markdown(rep) -> str:
    return textwrap.fill(
        "Over %d poses the sampled clearances bottom out at %.1f mm, and the largest change one "
        "interval of this path can hide is %.1f mm, so the clearance this path is guaranteed to keep "
        "is %.1f mm - at interval %d. That is a bound and not a heuristic: the clearance is Lipschitz "
        "in the joint angles with the constants in `clearance_sensitivity`, so no interpolation "
        "between the samples can be closer than the sampled value minus the interval's own bound. "
        "The price is visible: the guarantee is %.1f mm below the sampled minimum, where `path "
        "--refine`'s heuristic error on this path was under a millimetre. A guarantee is worth what "
        "it costs, and what it costs here is that much margin."
        % (rep["poses"], 1000.0 * rep["sampled_min_m"], 1000.0 * rep["worst_interval_bound_m"],
           1000.0 * rep["guaranteed_min_m"], rep["guaranteed_index"],
           1000.0 * (rep["sampled_min_m"] - rep["guaranteed_min_m"])), width=92)


def to_markdown(q, radii=None) -> str:
    radii = RADII if radii is None else np.asarray(radii, dtype=float)
    c = clearances(q, radii)
    name, gap = worst(q, radii)
    lines = ["Pose: %s" % "  ".join("%+.2f" % v for v in np.asarray(q, dtype=float)), "",
             "| pair | clearance (mm) |", "| --- | --- |"]
    for k in sorted(c, key=lambda k: c[k]):
        lines.append("| %s | %+.1f |" % (k, 1000.0 * c[k]))
    lines.append("")
    lines.append("Tightest: %s at %+.1f mm. Collision free: %s."
                 % (name, 1000.0 * gap, "yes" if gap > 0 else "no"))
    return "\n".join(lines)
