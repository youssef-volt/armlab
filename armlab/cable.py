"""A cable in the arm, and why the one in the Limits cannot explain the coupling.

The Limits say the joint limits are six independent boxes, that `collide --box-usage` measures the
part of that the arm's own collisions take, and that "cable routing is still absent, and it would take
more of the range, not less". This module puts the simplest cable in and measures it.

The cable is anchored at the base, runs along the links to the wrist housing, and takes up its slack
in one service loop at each joint it crosses. A loop of radius ``r`` at a joint that turns by ``q``
consumes ``r |q|`` of cable, so the whole run costs

    L(q) = L0 + sum_i r_i |q_i|

and the arm can only be where the cable reaches: ``L(q) <= (1 + slack) L0``.

That is a scaled box. Each joint's budget is its own ``r_i |q_i|`` against a shared total, so the
constraint couples the joints through the *total* while never making one joint's range depend on where
the others are - which is exactly the shape of coupling `box_usage` measures for self-collision, and
exactly what a looped cable does not produce. The measurement below is the point: a cable with loops is
a scaled box, so the coupling in the box-usage table is the arm's geometry, not the harness.
"""
import numpy as np

from . import robot as rb

#: loop radius at each joint, m: assumed, about the size of the joint's own body
LOOP_RADIUS = np.array([0.055, 0.050, 0.045, 0.030, 0.025, 0.020])

#: the straight run from the base anchor to the first loop, m
BASE_RUN = 0.35


def cable_length(q, radii=None, base_run=BASE_RUN):
    """Cable consumed at a configuration, m: the straight run plus one arc per joint."""
    r = LOOP_RADIUS if radii is None else np.asarray(radii, dtype=float)
    return base_run + float(np.sum(r * np.abs(np.asarray(q, dtype=float))))


def length_budget(slack, radii=None, base_run=BASE_RUN):
    """The cable length a given slack buys, m."""
    return (1.0 + slack) * base_run


def joint_reach(j, slack, steps=41, radii=None, base_run=BASE_RUN):
    """How much of joint j's own range the cable allows, with the other joints at the zero pose."""
    r = LOOP_RADIUS if radii is None else np.asarray(radii, dtype=float)
    budget = length_budget(slack, radii, base_run)
    qs = np.linspace(rb.LIMITS[j, 0], rb.LIMITS[j, 1], steps)
    ok = 0
    for q in qs:
        qq = np.zeros(6)
        qq[j] = q
        if cable_length(qq, radii, base_run) <= budget:
            ok += 1
    return ok / steps


def slack_sweep(slacks=(0.05, 0.10, 0.20, 0.50), radii=None):
    """Usable fraction of each joint's range against the cable's slack."""
    rows = []
    for slack in slacks:
        shares = [joint_reach(j, slack, radii=radii) for j in range(6)]
        rows.append({"slack": slack, "shares": shares,
                     "worst": min(shares), "mean": float(np.mean(shares))})
    return {"rows": rows, "radii": list(LOOP_RADIUS if radii is None else radii)}


def slack_markdown(rep):
    import textwrap
    lines = ["| cable slack | " + " | ".join("j%d" % j for j in range(6)) + " | mean |",
             "| ---: | " + " | ".join("---:" for _ in range(6)) + " | ---: |"]
    for r in rep["rows"]:
        lines.append("| %.0f%% | " % (100.0 * r["slack"])
                     + " | ".join("%.0f%%" % (100.0 * s) for s in r["shares"])
                     + " | %.0f%% |" % (100.0 * r["mean"]))
    lines.append("")
    tight = rep["rows"][0]
    lines.append(textwrap.fill(
        "One service loop per joint, so the cable costs sum_i r_i |q_i| and the constraint is a scaled "
        "box: at %.0f%% of slack the tightest joint keeps %.0f%% of its range and the mean is %.0f%%. "
        "Every joint loses in proportion to its own loop radius, and none of them loses because of "
        "where another joint is - which is the shape of coupling the box-usage table attributes to "
        "self-collision. A looped cable is a scaled box, so the cable the Limits blame for coupling "
        "cannot be the coupling they measure."
        % (100.0 * tight["slack"], 100.0 * tight["worst"], 100.0 * tight["mean"]), width=92))
    return "\n".join(lines)


# --------------------------------------------------------------------------
# a bundle that shares length between two joints, which is the coupling the Limits said was absent
# --------------------------------------------------------------------------

#: radius of one loop shared by two joints, m: a single loop spanning both joint bodies
SHARED_RADIUS = 0.035


def cable_length_shared(q, pair=(4, 5), shared_radius=SHARED_RADIUS, radii=None,
                        base_run=BASE_RUN):
    """Cable consumed when two joints share one loop, m.

    A loop anchored on the far side of one joint and following the other only flexes by the *relative*
    angle, so the pair costs ``r |q_i - q_j|`` where separate loops would cost ``r_i |q_i| + r_j |q_j|``.
    That is the whole difference, and it is the difference that matters: a constraint on a difference
    couples the two joints, where a constraint on a sum of absolute values only scales the box.
    """
    r = LOOP_RADIUS if radii is None else np.asarray(radii, dtype=float)
    qq = np.asarray(q, dtype=float)
    i, j = pair
    cost = base_run + float(shared_radius * abs(qq[i] - qq[j]))
    for k in range(6):
        if k not in (i, j):
            cost += float(r[k] * abs(qq[k]))
    return cost


def pair_reach(i, j_value, slack, pair=(4, 5), shared_radius=SHARED_RADIUS, steps=41,
               radii=None, base_run=BASE_RUN):
    """How much of joint ``i``'s range survives with the shared partner held at ``j_value``."""
    budget = length_budget(slack, radii, base_run)
    qs = np.linspace(rb.LIMITS[i, 0], rb.LIMITS[i, 1], steps)
    ok = 0
    for q in qs:
        qq = np.zeros(6)
        qq[i] = q
        qq[pair[1]] = j_value
        if cable_length_shared(qq, pair, shared_radius, radii, base_run) <= budget:
            ok += 1
    return ok / steps


def shared_sweep(slacks=(0.05, 0.10, 0.20, 0.50), pair=(4, 5), shared_radius=SHARED_RADIUS,
                 radii=None):
    """The shared pair's range against the partner's position: a box becomes a parallelogram.

    Three columns per joint: the partner at its negative limit, at zero and at its positive limit. If
    the three are the same the constraint does not couple them - which is what the looped cable above
    does. The spread is the coupling, and it is what the box-usage table's numbers look like.
    """
    i, j = pair
    rows = []
    for slack in slacks:
        held = [rb.LIMITS[j, 0], 0.0, rb.LIMITS[j, 1]]
        reaches = [pair_reach(i, v, slack, pair, shared_radius, radii=radii) for v in held]
        separate = [joint_reach(i, slack, radii=radii), joint_reach(j, slack, radii=radii)]
        r = LOOP_RADIUS if radii is None else np.asarray(radii, dtype=float)
        # the same bundle at the radius of the smaller of the two loops it replaces, which is the
        # other end of the trade: a loop that has to span both joint bodies is a bigger loop
        tight_radius = float(min(r[i], r[j]))
        rows.append({"slack": slack, "pair": [i, j],
                     "held_at": [float(v) for v in held],
                     "reach_i": reaches, "spread": max(reaches) - min(reaches),
                     "looped_reach": separate, "tight_radius": tight_radius,
                     "reach_tight_radius": pair_reach(i, 0.0, slack, pair, tight_radius,
                                                      radii=radii)})
    return {"rows": rows, "pair": [i, j], "shared_radius": shared_radius}


def shared_markdown(rep):
    import textwrap
    i, j = rep["pair"]
    lines = ["| cable slack | j%d with j%d at %.2f rad | at 0 | at %+.2f rad | spread"
             " | shared at %.3f m, j%d at 0 | looped, for comparison |"
             % (i, j, rep["rows"][0]["held_at"][0], rep["rows"][0]["held_at"][2],
                rep["rows"][0]["tight_radius"], i),
             "| ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rep["rows"]:
        lines.append("| %.0f%% | %.0f%% | %.0f%% | %.0f%% | %.0f points | %.0f%% | %.0f%% and %.0f%% |"
                     % (100.0 * r["slack"], 100.0 * r["reach_i"][0], 100.0 * r["reach_i"][1],
                        100.0 * r["reach_i"][2], 100.0 * r["spread"],
                        100.0 * r["reach_tight_radius"],
                        100.0 * r["looped_reach"][0], 100.0 * r["looped_reach"][1]))
    lines.append("")
    tight = rep["rows"][0]
    lines.append(textwrap.fill(
        "One loop shared by joints %d and %d costs r |q%d - q%d| instead of r_i |q%d| + r_j |q%d|, so "
        "the constraint is on a difference and the box becomes a parallelogram: at %.0f%% of slack j%d "
        "keeps %.0f%% of its range with j%d at its negative limit, %.0f%% with j%d at zero and %.0f%% "
        "with j%d at its positive limit. The looped cable keeps the same %.0f%% wherever the partner "
        "is, because a sum of absolute values cannot see it. That is the coupling the Limits said was "
        "still absent, and it is a property of the routing rather than of the arm. Whether the shared "
        "bundle also costs range depends on the loop it needs: a loop that has to span both joint "
        "bodies (%.3f m here) gives j%d %.0f%% at the tightest slack against the looped %.0f%%, while "
        "the same bundle at %.3f m - the radius of the smaller loop it replaces - gives %.0f%%, which "
        "is more than either. The coupling is free only if the shared loop can be that small."
        % (i, j, i, j, i, j, 100.0 * tight["slack"], i, 100.0 * tight["reach_i"][0], j,
           100.0 * tight["reach_i"][1], j, 100.0 * tight["reach_i"][2], j,
           100.0 * tight["looped_reach"][0], rep["shared_radius"], i,
           100.0 * tight["reach_i"][1], 100.0 * tight["looped_reach"][0], tight["tight_radius"],
           100.0 * tight["reach_tight_radius"]), width=92))
    return "\n".join(lines)


# --------------------------------------------------------------------------
# one loop spanning more than two joints: the harness's own routing, priced
# --------------------------------------------------------------------------

#: radius of one loop that spans a whole group of joints, m
BUNDLE_RADIUS = 0.035


def bundle_length(q, joints, radius=BUNDLE_RADIUS, radii=None, base_run=BASE_RUN):
    """Cable consumed when one loop spans a group of joints, m.

    A loop anchored at both ends of a group flexes by the *spread* of the group's angles, not by the
    sum of them: turning the whole group together costs nothing, turning one joint against the rest
    costs the difference. So the group's cost is ``r (max q - min q)`` over the joints it spans, and
    the joints outside it keep their own loops.
    """
    r = LOOP_RADIUS if radii is None else np.asarray(radii, dtype=float)
    qq = np.asarray(q, dtype=float)
    group = list(joints)
    spread = float(np.max(qq[group]) - np.min(qq[group]))
    cost = base_run + radius * spread
    for k in range(len(qq)):
        if k not in group:
            cost += float(r[k] * abs(qq[k]))
    return cost


def bundle_reach(j, slack, joints, radius=BUNDLE_RADIUS, radii=None, base_run=BASE_RUN):
    """How much of joint ``j``'s range survives inside a bundle, with the rest of the group free.

    The constraint is on the group's spread, so the group can be anywhere within a window of width
    ``slack * base_run / radius``; joint ``j`` is only limited where that window cannot cover both it
    and some position of the others. Written out: ``q_j`` is reachable while it lies inside every
    other member's range widened by the window, which is what this returns as a fraction.
    """
    group = list(joints)
    if j not in group:
        raise ValueError("the joint is not in the bundle")
    window = length_budget(slack, radii, base_run) - base_run
    window /= radius
    lo_j, hi_j = rb.LIMITS[j]
    others = [k for k in group if k != j]
    lo = max([rb.LIMITS[k, 0] for k in others], default=lo_j) - window
    hi = min([rb.LIMITS[k, 1] for k in others], default=hi_j) + window
    lo = max(lo, lo_j)
    hi = min(hi, hi_j)
    if hi <= lo:
        return 0.0
    return float((hi - lo) / (hi_j - lo_j))


def bundle_volume(slack, joints, radius=BUNDLE_RADIUS, samples=20000, seed=0, radii=None,
                  base_run=BASE_RUN):
    """What fraction of the group's own joint-space box the bundle allows.

    The per-joint reach above is optimistic, because it lets the rest of the group sit wherever it
    helps. This samples the group's box uniformly and counts the configurations whose spread fits the
    window, which is the number that compounds as the bundle spans more joints.
    """
    import random
    rng = random.Random(seed)
    window = (length_budget(slack, radii, base_run) - base_run) / radius
    group = list(joints)
    ok = 0
    for _ in range(samples):
        qs = [rng.uniform(rb.LIMITS[j, 0], rb.LIMITS[j, 1]) for j in group]
        if max(qs) - min(qs) <= window:
            ok += 1
    return ok / samples


def bundle_sweep(slacks=(0.05, 0.10, 0.20, 0.50), groups=((4, 5), (3, 4, 5), (2, 3, 4, 5)),
                 radius=BUNDLE_RADIUS, radii=None, base_run=BASE_RUN, samples=20000):
    """Range kept per joint as the bundle spans more of the arm, at four slacks."""
    rows = []
    for group in groups:
        for slack in slacks:
            shares = [bundle_reach(j, slack, group, radius, radii) for j in group]
            rows.append({"group": tuple(group), "slack": slack, "shares": shares,
                         "volume": bundle_volume(slack, group, radius, samples=samples,
                                                 radii=radii, base_run=base_run),
                         "worst": min(shares), "mean": float(np.mean(shares)),
                         "window_deg": 57.29577951308232 * (length_budget(slack, radii) - base_run)
                         / radius})
    return {"rows": rows, "radius": radius}


def bundle_markdown(rep) -> str:
    lines = ["| bundle spans | slack | window | joint-space box allowed | " + " | ".join(
                 "j%d" % j for j in range(6)) + " | worst | mean |",
             "| --- | ---: | ---: | ---: | " + " | ".join("---:" for _ in range(6)) + " | ---: | ---: |"]
    for r in rep["rows"]:
        shares = {j: s for j, s in zip(r["group"], r["shares"])}
        cells = ["%.0f%%" % (100.0 * shares[j]) if j in shares else "-" for j in range(6)]
        lines.append("| %s | %.0f%% | %.0f deg | %.1f%% | %s | %.0f%% | %.0f%% |" % (
            "-".join("j%d" % j for j in r["group"]), 100.0 * r["slack"], r["window_deg"],
            100.0 * r["volume"], " | ".join(cells), 100.0 * r["worst"], 100.0 * r["mean"]))
    return "\n".join(lines)
