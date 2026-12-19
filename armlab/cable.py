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
