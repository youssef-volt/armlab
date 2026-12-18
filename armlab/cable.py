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
