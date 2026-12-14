"""Statics: the torque gravity asks for, against the torque the joints have.

The rest of the package is kinematics: it says where the arm can be, never what it costs to
hold it there. This module adds the first half of dynamics, the half that needs no integration:
with a mass on every link, the gravity torque on each joint is

    tau_g = sum_i J_i^T (0, 0, -m_i g)

where J_i is the geometric Jacobian of link i's centre of mass, so a joint that is far from
the mass pays more and a joint aligned with gravity pays nothing. Compare that with a torque
limit per joint and you get the question a real arm has to answer: which of the poses the
kinematics allow can the motors actually hold?

Masses, centres of mass and torque limits are **assumed**, chosen to be plausible for an arm
of this size. Nothing here is measured, and there is no inertia, no velocity term and no
friction: this is holding still, not moving.
"""
import numpy as np

from . import robot as rb

G = 9.81

#: link masses, kg, from the base up: base, upper arm, forearm, wrist housing, tool
MASSES = np.array([1.20, 0.80, 0.40, 0.20, 0.10])

#: how far along each link its centre of mass sits, as a fraction of the link length
COM_FRACTION = np.array([0.0, 0.5, 0.5, 0.5, 1.0])

#: torque available at each joint, N*m, assumed for a small industrial arm
TORQUE_LIMITS = np.array([12.0, 12.0, 6.0, 1.2, 1.2, 1.2])


def com_points(q):
    """World positions of the centre of mass of each link, base first."""
    out, _ = rb.frames(q)
    pts = []
    pts.append(out[2][:3, 3] + np.array([0.0, 0.0, rb.L1 * 0.5]))       # base column
    for k, (T, length) in enumerate(((out[4], rb.L2), (out[6], rb.L3))):
        # the link frame at its far end; the COM sits halfway back along the link's x axis
        pts.append(T[:3, 3] - T[:3, 0] * length * (1.0 - COM_FRACTION[k + 1]))
    pts.append(out[6][:3, 3] + out[6][:3, 0] * rb.L3 * 0.0 + np.zeros(3))  # wrist centre
    pts.append(out[-1][:3, 3])                                          # tool
    return pts


def _com_jacobian(q, point, n_joints):
    """Linear Jacobian of a point, with only the joints that actually carry it.

    A joint does not feel a mass that sits behind it: the upper arm's weight is not a load on
    the wrist. Taking the moment arm for every joint would say it was, so the columns past the
    link's own joint stay at zero.
    """
    out, _ = rb.frames(q)
    axes = [(out[1], [0, 0, 1]), (out[3], [0, 1, 0]), (out[5], [0, 1, 0]),
            (out[7], [0, 0, 1]), (out[8], [0, 1, 0]), (out[9], [0, 0, 1])]
    J = np.zeros((3, 6))
    for i, (T, ax) in enumerate(axes[:n_joints]):
        w = T[:3, :3] @ np.array(ax, dtype=float)
        J[:, i] = np.cross(w, point - T[:3, 3])
    return J


def gravity_torque(q, masses=None, payload_kg=0.0):
    """Torque each joint needs to hold this pose against gravity, N*m, in the joint's own sense."""
    masses = MASSES if masses is None else np.asarray(masses, dtype=float).copy()
    if payload_kg:
        masses = np.array(masses, dtype=float)
        masses[-1] += payload_kg
    pts = com_points(q)
    # the base column does not move with any joint, so it contributes nothing
    tau = np.zeros(6)
    # link 2 (upper arm) is carried by joints 1-2, link 3 by 1-3, and so on up to the tool
    for k, (m, p) in enumerate(zip(masses[1:], pts[1:]), start=2):
        J = _com_jacobian(q, p, min(k, 6))
        tau += J.T @ np.array([0.0, 0.0, -m * G])
    return tau


def hold_check(q, masses=None, limits=None, payload_kg=0.0):
    """Gravity torque against the torque limit on each joint."""
    limits = TORQUE_LIMITS if limits is None else np.asarray(limits, dtype=float)
    tau = gravity_torque(q, masses, payload_kg=payload_kg)
    ratio = np.abs(tau) / limits
    return {"q": np.asarray(q, dtype=float).tolist(), "torque": tau.tolist(),
            "limits": limits.tolist(), "usage": ratio.tolist(),
            "worst_joint": int(np.argmax(ratio)), "worst_usage": float(np.max(ratio)),
            "can_hold": bool(np.all(ratio <= 1.0))}


def reachable_and_holdable(n=2000, seed=0, margin=0.05, payload_kg=0.0):
    """Of the poses the kinematics allow, how many the joints can also hold still."""
    rng = np.random.default_rng(seed)
    held = 0
    worst = 0.0
    for _ in range(n):
        q = rb.random_config(rng, margin=margin)
        r = hold_check(q, payload_kg=payload_kg)
        held += bool(r["can_hold"])
        worst = max(worst, r["worst_usage"])
    return {"poses": n, "payload_kg": payload_kg, "holdable": held,
            "rate": round(held / n, 4), "worst_usage": float(worst)}


def payload_sweep(n=800, seed=0, payloads=(0.0, 0.5, 1.0, 2.0, 3.0, 5.0)):
    """How much of the reachable set survives as the tool payload grows."""
    return [reachable_and_holdable(n=n, seed=seed, payload_kg=p) for p in payloads]


def to_markdown(q, result):
    lines = ["Pose: %s" % "  ".join("%+.2f" % v for v in q), "",
             "| joint | gravity torque (N*m) | limit (N*m) | usage |",
             "| --- | --- | --- | --- |"]
    for i, (t, lim, u) in enumerate(zip(result["torque"], result["limits"], result["usage"])):
        lines.append("| %d | %+.2f | %.2f | %.0f%% |" % (i + 1, t, lim, 100 * u))
    lines.append("")
    lines.append("Holds: %s. Worst joint %d at %.0f%% of its limit." % (
        "yes" if result["can_hold"] else "no", result["worst_joint"] + 1,
        100 * result["worst_usage"]))
    return "\n".join(lines)
