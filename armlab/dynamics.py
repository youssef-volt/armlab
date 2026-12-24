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
import textwrap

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


# --------------------------------------------------------------------------------------
# The moving half: mass matrix, velocity term, inverse dynamics.
# --------------------------------------------------------------------------------------

#: each moving link as a slender rod along its own x axis: (m L^2/12) about y and z, nothing
#: about its own length. The two wrist bodies are short enough to be treated as lumps.
def _link_inertia(mass, length):
    return np.diag([0.0, mass * length * length / 12.0, mass * length * length / 12.0])


def _lump_inertia(mass, radius=0.02):
    i = 0.4 * mass * radius * radius
    return np.diag([i, i, i])


def _links(q, masses=None, payload_kg=0.0):
    """Per moving link: mass, centre of mass, carrier joint count, world rotation, local inertia.

    Carrier joint count is how many joints sit between the base and the link, which is also the
    number of Jacobian columns that can move it.
    """
    masses = MASSES if masses is None else np.asarray(masses, dtype=float).copy()
    if payload_kg:
        masses = np.array(masses, dtype=float)
        masses[-1] += payload_kg
    out, _ = rb.frames(q)
    pts = com_points(q)
    frames = [out[3], out[5], out[7], out[9]]          # upper arm, forearm, wrist housing, tool
    lengths = [rb.L2, rb.L3, 0.04, 0.02]
    # upper arm hangs off joints 1-2, forearm 1-3, wrist housing 1-4, and the tool off all six:
    # joint 6 spins it, and a body with no inertia about the axis it spins about would make the
    # mass matrix singular.
    carriers = [2, 3, 4, 6]
    links = []
    for k, (m, p, T, L, c) in enumerate(zip(masses[1:], pts[1:], frames, lengths, carriers)):
        R = T[:3, :3]
        local = _link_inertia(m, L) if k <= 1 else _lump_inertia(m, L)
        links.append({"mass": float(m), "com": p, "carrier": c, "R": R,
                      "inertia_local": local, "inertia_world": R @ local @ R.T})
    return links


def _axes(q):
    out, _ = rb.frames(q)
    return [(out[1], [0, 0, 1]), (out[3], [0, 1, 0]), (out[5], [0, 1, 0]),
            (out[7], [0, 0, 1]), (out[8], [0, 1, 0]), (out[9], [0, 0, 1])]


def _jacobians(q, point, carrier):
    """Linear and angular Jacobians of a point carried by the first `carrier` joints."""
    Jv = np.zeros((3, 6))
    Jw = np.zeros((3, 6))
    for i, (T, ax) in enumerate(_axes(q)[:min(carrier, 6)]):
        w = T[:3, :3] @ np.array(ax, dtype=float)
        Jv[:, i] = np.cross(w, point - T[:3, 3])
        Jw[:, i] = w
    return Jv, Jw


def inertia_matrix(q, masses=None, payload_kg=0.0, with_link_inertia=True,
                   rotor_inertia_kgm2=0.0, gear_ratio=1.0):
    """Joint-space mass matrix M(q): the kinetic energy is 0.5 qd^T M qd.

    Sum of Jv^T m Jv (a point mass on every centre of mass) and Jw^T (R I R^T) Jw (the link's
    own inertia about its own centre). The second term is what makes the wrist joints cost
    anything at all: as point masses they are nearly free.
    """
    M = np.zeros((6, 6))
    for link in _links(q, masses, payload_kg):
        Jv, Jw = _jacobians(q, link["com"], link["carrier"])
        M += link["mass"] * (Jv.T @ Jv)
        if with_link_inertia:
            M += Jw.T @ link["inertia_world"] @ Jw
    # a rotor behind a gearbox is felt at the joint as N^2 times its own inertia, and it turns with
    # that joint whatever the arm is doing, so it lands on the diagonal and nowhere else
    if rotor_inertia_kgm2:
        M += np.eye(6) * (gear_ratio * gear_ratio * rotor_inertia_kgm2)
    return 0.5 * (M + M.T)


def _dM_dq(q, masses=None, payload_kg=0.0, h=1e-6):
    """dM/dq_k for each joint, by central differences. Twelve mass matrices, all cheap."""
    grads = []
    for k in range(6):
        qp = np.array(q, dtype=float); qp[k] += h
        qm = np.array(q, dtype=float); qm[k] -= h
        grads.append((inertia_matrix(qp, masses, payload_kg) -
                      inertia_matrix(qm, masses, payload_kg)) / (2 * h))
    return grads


def coriolis(q, qd, masses=None, payload_kg=0.0):
    """C(q, qd) qd, the velocity term, from the Christoffel symbols of M(q).

    No separate Coriolis derivation to get wrong: the symbols are read off the derivatives of
    the mass matrix, so the energy bookkeeping is consistent by construction.
    """
    qd = np.asarray(qd, dtype=float)
    grads = _dM_dq(q, masses, payload_kg)
    c = np.zeros(6)
    for i in range(6):
        for j in range(6):
            if qd[j] == 0.0:
                continue
            for k in range(6):
                if qd[k] == 0.0:
                    continue
                g = 0.5 * (grads[k][i, j] + grads[j][i, k] - grads[i][j, k])
                c[i] += g * qd[j] * qd[k]
    return c


def potential_gradient(q, masses=None, payload_kg=0.0):
    """dP/dq, the gravity term of the equations of motion.

    `gravity_torque` returns the generalised force gravity applies, which is minus this, so a
    joint asked to hold still needs its negative. The magnitudes in the statics table are the
    same either way; the sign is the convention.
    """
    return -gravity_torque(q, masses, payload_kg)


def inverse_dynamics(q, qd, qdd, masses=None, payload_kg=0.0, rotor_inertia_kgm2=0.0,
                     gear_ratio=1.0):
    """Actuator torque for a motion: M(q) qdd + C(q, qd) qd + dP/dq."""
    q = np.asarray(q, dtype=float)
    qd = np.asarray(qd, dtype=float)
    qdd = np.asarray(qdd, dtype=float)
    M = inertia_matrix(q, masses, payload_kg, rotor_inertia_kgm2=rotor_inertia_kgm2,
                       gear_ratio=gear_ratio)
    return M @ qdd + coriolis(q, qd, masses, payload_kg) + potential_gradient(q, masses, payload_kg)


def kinetic_energy(q, qd, masses=None, payload_kg=0.0):
    qd = np.asarray(qd, dtype=float)
    return 0.5 * float(qd @ inertia_matrix(q, masses, payload_kg) @ qd)


def potential_energy(q, masses=None, payload_kg=0.0):
    """Gravitational energy, with the base plane as zero."""
    return float(sum(link["mass"] * G * link["com"][2]
                     for link in _links(q, masses, payload_kg)))


#: friction, off by default and expressed as a fraction of each joint's own torque limit, so the
#: size of the assumption is a number a reader can argue with instead of a made-up newton-metre
DEFAULT_FRICTION_COULOMB_FRAC = 0.0
DEFAULT_FRICTION_VISCOUS_FRAC_PER_RAD_S = 0.0
FRICTION_SMOOTH_RAD_S = 0.05


def friction_torque(qd, limits=None, coulomb_frac=DEFAULT_FRICTION_COULOMB_FRAC,
                    viscous_frac_per_rad_s=DEFAULT_FRICTION_VISCOUS_FRAC_PER_RAD_S):
    """Torque a joint has to spend fighting its own friction, per joint.

    Coulomb friction is a constant that opposes motion, so it is signed by the joint's speed; the
    sign is smoothed over FRICTION_SMOOTH_RAD_S so a sample sitting near zero speed does not flip
    between +tau and -tau and report a spike that is not there. Viscous friction is linear in
    speed. Both are sized against the joint's own torque limit, and both default to zero.
    """
    limits = TORQUE_LIMITS if limits is None else np.asarray(limits, dtype=float)
    qd = np.asarray(qd, dtype=float)
    return (coulomb_frac * limits * np.tanh(qd / FRICTION_SMOOTH_RAD_S)
            + viscous_frac_per_rad_s * limits * qd)


def motor_torque_available(qd, motor):
    """Torque a real drive can still deliver at each joint speed.

    A motor's torque falls as it speeds up: the back-EMF eats the voltage that would drive the
    current, so the curve is close to a straight line from stall torque at zero speed to nothing at
    the no-load speed. ``motor`` is ``{"stall": per-joint N*m, "no_load": per-joint rad/s}``. A flat
    torque limit - what the rest of this package uses - is the curve of a motor that does not exist.

    The straight line is one curve among several, and the Limits used to call it "the most favourable
    curve the limits allow". It is not: a drive that holds stall torque to a corner speed and then
    holds constant power above it delivers more torque at every speed between the corner and no-load,
    at the same two endpoints. ``motor["corner_frac"]`` is that corner as a fraction of the no-load
    speed, and the section above prices what the shape is worth. Absent, the curve is the line, which
    is what every table published before that section was computed with.
    """
    stall = np.asarray(motor["stall"], dtype=float)
    no_load = np.asarray(motor["no_load"], dtype=float)
    speed = np.abs(np.asarray(qd, dtype=float))
    corner = motor.get("corner_frac")
    if corner is None:
        frac = speed / no_load
        return np.maximum(stall * (1.0 - frac), 1e-3 * stall)
    corner_speed = float(corner) * no_load
    flat = np.where(speed <= corner_speed, stall, stall * corner_speed / np.maximum(speed, 1e-9))
    return np.maximum(flat, 1e-3 * stall)


def _peak_usage(ts, qs, payload_kg, limits, motor=None, friction=None,
                rotor_inertia_kgm2=0.0, gear_ratio=1.0, gearbox_efficiency=1.0, masses=None):
    """Peak torque and per-joint usage of the limits on a sampled trajectory.

    With ``motor`` the usage is against the torque still available at that joint's speed rather
    than against a flat limit. With ``friction`` the torque that joint has to spend on its own
    friction is added to what the motor must deliver, since the drive has to supply both.
    """
    qd = np.gradient(qs, ts, axis=0)
    qdd = np.gradient(qd, ts, axis=0)
    taus = np.asarray([inverse_dynamics(qs[i], qd[i], qdd[i], masses=masses,
                                        payload_kg=payload_kg,
                                        rotor_inertia_kgm2=rotor_inertia_kgm2,
                                        gear_ratio=gear_ratio)
                       for i in range(len(ts))])
    need = np.abs(taus)
    if friction is not None:
        f = np.asarray([friction_torque(qd[i], limits,
                                        friction.get("coulomb_frac",
                                                     DEFAULT_FRICTION_COULOMB_FRAC),
                                        friction.get("viscous_frac_per_rad_s",
                                                     DEFAULT_FRICTION_VISCOUS_FRAC_PER_RAD_S))
                        for i in range(len(ts))])
        need = need + np.abs(f)
    if gearbox_efficiency and gearbox_efficiency != 1.0:
        # the motor is on the far side of the gearbox, so it delivers the joint torque divided by
        # the efficiency: the difference is heat in the mesh, not motion at the joint
        need = need / gearbox_efficiency
    if motor is None:
        use = need / limits
    else:
        use = need / motor_torque_available(qd, motor)
    return np.max(np.abs(taus), axis=0), use, taus


def time_scale_for_torque(q0, q1, payload_kg=0.0, limits=None, samples=101,
                          k_hi=12.0, iters=12, motor=None, friction=None,
                          rotor_inertia_kgm2=0.0, gear_ratio=1.0, gearbox_efficiency=1.0,
                          masses=None):
    """Smallest multiple of the speed-limited time at which the move also fits the torques.

    Slowing a move by a factor k divides every joint speed by k and every acceleration by k^2, so
    the inertial and velocity terms fall as 1/k^2 while the gravity term does not fall at all. The
    feasible time scale is therefore not a ratio of torques and it is found by bisection on k: the
    move is re-timed at each trial and its torques recomputed. k = 1 means the speed-limited
    timing already fits and nothing has to be slowed down.
    """
    from . import timing
    q0 = np.asarray(q0, dtype=float)
    q1 = np.asarray(q1, dtype=float)
    limits = TORQUE_LIMITS if limits is None else np.asarray(limits, dtype=float)
    base = timing.move(q0, q1, samples=samples)

    def at(k):
        mv = timing.move(q0, q1, vmax=timing.VMAX / k, amax=timing.AMAX / (k * k),
                         samples=samples)
        ts = np.asarray(mv["t"], dtype=float)
        qs = np.asarray(mv["q"], dtype=float)
        peak, use, _ = _peak_usage(ts, qs, payload_kg, limits, motor=motor, friction=friction,
                                   rotor_inertia_kgm2=rotor_inertia_kgm2,
                                   gear_ratio=gear_ratio,
                                   gearbox_efficiency=gearbox_efficiency, masses=masses)
        return mv, float(np.max(use)), int(np.argmax(np.max(use, axis=0)))

    mv1, usage1, worst1 = at(1.0)
    out = {
        "motor_curve": motor is not None,
        "friction": dict(friction) if friction is not None else None,
        "gear_ratio": float(gear_ratio),
        "rotor_inertia_kgm2": float(rotor_inertia_kgm2),
        "gearbox_efficiency": float(gearbox_efficiency),
        "duration_speed_limited_s": float(base["duration_s"]),
        "payload_kg": float(payload_kg),
        "limits": limits.tolist(),
        "fits_at_speed_limited_time": bool(usage1 <= 1.0),
        "usage_at_speed_limited_time": usage1,
        "worst_joint": worst1 + 1,
    }
    if usage1 <= 1.0:
        out.update({"scale": 1.0, "duration_s": float(base["duration_s"]),
                    "usage": usage1, "fits": True})
        return out
    lo, hi = 1.0, float(k_hi)
    mv_hi, usage_hi, worst_hi = at(hi)
    if usage_hi > 1.0:
        out.update({"scale": None, "duration_s": None, "usage": usage_hi,
                    "worst_joint": worst_hi + 1, "fits": False,
                    "note": "does not fit the torque limits even at %g times the time" % k_hi})
        return out
    best = (hi, mv_hi, usage_hi, worst_hi)
    for _ in range(int(iters)):
        mid = 0.5 * (lo + hi)
        mv_m, usage_m, worst_m = at(mid)
        if usage_m <= 1.0:
            hi, best = mid, (mid, mv_m, usage_m, worst_m)
        else:
            lo = mid
    out.update({"scale": best[0], "duration_s": float(best[1]["duration_s"]),
                "usage": best[2], "worst_joint": best[3] + 1, "fits": True})
    return out


def torque_along_move(q0, q1, samples=101, payload_kg=0.0, limits=None, motor=None,
                      friction=None, vmax=None, amax=None):
    """Peak torque on every joint along a rest-to-rest move, against the joint limits.

    The trajectory is the trapezoidal one from `timing.move`, differentiated numerically for
    the velocity and acceleration the inverse dynamics needs. With ``motor`` the usage is against
    the torque still available at each sample's joint speed rather than against a flat limit, so a
    move that is fine statically can still fail at the speed it is timed for.
    """
    from . import timing
    limits = TORQUE_LIMITS if limits is None else np.asarray(limits, dtype=float)
    mv = timing.move(q0, q1, vmax=vmax, amax=amax, samples=samples)
    ts = np.asarray(mv["t"], dtype=float)
    qs = np.asarray(mv["q"], dtype=float)
    if len(ts) < 3:
        return {"duration_s": 0.0, "peak_torque": np.zeros(6).tolist(),
                "limits": limits.tolist(), "peak_usage": 0.0, "worst_joint": 0,
                "can_move": True, "samples": []}
    qd = np.gradient(qs, ts, axis=0)
    qdd = np.gradient(qd, ts, axis=0)
    taus, usage = [], []
    for i in range(len(ts)):
        tau = inverse_dynamics(qs[i], qd[i], qdd[i], payload_kg=payload_kg)
        taus.append(tau.tolist())
        avail = limits if motor is None else motor_torque_available(qd[i], motor)
        need = np.abs(tau)
        if friction is not None:
            need = need + np.abs(friction_torque(
                qd[i], limits, friction.get("coulomb_frac", DEFAULT_FRICTION_COULOMB_FRAC),
                friction.get("viscous_frac_per_rad_s", DEFAULT_FRICTION_VISCOUS_FRAC_PER_RAD_S)))
        usage.append((need / avail).tolist())
    peak = np.max(np.abs(np.asarray(taus)), axis=0)
    use = np.max(np.asarray(usage), axis=0)
    # where the worst point is, and how fast that joint is going there: with a motor curve the
    # answer is not a percentage of a constant, it is a speed the motor cannot hold torque at
    _u = np.asarray(usage)
    _wi = int(np.unravel_index(np.argmax(_u), _u.shape)[0])
    worst_speed = float(abs(qd[_wi][int(np.argmax(_u[_wi]))]))
    return {"duration_s": float(mv["duration_s"]), "peak_torque": peak.tolist(),
            "limits": limits.tolist(), "motor_curve": motor is not None,
            "friction": dict(friction) if friction is not None else None,
            "peak_usage": float(np.max(use)),
            "worst_joint": int(np.argmax(use)), "can_move": bool(np.all(use <= 1.0)),
            "worst_joint_speed_rad_s": worst_speed,
            "samples": [{"t": float(ts[i]), "torque": taus[i], "usage": usage[i]}
                        for i in range(len(ts))]}


#: a plausible rotor for a servo of this size, kg m^2. Assumed, like everything else here.
ROTOR_INERTIA_KGM2 = 1.0e-4

#: a plausible spur or planetary mesh efficiency. Assumed, and it is the optimistic end: a
#: multi-stage planetary at a high ratio loses more than this.
GEARBOX_EFFICIENCY = 0.85


def gearbox_effect(q0, q1, payload_kg=0.0, rotor_inertia_kgm2=ROTOR_INERTIA_KGM2,
                   ratios=(10.0, 50.0, 100.0), efficiency=GEARBOX_EFFICIENCY, samples=41,
                   k_hi=12.0):
    """What putting a gearbox between the motor and the joint does to the same move.

    Two things arrive with a gearbox and neither is free. The rotor turns N times faster than the
    joint, so its inertia is felt at the joint as N^2 times its own: that term lands on the mass
    matrix diagonal and nowhere else, because the rotor turns with the joint whatever the arm is
    doing. And the mesh loses a fraction of the torque, so the motor delivers the joint torque
    divided by the efficiency. The rows separate the two: inertia only, then both together.

    Slowing the move down buys the inertia back - it falls as 1/k^2 - and does not buy the
    efficiency back at all, because the pose has to be held whatever the pace. A row that has no
    time scale says which joint and how much of it is left when the move is already slow.
    """
    q0 = np.asarray(q0, dtype=float)
    q1 = np.asarray(q1, dtype=float)
    q_ref = 0.5 * (q0 + q1)
    diag = np.diag(inertia_matrix(q_ref, payload_kg=payload_kg))
    plain = time_scale_for_torque(q0, q1, payload_kg=payload_kg, samples=samples)
    rows = []
    for ratio in ratios:
        reflected = ratio * ratio * rotor_inertia_kgm2
        inertia_only = time_scale_for_torque(
            q0, q1, payload_kg=payload_kg, samples=samples, k_hi=k_hi,
            rotor_inertia_kgm2=rotor_inertia_kgm2, gear_ratio=ratio, gearbox_efficiency=1.0)
        both = time_scale_for_torque(
            q0, q1, payload_kg=payload_kg, samples=samples, k_hi=k_hi,
            rotor_inertia_kgm2=rotor_inertia_kgm2, gear_ratio=ratio,
            gearbox_efficiency=efficiency)
        rows.append({"ratio": ratio, "reflected_kgm2": reflected,
                     "share_of_base": float(reflected / max(diag[0], 1e-12)),
                     "share_at_wrist": float(reflected / max(diag[-1], 1e-12)),
                     "scale_inertia_only": inertia_only["scale"],
                     "duration_inertia_only_s": inertia_only["duration_s"],
                     "usage_inertia_only": inertia_only["usage"],
                     "worst_joint_inertia_only": inertia_only["worst_joint"],
                     "scale": both["scale"], "duration_s": both["duration_s"],
                     "usage": both["usage"], "worst_joint": both["worst_joint"]})
    return {"payload_kg": float(payload_kg), "rotor_inertia_kgm2": float(rotor_inertia_kgm2),
            "efficiency": float(efficiency), "k_hi": float(k_hi),
            "own_inertia_kgm2": diag.tolist(),
            "scale_without_gearbox": plain["scale"],
            "usage_without_gearbox": plain["usage"],
            "duration_without_gearbox_s": plain["duration_s"], "rows": rows}


def _scale_cell(scale, duration, usage, worst_joint, k_hi):
    if scale is None:
        return "no fit: %.0f%% of joint %d at %gx the time" % (100.0 * usage, worst_joint, k_hi)
    return "%.2fx, %.3f s" % (scale, duration)


def gearbox_markdown(eff):
    lines = ["The same move with a gearbox: %.4f kg m^2 of rotor behind each joint, mesh efficiency "
             "%.0f%%." % (eff["rotor_inertia_kgm2"], 100.0 * eff["efficiency"]), "",
             "| gear ratio | rotor felt at each joint | against joint 1's own inertia | time, inertia "
             "only | time, inertia and mesh |",
             "| --- | --- | --- | --- | --- |"]
    for r in eff["rows"]:
        lines.append("| %g:1 | %.4f kg m^2 | %.2fx | %s | %s |" % (
            r["ratio"], r["reflected_kgm2"], r["share_of_base"],
            _scale_cell(r["scale_inertia_only"], r["duration_inertia_only_s"],
                        r["usage_inertia_only"], r["worst_joint_inertia_only"], eff["k_hi"]),
            _scale_cell(r["scale"], r["duration_s"], r["usage"], r["worst_joint"], eff["k_hi"])))
    mid = eff["rows"][len(eff["rows"]) // 2]
    lines.append("")
    lines.append(textwrap.fill(
        "Without a gearbox the same move needs %.2f times the speed-limited time (%.3f s). The rotor "
        "is felt at every joint as the ratio squared times its own inertia, so at %g:1 it is %.2f "
        "times what the arm itself has at joint 1 - half the whole arm, in one number - and the move "
        "goes to %s. The wrist is worse: this arm's wrist bodies are lumps of a few grams, so the same "
        "rotor is %.0f times the inertia joint 6 has to move, which is the honest reason a real wrist "
        "is geared and this model's is not."
        % (eff["scale_without_gearbox"], eff["duration_without_gearbox_s"], mid["ratio"],
           mid["share_of_base"],
           "%.2f times the time (%.3f s)" % (mid["scale_inertia_only"],
                                             mid["duration_inertia_only_s"])
           if mid["scale_inertia_only"] is not None else "no time at all",
           mid["share_at_wrist"]), width=92))
    lines.append("")
    last = eff["rows"][-1]
    pose_share = 100.0 * last["usage"] * eff["efficiency"]
    lines.append(textwrap.fill(
        "The mesh is the part slowing down cannot pay for. With %.0f%% efficiency the motor delivers "
        "the joint torque divided by it, and at the slowest pace this sweeps (%g times the time) the "
        "pose itself still needs %.0f%% of joint %d's limit, so the %.0f%% the mesh adds takes it to "
        "%.0f%% and no further slowing helps: the pose has to be held whatever the speed. That is the "
        "same gravity floor the friction section runs into from the other side."
        % (100.0 * eff["efficiency"], eff["k_hi"], pose_share, last["worst_joint"],
           100.0 * (1.0 / eff["efficiency"] - 1.0), 100.0 * last["usage"]), width=92))
    return "\n".join(lines)

#: the corner speeds the motor curve's shape is priced at, as a fraction of the no-load speed. 1.0 is
#: a drive that holds stall torque all the way to no-load - the flat curve - and None is the straight
#: line the package shipped with.
MOTOR_CORNERS = (0.2, 0.4, 0.6, 0.8, 1.0)


def motor_shape_sweep(q0, q1, payload_kg=0.0, corners=MOTOR_CORNERS, samples=101):
    """What the shape of the motor curve is worth, at the same stall torque and no-load speed.

    The Limits used to say the straight line is "the most favourable curve the limits allow". It is
    not, and this is the measurement: a constant-torque-then-constant-power drive has the same two
    endpoints and more torque at every speed in between, so it is faster, while a drive that gives up
    its torque early is slower. The straight line is the comparison, and the flat curve at corner 1.0
    is the control that says the knee code does what it says.
    """
    line_motor = {"stall": TORQUE_LIMITS, "no_load": np.array([12.0, 12.0, 12.0, 3.0, 3.0, 3.0])}
    from . import timing
    line_motor["no_load"] = np.asarray(timing.VMAX, dtype=float)
    base = time_scale_for_torque(q0, q1, payload_kg=payload_kg, motor=line_motor, samples=samples)
    rows = [{"corner_frac": None, "scale": base["scale"], "duration_s": base["duration_s"],
             "of_line_pct": 100.0, "usage_at_speed_limited_time": base["usage_at_speed_limited_time"]}]
    for corner in corners:
        r = time_scale_for_torque(q0, q1, payload_kg=payload_kg,
                                  motor={**line_motor, "corner_frac": corner}, samples=samples)
        rows.append({"corner_frac": corner, "scale": r["scale"], "duration_s": r["duration_s"],
                     "of_line_pct": 100.0 * r["scale"] / base["scale"],
                     "usage_at_speed_limited_time": r["usage_at_speed_limited_time"]})
    return rows


def motor_shape_markdown(rows) -> str:
    out = ["| motor curve | time scale | move time | against the straight line |",
           "| --- | ---: | ---: | ---: |"]
    for r in rows:
        name = ("straight line to no-load" if r["corner_frac"] is None
                else "corner at %.1f of no-load" % r["corner_frac"])
        out.append("| %s | %.3f | %.3f s | %.1f%% |" % (
            name, r["scale"], r["duration_s"], r["of_line_pct"]))
    return "\n".join(out)

