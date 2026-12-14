"""Inverse kinematics two ways: the closed form for this geometry, and damped least squares.

The closed form is the reason the accuracy numbers mean something. For this arm the wrist
axes meet at one point, so the position of that point fixes the first three joints with
elementary geometry, and the wrist is then a ZYZ decomposition. That gives at most eight
exact solutions, and `roundtrip` in bench.py checks them against forward kinematics rather
than against their own derivation.

The numeric solver is what you use when the geometry is not this tidy. It is scored on the
same poses, so the README can say what the closed form buys in success rate, accuracy and
time instead of asserting that it is better.
"""
import math

import numpy as np

from . import robot as rb


def _zyz(R, prefer=None):
    """R = Rz(a) Ry(b) Rz(c) -> two (a, b, c) branches.

    At the wrist singularity (b = 0 or pi) the two rolls are one rotation: only a + c is determined,
    and any split between them describes the same pose. ``prefer`` is the previous joint vector, and
    its (q4, q6) pair decides the split, so a path that crosses the singularity keeps the joint it
    was already using instead of lurching to the a = 0 parameterisation.
    """
    M = R
    sb = np.hypot(M[0, 2], M[1, 2])
    out = []
    if sb > 1e-9:
        b = np.arctan2(sb, M[2, 2])
        a = np.arctan2(M[1, 2], M[0, 2])
        c = np.arctan2(M[2, 1], -M[2, 0])
        out.append((a, b, c))
        out.append((a + np.pi, -b, c + np.pi))
    else:
        # wrist pitch at zero: only a + c is determined, so the split is a free choice
        total = np.arctan2(-M[0, 1], M[0, 0]) if M[2, 2] > 0 else np.arctan2(M[0, 1], -M[0, 0])
        b = 0.0 if M[2, 2] > 0 else np.pi
        a = 0.0 if prefer is None else float(prefer[3])
        c = total - a
        out.append((a, b, c))
        out.append((a + np.pi, b, c + np.pi))
    return out


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def analytic(T, prefer=None):
    """Every exact joint solution for a tool pose, before joint limits are applied.

    ``prefer`` is the previous joint vector, used only to fix the free split at a wrist singularity;
    with ``None`` the singular branch uses a = 0, which is what every result committed before this
    used.
    """
    T = np.asarray(T, dtype=float)
    p = T[:3, 3]
    R = T[:3, :3]
    pw = p - rb.L6 * R[:, 2]                     # wrist centre
    px, py, pz = pw
    rho = np.hypot(px, py)
    sols = []
    for sign in (1.0, -1.0):
        theta1 = np.arctan2(py, px) if sign > 0 else np.arctan2(py, px) + np.pi
        u = sign * rho
        v = rb.L1 - pz
        c3 = (u * u + v * v - rb.L2 ** 2 - rb.L3 ** 2) / (2 * rb.L2 * rb.L3)
        if c3 < -1.0 - 1e-9 or c3 > 1.0 + 1e-9:
            continue
        c3 = float(np.clip(c3, -1.0, 1.0))
        for s3sign in (1.0, -1.0):
            theta3 = s3sign * np.arccos(c3)
            theta2 = np.arctan2(v, u) - np.arctan2(rb.L3 * np.sin(theta3),
                                                   rb.L2 + rb.L3 * np.cos(theta3))
            R03 = rb.rz(theta1)[:3, :3] @ rb.ry(theta2)[:3, :3] @ rb.ry(theta3)[:3, :3]
            R36 = R03.T @ R
            for a, b, c in _zyz(R36, prefer):
                q = wrap(np.array([theta1, theta2, theta3, a, b, c]))
                if not any(np.abs(wrap(q - s)).max() < 1e-9 for s in sols):
                    sols.append(q)
    return sols


def _dls_step(J, e, damping):
    JJt = J @ J.T
    return J.T @ np.linalg.solve(JJt + damping * damping * np.eye(6), e)


def solve_numeric(T_target, seed, max_iter=200, tol_p=1e-6, tol_r=1e-6, damping=0.02):
    """Damped least squares with a backtracking line search and joint-limit clipping."""
    q = rb.clip(np.asarray(seed, dtype=float))
    T = rb.forward(q)
    dp, dr = rb.pose_error(T_target, T)
    best = (np.linalg.norm(np.concatenate([[dp], [dr]])), q.copy())
    for it in range(max_iter):
        if dp < tol_p and dr < tol_r:
            return {"q": q, "iterations": it, "pos_err": dp, "rot_err": dr, "ok": True,
                    "reason": "converged"}
        J = rb.jacobian(q)
        e = np.concatenate([T_target[:3, 3] - T[:3, 3],
                            rb.rotation_vector(T_target[:3, :3] @ T[:3, :3].T)])
        dq = _dls_step(J, e, damping)
        n = np.linalg.norm(dq)
        if n > 0.3:
            dq *= 0.3 / n
        step = 1.0
        improved = False
        for _ in range(8):
            q_try = rb.clip(q + step * dq)
            T_try = rb.forward(q_try)
            dp_try, dr_try = rb.pose_error(T_target, T_try)
            cost = np.linalg.norm(np.concatenate([[dp_try], [dr_try]]))
            if cost < best[0]:
                best = (cost, q_try.copy())
            if cost < np.linalg.norm(np.concatenate([[dp], [dr]])):
                q, T, dp, dr = q_try, T_try, dp_try, dr_try
                improved = True
                break
            step *= 0.5
        if not improved:
            break
    ok = dp < tol_p and dr < tol_r
    reason = "converged" if ok else ("at a joint limit" if np.any(
        np.isclose(q, rb.LIMITS[:, 0], atol=1e-9) | np.isclose(q, rb.LIMITS[:, 1], atol=1e-9))
        else "stalled before tolerance")
    return {"q": q, "iterations": it + 1, "pos_err": dp, "rot_err": dr, "ok": ok, "reason": reason}


def solve_lm(T_target, seed, max_iter=200, tol_p=1e-6, tol_r=1e-6, lam0=1e-2):
    """Levenberg-Marquardt: the same step as damped least squares, with the damping adapting.

    Damped least squares fixes its damping and relies on a line search to stay stable. LM moves the
    damping instead: a step that lowers the cost is accepted and the damping shrinks (the problem
    looks locally linear), a step that does not is rejected and the damping grows (it does not). That
    is the same idea as the line search, spent on a different knob, and the question this function
    exists to answer is whether the knob matters on this arm.
    """
    q = rb.clip(np.asarray(seed, dtype=float))
    T = rb.forward(q)
    dp, dr = rb.pose_error(T_target, T)
    cost = float(np.linalg.norm(np.concatenate([[dp], [dr]])))
    lam = lam0
    it = 0
    while it < max_iter:
        if dp < tol_p and dr < tol_r:
            return {"q": q, "iterations": it, "pos_err": dp, "rot_err": dr, "ok": True,
                    "reason": "converged"}
        J = rb.jacobian(q)
        e = np.concatenate([T_target[:3, 3] - T[:3, 3],
                            rb.rotation_vector(T_target[:3, :3] @ T[:3, :3].T)])
        accepted = False
        for _ in range(12):
            dq = _dls_step(J, e, math.sqrt(lam))   # lam lands on the diagonal, not lam^2
            n = np.linalg.norm(dq)
            if n > 0.3:
                dq *= 0.3 / n
            q_try = rb.clip(q + dq)
            T_try = rb.forward(q_try)
            dp_try, dr_try = rb.pose_error(T_target, T_try)
            cost_try = float(np.linalg.norm(np.concatenate([[dp_try], [dr_try]])))
            if cost_try < cost:
                q, T, dp, dr, cost = q_try, T_try, dp_try, dr_try, cost_try
                lam = max(lam / 3.0, 1e-9)
                accepted = True
                break
            lam = min(lam * 10.0, 1e6)
        it += 1
        if not accepted:
            break
    ok = dp < tol_p and dr < tol_r
    reason = "converged" if ok else ("at a joint limit" if np.any(
        np.isclose(q, rb.LIMITS[:, 0], atol=1e-9) | np.isclose(q, rb.LIMITS[:, 1], atol=1e-9))
        else "stalled before tolerance")
    return {"q": q, "iterations": it, "pos_err": dp, "rot_err": dr, "ok": ok, "reason": reason}


def solve(T, seed=None, prefer=None, numeric_fallback=True):
    """Closed form first, joint limits applied, then the branch nearest the seed.

    Falls back to the numeric solver only when no closed-form branch survives the limits,
    which is exactly the case the README reports as a limit failure.

    ``numeric_fallback=False`` skips that fallback and reports the pose as out of limits
    immediately. The numeric solver runs up to 200 damped iterations for a pose that is usually
    simply outside the workspace, so a caller sweeping thousands of poses - a slice, a raster of
    strokes - wants it off: the answer for an unreachable pose is the same either way, and it is
    two orders of magnitude cheaper.
    """
    seed = np.zeros(6) if seed is None else np.asarray(seed, dtype=float)
    prefer = seed if prefer is None else np.asarray(prefer, dtype=float)
    sols = [s for s in analytic(T, prefer=prefer) if rb.in_limits(s)]
    if sols:
        best = min(sols, key=lambda s: np.linalg.norm(wrap(s - prefer)))
        dp, dr = rb.pose_error(T, rb.forward(best))
        return {"q": best, "pos_err": dp, "rot_err": dr, "ok": True, "reason": "closed form",
                "n_solutions": len(sols), "solver": "analytic"}
    if not numeric_fallback:
        raw = analytic(T)
        q = rb.clip(raw[0]) if raw else rb.clip(prefer)
        dp, dr = rb.pose_error(T, rb.forward(q))
        return {"q": q, "pos_err": dp, "rot_err": dr, "ok": False,
                "reason": "no closed-form branch inside the joint limits",
                "n_solutions": 0, "solver": "analytic"}
    num = solve_numeric(T, seed)
    num["solver"] = "numeric"
    num["n_solutions"] = 0
    return num
