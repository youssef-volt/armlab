"""A 6R arm with a spherical wrist: geometry, forward kinematics, Jacobian, joint limits.

The layout is the standard anthropomorphic arm: a base rotation about z, a shoulder and an
elbow pitching in the vertical plane, then a three-roll wrist whose axes meet at one point.
Link lengths are in the range of a small industrial arm (300 mm upper arm, 260 mm forearm).

Two independent forward kinematics live here on purpose. `forward` multiplies the frame chain
in the usual way; `screw_forward` uses the product of exponentials with the joint axes read off
the home configuration. They are written from different formulas, so when they agree to 1e-15
the frame chain is right; tests/test_armlab.py checks that.
"""
import numpy as np

#: link geometry, metres
L1 = 0.12    # base height, shoulder axis above the base plane
L2 = 0.30    # upper arm, shoulder to elbow
L3 = 0.26    # forearm, elbow to wrist centre
L6 = 0.08    # wrist centre to tool flange

#: joint limits, radians
LIMITS = np.array([
    [-np.pi, np.pi],
    [-2.40, 2.40],
    [-2.60, 2.60],
    [-np.pi, np.pi],
    [-2.00, 2.00],
    [-np.pi, np.pi],
])

JOINT_NAMES = ("base", "shoulder", "elbow", "wrist roll", "wrist pitch", "wrist roll 2")


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]])


def ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0.0, s, 0.0], [0.0, 1.0, 0.0, 0.0], [-s, 0.0, c, 0.0], [0.0, 0.0, 0.0, 1.0]])


def tx(d):
    T = np.eye(4)
    T[0, 3] = d
    return T


def tz(d):
    T = np.eye(4)
    T[2, 3] = d
    return T


def frames(q, wrist_offset_m: float = 0.0):
    """Every frame from the base to the tool flange, plus the wrist centre frame.

    ``wrist_offset_m`` is the one number the spherical closed form cannot have: a translation along
    the fourth axis' own x between the wrist centre and the roll joint, which is what an offset wrist
    (a UR5, say) has and this arm does not. At zero - the default, and what every published number
    here was computed with - the three wrist axes meet at a point and the closed form is exact.
    """
    q = np.asarray(q, dtype=float)
    T = np.eye(4)
    out = [T.copy()]
    T = T @ rz(q[0]); out.append(T.copy())
    T = T @ tz(L1); out.append(T.copy())
    T = T @ ry(q[1]); out.append(T.copy())
    T = T @ tx(L2); out.append(T.copy())
    T = T @ ry(q[2]); out.append(T.copy())
    T = T @ tx(L3); out.append(T.copy())
    wrist = T.copy()               # origin of frame 3: the wrist centre
    T = T @ rz(q[3])
    if wrist_offset_m:
        T = T @ tx(wrist_offset_m)
    out.append(T.copy())
    T = T @ ry(q[4]); out.append(T.copy())
    T = T @ rz(q[5]); out.append(T.copy())
    T = T @ tz(L6); out.append(T.copy())
    return out, wrist


def forward(q, wrist_offset_m: float = 0.0):
    """Tool flange pose for joint angles q."""
    out, _ = frames(q, wrist_offset_m)
    return out[-1]


def screw_forward(q):
    """Product of exponentials about the joint axes taken at the home configuration."""
    q = np.asarray(q, dtype=float)
    home, _ = frames(np.zeros(6))
    out = np.eye(4)
    T = np.eye(4)
    # rebuild the chain one joint at a time, reading each axis from the home configuration
    chain = [np.eye(4)]
    T = np.eye(4)
    T = T @ tz(L1); chain.append(T.copy())
    T = T @ tx(L2); chain.append(T.copy())
    T = T @ tx(L3); chain.append(T.copy())
    # axes in home configuration, in base coordinates
    axes_home = [
        (np.array([0.0, 0.0, 1.0]), np.zeros(3)),                      # base, about z at origin
        (np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, L1])),         # shoulder
        (np.array([0.0, 1.0, 0.0]), np.array([L2, 0.0, L1])),          # elbow
        (np.array([0.0, 0.0, 1.0]), np.array([L2 + L3, 0.0, L1])),     # wrist roll
        (np.array([0.0, 1.0, 0.0]), np.array([L2 + L3, 0.0, L1])),     # wrist pitch
        (np.array([0.0, 0.0, 1.0]), np.array([L2 + L3, 0.0, L1])),     # wrist roll 2
    ]
    M = np.eye(4)
    M[:3, :3] = np.eye(3)
    M[:3, 3] = np.array([L2 + L3, 0.0, L1 + L6])
    for (w, p), qi in zip(axes_home, q):
        out = out @ _exp_twist(w, p, qi)
    return out @ M


def _exp_twist(w, p, theta):
    """Exponential of a rotational twist: rotate theta about the axis through p."""
    w = w / np.linalg.norm(w)
    K = np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])
    R = np.eye(3) + np.sin(theta) * K + (1 - np.cos(theta)) * (K @ K)
    t = (np.eye(3) - R) @ p
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def jacobian(q):
    """Geometric Jacobian of the tool flange, 6x6, in base coordinates."""
    q = np.asarray(q, dtype=float)
    out, _ = frames(q)
    pe = out[-1][:3, 3]
    J = np.zeros((6, 6))
    axes = [(out[1], [0, 0, 1]), (out[3], [0, 1, 0]), (out[5], [0, 1, 0]),
            (out[7], [0, 0, 1]), (out[8], [0, 1, 0]), (out[9], [0, 0, 1])]
    for i, (T, ax) in enumerate(axes):
        w = T[:3, :3] @ np.array(ax, dtype=float)
        p = T[:3, 3]
        J[:3, i] = np.cross(w, pe - p)
        J[3:, i] = w
    return J


def manipulability(q):
    J = jacobian(q)
    return float(np.sqrt(max(np.linalg.det(J @ J.T), 0.0)))


def in_limits(q, tol=0.0):
    q = np.asarray(q, dtype=float)
    return bool(np.all(q >= LIMITS[:, 0] - tol) and np.all(q <= LIMITS[:, 1] + tol))


def clip(q):
    return np.clip(np.asarray(q, dtype=float), LIMITS[:, 0], LIMITS[:, 1])


def random_config(rng, margin=0.0):
    lo = LIMITS[:, 0] + margin
    hi = LIMITS[:, 1] - margin
    return lo + (hi - lo) * rng.random(6)


def pose_error(T_target, T_now):
    """Position error in metres and orientation error in radians.

    The angle comes from atan2 of the skew part against the trace rather than arccos of the
    trace alone: arccos loses about half its digits near zero, which would put a floor of
    1e-8 rad on an error that is really 1e-16 and make the solver look worse than it is.
    """
    dp = np.linalg.norm(T_target[:3, 3] - T_now[:3, 3])
    dR = T_target[:3, :3] @ T_now[:3, :3].T
    v = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) * 0.5
    s = float(np.linalg.norm(v))
    c = float((np.trace(dR) - 1.0) * 0.5)
    return dp, float(np.arctan2(s, c))


def rotation_vector(R):
    """Axis-angle vector of a rotation matrix, the form the numeric solver drives to zero."""
    c = float(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
    theta = np.arccos(c)
    if theta < 1e-12:
        return np.zeros(3)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * np.sin(theta))
    return w * theta
