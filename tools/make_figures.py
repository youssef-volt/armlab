"""Rebuild every figure in the README from results/bench.json and the arm model."""
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from armlab import dynamics, ik, path, pathsweep, robot as rb, timing

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RES = os.path.join(ROOT, "results")
BG = "#0e1116"
FG = "#e6edf3"
MUTED = "#9aa7b4"
TEAL = "#12b886"
ACCENT = "#e8590c"
AMBER = "#f59f00"
BLOCKED = "#5c6b7a"
VIOLET = "#9775fa"
GRID = "#222a33"

plt.rcParams.update({
    "figure.facecolor": BG, "axes.facecolor": BG, "savefig.facecolor": BG,
    "text.color": FG, "axes.labelcolor": FG, "xtick.color": MUTED, "ytick.color": MUTED,
    "axes.edgecolor": GRID, "grid.color": GRID, "font.size": 10,
    "axes.titlesize": 11, "axes.titleweight": "bold", "figure.dpi": 130,
})


def load():
    with open(os.path.join(RES, "bench.json")) as fh:
        return json.load(fh)


def chain(q):
    """Joint positions from base to tool, for drawing."""
    out, _ = rb.frames(q)
    return np.array([np.zeros(3), out[2][:3, 3], out[4][:3, 3], out[6][:3, 3], out[-1][:3, 3]])


def view_matrix(az_deg=-55.0, elev_deg=22.0):
    """Axonometric view: rotate about z, tilt about x, then read (x, z) as the screen."""
    az, el = np.radians(az_deg), np.radians(elev_deg)
    Rz = np.array([[np.cos(az), -np.sin(az), 0.0], [np.sin(az), np.cos(az), 0.0], [0.0, 0.0, 1.0]])
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, np.cos(el), -np.sin(el)], [0.0, np.sin(el), np.cos(el)]])
    return Rx @ Rz


VIEW = view_matrix()


def to2d(P, V=None):
    Q = np.atleast_2d(P) @ (VIEW if V is None else V).T
    return Q[:, 0], Q[:, 2]


def floor_grid(ax, half=0.8, step=0.2):
    for v in np.arange(-half, half + 1e-9, step):
        for a, b in (((v, -half, 0.0), (v, half, 0.0)), ((-half, v, 0.0), (half, v, 0.0))):
            u, w = to2d(np.array([a, b]))
            ax.plot(u, w, color="#1b2430", lw=0.6, zorder=0)


def draw_arm(ax, q, colour=TEAL, alpha=1.0, lw=3.4, tool=True):
    P = chain(q)
    u, v = to2d(P)
    ax.plot(u, v, "-", color=colour, lw=lw, alpha=alpha, zorder=3, solid_capstyle="round")
    ax.plot(u, v, "o", color=BG, ms=6, mec=colour, mew=1.6, alpha=alpha, zorder=4)
    if tool:
        T = rb.forward(q)
        axes = np.vstack([T[:3, 3], T[:3, 3] + 0.06 * T[:3, 0], T[:3, 3] + 0.06 * T[:3, 1],
                          T[:3, 3] + 0.06 * T[:3, 2]])
        uu, vv = to2d(axes)
        for k, c in ((1, AMBER), (2, TEAL), (3, VIOLET)):
            ax.plot([uu[0], uu[k]], [vv[0], vv[k]], color=c, lw=1.4, alpha=alpha, zorder=5)


def fig_poses():
    poses = [
        (np.array([0.0, 0.35, -0.75, 0.0, 0.55, 0.0]), "reaching forward and down"),
        (np.array([0.9, -0.55, 0.85, 0.7, -0.4, 0.3]), "elbow folded, wrist rolled"),
        (np.array([-1.6, 0.75, 0.35, -0.5, 0.9, 1.1]), "reaching up and back"),
    ]
    fig, axes = plt.subplots(1, 3, figsize=(9.6, 4.5))
    for ax, (q, name) in zip(axes, poses):
        floor_grid(ax)
        draw_arm(ax, q)
        ax.set_title(name, fontsize=9, pad=6)
        ax.set_aspect("equal")
        ax.set_xlim(-0.78, 0.78)
        ax.set_ylim(-0.38, 0.92)
        ax.set_xticks([])
        ax.set_yticks([])
        for side in ("top", "right", "bottom", "left"):
            ax.spines[side].set_visible(False)
    fig.tight_layout()
    fig.savefig(os.path.join(RES, "arm_poses.png"), bbox_inches="tight")
    plt.close(fig)


def fig_reachability(b, payload_kg=2.0):
    """Three answers in one map: reachable, holdable, and not in collision with the world."""
    r = b["reachability"]
    xs, zs = np.array(r["x"]), np.array(r["z"])
    R = np.array(r["reachable"])
    F = np.array(r["free"]) if r.get("free") is not None else R.copy()
    down = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])
    grid = np.zeros_like(R)
    for j, z in enumerate(zs):
        for i, x in enumerate(xs):
            if R[j, i] < 0.5:
                continue
            if F[j, i] < 0.5:
                grid[j, i] = 3.0          # reachable, but every branch hits the floor or itself
                continue
            T = np.eye(4)
            T[:3, :3] = down
            T[:3, 3] = [x, 0.0, z]
            sols = [s for s in ik.analytic(T) if rb.in_limits(s)]
            # a pose counts as holdable if any branch inside the limits can hold it
            grid[j, i] = 2.0 if not any(
                dynamics.hold_check(s, payload_kg=payload_kg)["can_hold"] for s in sols) else 1.0

    fig, ax = plt.subplots(figsize=(6.4, 4.6))
    ax.imshow(grid, origin="lower", extent=[xs[0], xs[-1], zs[0], zs[-1]], aspect="auto",
              cmap=matplotlib.colors.ListedColormap(["#151b23", TEAL, AMBER, BLOCKED]), vmin=0,
              vmax=3, interpolation="nearest")
    outer = rb.L2 + rb.L3 + rb.L6
    theta = np.linspace(-np.pi, np.pi, 400)
    ax.plot(outer * np.cos(theta), rb.L1 + outer * np.sin(theta), "--", color=MUTED, lw=1,
            label="outer reach %.2f m" % outer)
    if r.get("floor_z") is not None:
        ax.axhline(r["floor_z"], color=MUTED, ls=":", lw=1.1,
                   label="floor, %.0f mm below the base" % (1000 * -r["floor_z"]))
    ax.plot(0, rb.L1, "o", color=VIOLET, ms=6, label="shoulder")
    from matplotlib.patches import Patch
    handles = [Patch(color=TEAL, label="reachable, clear, holdable at %.0f kg" % payload_kg),
               Patch(color=AMBER, label="clear but not holdable at %.0f kg" % payload_kg),
               Patch(color=BLOCKED, label="reachable but hits the floor or itself")]
    ax.legend(handles=handles, loc="upper left", fontsize=7.6, facecolor=BG, edgecolor=GRID,
              labelcolor=FG, framealpha=0.9)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("z (m)")
    ax.set_ylim(zs[0], zs[-1])
    ax.set_title("Reachable targets, tool pointing straight down")
    free_holdable = float(np.sum(grid == 1.0))
    free_cells = float(np.sum(grid == 1.0) + np.sum(grid == 2.0))
    blocked = float(np.sum(grid == 3.0))
    reach = float(np.sum(R > 0.5))
    ax.text(0.985, 0.965, "%.1f%% of the slice reachable\n"
            "%.1f%% of that blocked by the world\n"
            "%.0f%% of the rest holdable at %.0f kg" % (
                100 * r["fraction"], 100 * blocked / max(reach, 1.0),
                100 * free_holdable / max(free_cells, 1.0), payload_kg),
            transform=ax.transAxes, color=MUTED, fontsize=8.6, ha="right", va="top",
            linespacing=1.5)
    fig.tight_layout()
    fig.savefig(os.path.join(RES, "reachability.png"), bbox_inches="tight")
    plt.close(fig)
    return free_holdable / max(free_cells, 1.0)


def fig_roundtrip(b):
    r, s = b["roundtrip"], b["seeds"]
    fig, axes = plt.subplots(1, 2, figsize=(9.6, 3.6))
    err = np.array(r["pos_err_sample"])
    axes[0].hist(np.log10(np.maximum(err, 1e-18)), bins=28, color=TEAL, alpha=0.9)
    axes[0].set_xlabel("log10 position error (m)")
    axes[0].set_ylabel("poses")
    axes[0].set_title("Closed form against the joints that made the pose")
    axes[0].axvline(np.log10(1e-6), color=AMBER, ls="--", lw=1)
    axes[0].text(np.log10(1e-6), axes[0].get_ylim()[1] * 0.9, " 1 um", color=AMBER, fontsize=8)

    labels = [x["start"] for x in s]
    rates = [100 * x["rate"] for x in s]
    iters = [x["iterations_median"] or 0 for x in s]
    y = np.arange(len(labels))
    axes[1].barh(y, rates, color=VIOLET, alpha=0.9)
    for i, (rate, it) in enumerate(zip(rates, iters)):
        axes[1].text(rate + 1.5, i, "%.0f%%  %d it" % (rate, it), va="center", color=FG, fontsize=8)
    axes[1].set_yticks(y)
    axes[1].set_yticklabels(labels)
    axes[1].set_xlim(0, 118)
    axes[1].set_xlabel("numeric IK success (%)")
    axes[1].set_title("Damped least squares, by starting guess")
    fig.tight_layout()
    fig.savefig(os.path.join(RES, "roundtrip.png"), bbox_inches="tight")
    plt.close(fig)


def fig_singularity(b):
    s = b["singularity"]
    w = np.array(s["manipulability"])
    it = np.array(s["iterations"])
    fig, ax = plt.subplots(figsize=(6.8, 3.6))
    ax.plot(w, color=TEAL, lw=2, label="manipulability")
    ax.set_xlabel("step along the path")
    ax.set_ylabel("sqrt(det(J Jt))", color=TEAL)
    ax.tick_params(axis="y", colors=TEAL)
    ax2 = ax.twinx()
    ax2.plot(it, color=AMBER, lw=1.4, alpha=0.85, label="numeric iterations")
    ax2.set_ylabel("numeric iterations", color=AMBER)
    ax2.tick_params(axis="y", colors=AMBER)
    k = int(np.argmin(w))
    ax.axvline(k, color=VIOLET, ls=":", lw=1)
    ax.text(k, ax.get_ylim()[1] * 0.92, "  weakest pose", color=VIOLET, fontsize=8)
    ax.set_title("Where the arm loses authority, and what the numeric solver does there")
    fig.tight_layout()
    fig.savefig(os.path.join(RES, "singularity.png"), bbox_inches="tight")
    plt.close(fig)


def fig_animation():
    """The solver following a Cartesian path: every frame is a solved pose, not a playback.

    The tool target moves around a ring; each frame is solved in closed form, seeded with the
    previous answer so the branch stays put. The error printed on every frame is therefore the
    real forward-kinematics check of that frame, not an interpolation artefact.
    """
    frames_q, frames_err, targets = [], [], []
    seed = np.zeros(6)
    n = 130
    for k in range(n):
        ang = 2 * np.pi * k / (n - 1)
        T = np.eye(4)
        T[:3, :3] = rb.rz(ang)[:3, :3]
        T[:3, 3] = [0.40 * np.cos(ang), 0.40 * np.sin(ang), 0.46 + 0.12 * np.sin(2 * ang)]
        sol = ik.solve(T, seed=seed)
        if sol["solver"] == "analytic":
            seed = sol["q"]
        T_now = rb.forward(seed)
        dp, _ = rb.pose_error(T, T_now)
        frames_q.append(seed.copy())
        frames_err.append(dp)
        targets.append(T[:3, 3])

    fig, ax = plt.subplots(figsize=(4.6, 4.0))
    floor_grid(ax)
    tg = np.array(targets)
    tu, tv = to2d(tg)
    ax.plot(tu, tv, ":", color=MUTED, lw=1, zorder=2)
    arm_line, = ax.plot([], [], "-", color=TEAL, lw=3.4, zorder=3, solid_capstyle="round")
    joints, = ax.plot([], [], "o", color=BG, ms=6, mec=TEAL, mew=1.6, zorder=4)
    dot, = ax.plot([], [], "o", color=AMBER, ms=6, zorder=5)
    title = ax.set_title("", fontsize=9)
    ax.set_aspect("equal")
    ax.set_xlim(-0.85, 0.85)
    ax.set_ylim(-0.45, 0.92)
    ax.set_xticks([])
    ax.set_yticks([])
    for side in ("top", "right", "bottom", "left"):
        ax.spines[side].set_visible(False)

    def update(i):
        q = frames_q[i]
        u, v = to2d(chain(q))
        arm_line.set_data(u, v)
        joints.set_data(u, v)
        du, dv = to2d(tg[i])
        dot.set_data(du, dv)
        title.set_text("frame %d/%d    tool error %.1e m" % (i + 1, len(frames_q), frames_err[i]))
        return [arm_line, joints, dot, title]

    anim = FuncAnimation(fig, update, frames=len(frames_q), interval=60, blit=False)
    out = os.path.join(RES, "arm_anim.gif")
    anim.save(out, writer=PillowWriter(fps=16))
    plt.close(fig)
    print("wrote", out, os.path.getsize(out), "bytes, worst frame error %.2e m" % max(frames_err))


def fig_time_scaling():
    """A joint move timed against the speed and acceleration limits on every joint."""
    q0 = np.array([0.0, 0.3, -0.4, 0.0, 0.5, 0.0])
    q1 = np.array([1.2, -0.5, 0.9, 0.6, -0.3, 1.1])
    r = timing.move(q0, q1, samples=301)
    t = np.array(r["t"])
    s = np.array(r["s"])
    q = np.array(r["q"])
    dq = np.diff(q, axis=0)
    dt = np.diff(t)
    speed = np.abs(dq) / dt[:, None]

    fig, axes = plt.subplots(1, 2, figsize=(9.6, 3.5))
    axes[0].plot(t, s, color=TEAL, lw=2.2)
    axes[0].set_xlabel("time (s)")
    axes[0].set_ylabel("path parameter s", color=TEAL)
    axes[0].tick_params(axis="y", colors=TEAL)
    ax2 = axes[0].twinx()
    ax2.plot(t[:-1], np.abs(np.diff(s) / dt), color=AMBER, lw=1.5)
    ax2.set_ylabel("ds/dt (1/s)", color=AMBER)
    ax2.tick_params(axis="y", colors=AMBER)
    axes[0].set_title("Trapezoid on the path, %.3f s, set by joint %d"
                      % (r["duration_s"], (r["binding_joint"] or 0) + 1))

    for i in range(6):
        axes[1].plot(t[:-1], speed[:, i], lw=1.6, label="joint %d" % (i + 1))
        axes[1].axhline(timing.VMAX[i], color="#6b7a89", lw=1.1, ls=(0, (4, 4)))
    axes[1].set_xlabel("time (s)")
    axes[1].set_ylabel("joint speed (rad/s)")
    axes[1].set_title("Every joint stays under its own limit (dotted)")
    axes[1].legend(fontsize=7, ncol=3, facecolor=BG, edgecolor=GRID, labelcolor=FG)
    fig.tight_layout()
    fig.savefig(os.path.join(RES, "time_scaling.png"), bbox_inches="tight")
    plt.close(fig)


def fig_dyn_move():
    """Peak torque on every joint along one fast move, against the joint limits."""
    path = os.path.join(RES, "dyn_move.json")
    if not os.path.exists(path):
        return
    with open(path) as fh:
        d = json.load(fh)
    ts = np.array([s["t"] for s in d["samples"]])
    tau = np.array([s["torque"] for s in d["samples"]])
    limits = np.array(d["limits"])
    fig, ax = plt.subplots(figsize=(7.6, 4.0))
    colours = [TEAL, AMBER, VIOLET]
    for i in range(3):
        ax.plot(ts, tau[:, i], color=colours[i], lw=2.0, label="joint %d" % (i + 1))
        ax.axhline(limits[i], color=colours[i], ls=":", lw=1.1)
        ax.axhline(-limits[i], color=colours[i], ls=":", lw=1.1)
    ax.axhline(0.0, color=GRID, lw=0.8)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("joint torque (N*m)")
    ax.set_title("torque along a %.2f s move: solid is asked, dotted is the limit"
                 % d["duration_s"])
    ax.legend(fontsize=8, ncol=3, facecolor=BG, edgecolor=GRID, labelcolor=FG, loc="lower right")
    ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(os.path.join(RES, "dyn_move.png"), bbox_inches="tight")
    plt.close(fig)


def fig_path():
    """A circle followed through the solver: the path, the arm on it, and what it costs."""
    pts = path.circle([0.28, 0.0, 0.40], 0.08, n=81)
    r = path.follow(pts, feed_mps=0.05)
    fig, axes = plt.subplots(1, 2, figsize=(9.8, 4.4),
                             gridspec_kw={"width_ratios": [1.05, 1.0]})
    ax = axes[0]
    floor_grid(ax, half=0.42, step=0.14)
    u, w = to2d(np.array(pts))
    ax.plot(u, w, color=VIOLET, lw=2.2, label="commanded path")
    for k, alpha in ((0, 0.35), (27, 0.6), (54, 0.9)):
        draw_arm(ax, np.array(r["q"][k]), colour=TEAL, alpha=alpha, lw=2.2)
    ax.scatter([u[0]], [w[0]], s=42, color=AMBER, zorder=5, label="start and end")
    x0, y0, dx, dy = ax.dataLim.bounds
    ax.set_xlim(x0 - 0.05 * dx, x0 + 1.05 * dx)
    ax.set_ylim(y0 - 0.05 * dy, y0 + 1.05 * dy)
    ax.set_xticks([]); ax.set_yticks([])
    for side in ("top", "right", "bottom", "left"):
        ax.spines[side].set_visible(False)
    ax.legend(fontsize=8, facecolor=BG, edgecolor=GRID, labelcolor=FG, loc="lower left")
    ax.set_title("a %.0f mm circle, followed at 50 mm/s" % (0.08 * 1000), fontsize=10, pad=6)

    ax = axes[1]
    speeds = np.array(r["max_joint_speed_rad_s"]) / np.array(timing.VMAX) * 100.0
    bars = ax.bar(np.arange(1, 7), speeds, color=[TEAL if v <= 100 else AMBER for v in speeds])
    top = max(115.0, speeds.max() * 1.25)
    ax.set_ylim(0, top)
    ax.axhline(100.0, color=ACCENT, ls="--", lw=1.2)
    ax.text(0.55, 100.0 + top * 0.02, "joint speed limit", color=ACCENT, fontsize=8, va="bottom")
    for i, v in enumerate(speeds):
        ax.text(i + 1, v + top * 0.02, "%.0f%%" % v, ha="center", fontsize=8, color=FG)
    ax.set_xticks(range(1, 7))
    ax.set_xlabel("joint")
    ax.set_ylabel("speed used, % of limit")
    ax.set_title("max path error %.0e m, branch held" % r["max_pos_err_m"], fontsize=10, pad=6)
    fig.tight_layout()
    fig.savefig(os.path.join(RES, "path_follow.png"), bbox_inches="tight")
    plt.close(fig)


def fig_path_sweep():
    """Where a 150 mm stroke can actually be made, and what the path layer costs."""
    from matplotlib.colors import ListedColormap
    rep = pathsweep.sweep(nx=49, nz=31)
    order = ["unreachable", "collision", "branch", "speed", "ok"]
    colour = {"unreachable": "#1b2430", "collision": ACCENT, "branch": AMBER,
              "speed": VIOLET, "ok": TEAL}
    code = {k: i for i, k in enumerate(order)}
    grid = np.array([[code[c] for c in row] for row in rep["grid"]])
    fig, axes = plt.subplots(1, 2, figsize=(10.2, 4.4),
                             gridspec_kw={"width_ratios": [1.15, 1.0]})

    ax = axes[0]
    xs, zs = np.array(rep["x"]), np.array(rep["z"])
    ax.pcolormesh(xs, zs + 0.5 * rep["stroke_m"], grid,
                  cmap=ListedColormap([colour[k] for k in order]), vmin=-0.5,
                  vmax=len(order) - 0.5, shading="nearest")
    ax.axhline(0.0, color=FG, lw=0.8, ls=":")
    ax.text(xs[0] + 0.02, 0.02, "pedestal top", color=FG, fontsize=7.5, alpha=0.75)
    ax.set_xlabel("x, m")
    ax.set_ylabel("start of the stroke, z, m")
    ax.set_title("can the tool lift %.0f mm from here?" % (1000 * rep["stroke_m"]),
                 fontsize=10, pad=6)
    handles = [plt.Rectangle((0, 0), 1, 1, color=colour[k]) for k in order if
               rep["counts"][k]]
    labels = ["%s (%d)" % (k, rep["counts"][k]) for k in order if rep["counts"][k]]
    ax.legend(handles, labels, fontsize=7.5, facecolor=BG, edgecolor=GRID, labelcolor=FG,
              loc="upper center", ncol=2, framealpha=0.9)

    ax = axes[1]
    # same grid as the map, so the 150 mm point on the curve is the map's own number
    lengths = [0.05, 0.15, 0.25, 0.35]
    whole, reach = [], []
    for L in lengths:
        r = pathsweep.sweep(nx=49, nz=31, stroke_m=L)
        whole.append(100.0 * r["fraction_ok"])
        reach.append(100.0 * (r["fraction_ok_of_reachable"] or 0.0))
    mm = [1000 * L for L in lengths]
    ax.plot(mm, whole, "o-", color=AMBER, lw=2.2, ms=6, label="of the whole slice")
    ax.plot(mm, reach, "o-", color=TEAL, lw=2.2, ms=6, label="of the reachable starts")
    for x, a, b in zip(mm, whole, reach):
        ax.text(x, a - 5.0, "%.0f%%" % a, ha="center", fontsize=8, color=AMBER)
        ax.text(x, b + 2.0, "%.0f%%" % b, ha="center", fontsize=8, color=TEAL)
    ax.set_ylim(0, 105)
    ax.set_xlabel("stroke length, mm")
    ax.set_ylabel("strokes that run to the end, %")
    ax.set_title("a longer move costs the workspace far more than it costs the path", fontsize=9.5, pad=6)
    ax.grid(True, color=GRID, lw=0.6)
    ax.set_xlim(0, 400)
    ax.legend(fontsize=8, facecolor=BG, edgecolor=GRID, labelcolor=FG, loc="center left")
    fig.tight_layout()
    fig.savefig(os.path.join(RES, "path_sweep.png"), bbox_inches="tight")
    plt.close(fig)
    print("path sweep:", rep["counts"], "ok of reachable",
          rep["fraction_ok_of_reachable"])
    for x, a, b in zip(mm, whole, reach):
        print("  %3.0f mm: %.1f%% of slice, %.1f%% of reachable starts" % (x, a, b))


def main():
    b = load()
    fig_poses()
    fig_reachability(b)
    fig_roundtrip(b)
    fig_singularity(b)
    fig_time_scaling()
    fig_dyn_move()
    fig_path()
    fig_path_sweep()
    fig_animation()
    print("figures rebuilt from", os.path.join(RES, "bench.json"))


if __name__ == "__main__":
    main()
