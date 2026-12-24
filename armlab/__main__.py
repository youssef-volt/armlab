"""Command line: solve a pose, check a joint vector, or re-run the measurements."""
import argparse
import json
import os
import sys
import textwrap

import numpy as np

from . import thermal
from . import (bench, collision, dynamics, ik, pathsweep, path as path_mod, robot as rb,
               timing, urdf as urdf_mod)


def _pose(x, y, z, yaw, pitch, roll):
    T = np.eye(4)
    T[:3, :3] = rb.rz(np.radians(yaw))[:3, :3] @ rb.ry(np.radians(pitch))[:3, :3] @ \
        rb.rz(np.radians(roll))[:3, :3]
    T[:3, 3] = [x, y, z]
    return T


def cmd_fk(args):
    q = np.array(args.q, dtype=float)
    T = rb.forward(q)
    print("tool position  x=%.6f  y=%.6f  z=%.6f" % tuple(T[:3, 3]))
    print("tool rotation")
    for row in T[:3, :3]:
        print("   " + "  ".join("%+.4f" % v for v in row))
    print("manipulability %.6f" % rb.manipulability(q))
    print("inside joint limits:", rb.in_limits(q))


def cmd_solve(args):
    T = _pose(args.x, args.y, args.z, args.yaw, args.pitch, args.roll)
    sols = ik.analytic(T)
    print("closed-form solutions: %d" % len(sols))
    for k, s in enumerate(sols):
        dp, dr = rb.pose_error(T, rb.forward(s))
        inside = rb.in_limits(s)
        print("  [%d] %s  %s   pos err %.2e m" % (
            k, "  ".join("%+7.3f" % v for v in s), "ok " if inside else "OUT", dp))
    r = ik.solve(T, seed=np.array(args.seed, dtype=float) if args.seed else None)
    print("\nchosen (%s): %s" % (r["solver"], "  ".join("%+7.3f" % v for v in r["q"])))
    print("position error %.2e m, orientation error %.2e deg" % (
        r["pos_err"], np.degrees(r["rot_err"])))
    if args.json:
        print(json.dumps({"q": r["q"].tolist(), "solver": r["solver"],
                          "pos_err": r["pos_err"], "rot_err": r["rot_err"],
                          "solutions": len(sols)}, indent=1))


def cmd_motor_shape(args):
    """What the shape of the motor's torque-speed curve is worth, at the same two endpoints."""
    from . import dynamics
    q0 = np.array(args.q0, dtype=float)
    q1 = np.array(args.q1, dtype=float)
    rows = dynamics.motor_shape_sweep(q0, q1, payload_kg=args.payload)
    if args.json:
        print(json.dumps({"rows": rows}, indent=1))
        return rows
    print(dynamics.motor_shape_markdown(rows))
    return rows


def cmd_timing(args):
    """How long a joint move takes once speed and acceleration are limited."""
    q0 = np.array(args.q0, dtype=float)
    q1 = np.array(args.q1, dtype=float)
    r = timing.move(q0, q1, vmax=args.vmax, amax=args.amax, samples=args.samples)
    if args.json:
        print(json.dumps(r, indent=1))
        return r
    print("move        %s -> %s" % ("  ".join("%+.3f" % v for v in q0), "  ".join("%+.3f" % v for v in q1)))
    print("duration    %.3f s%s" % (r["duration_s"],
                                    " (triangular: too short to reach the speed limit)" if r["triangular"] else ""))
    if r["binding_joint"] is not None:
        print("set by      joint %d, the tightest of the six" % (r["binding_joint"] + 1))
    print("")
    print("joint   peak speed   limit   headroom")
    vmax = np.array(args.vmax, dtype=float) if args.vmax else timing.VMAX
    for i, (peak, lim) in enumerate(zip(r["peak_speed"], vmax)):
        print("  %d     %8.3f   %6.3f   %7.1f%%" % (i + 1, peak, lim,
                                                    100.0 * (1.0 - peak / lim) if lim else 0.0))
    print("")
    print("All limits respected: %s. This is the timing half only: `armlab dyn --move` runs the "
          "same move through the inverse dynamics to say whether the motors can make it."
          % r["within_limits"])
    if args.torque:
        from . import dynamics
        motor = None
        if args.motor_curve:
            motor = {"stall": dynamics.TORQUE_LIMITS,
                     "no_load": np.array(args.vmax, dtype=float) if args.vmax else timing.VMAX}
        friction = None
        if args.friction > 0.0 or args.friction_viscous > 0.0:
            friction = {"coulomb_frac": args.friction,
                        "viscous_frac_per_rad_s": args.friction_viscous}
        ts = dynamics.time_scale_for_torque(q0, q1, payload_kg=args.payload, motor=motor,
                                            friction=friction)
        # the plain answer is printed as usual and the friction comparison is added below it, so
        # the two numbers sit side by side instead of one silently replacing the other
        plain = (dynamics.time_scale_for_torque(q0, q1, payload_kg=args.payload, motor=motor)
                 if friction is not None else ts)
        print("")
        if motor is None:
            print("torque      at this pace the move needs %.0f%% of joint %d's limit%s."
                  % (100.0 * plain["usage_at_speed_limited_time"], plain["worst_joint"],
                     "" if args.payload else " (no payload)"))
        if plain["fits"] and plain["scale"] is not None and abs(plain["scale"] - 1.0) < 1e-9:
            print("            it fits: the speed limits decide this move, not the motors.")
        elif plain["scale"] is None:
            print("            slowing down does not fix it: at %g times the time it still needs "
                  "%.0f%% of joint %d's limit, because that torque is gravity holding the pose."
                  % (12.0, 100.0 * plain["usage"], plain["worst_joint"]))
        elif motor is None:
            print("            it fits at %.2f times the time: %.3f s, with joint %d at its "
                  "limit." % (plain["scale"], plain["duration_s"], plain["worst_joint"]))
        if motor is not None:
            flat = dynamics.time_scale_for_torque(q0, q1, payload_kg=args.payload)
            print("            with the torque falling as the joint speeds up (stall = the limit, "
                  "no-load = the speed limit) the same move needs %.2f times the time: %.3f s, "
                  "against %.2f times and %.3f s on a flat limit."
                  % (ts["scale"], ts["duration_s"], flat["scale"], flat["duration_s"]))
        if friction is not None:
            if ts["scale"] is None:
                print("            with friction worth %.0f%% of each limit (and %.2f%% per rad/s) "
                      "it does not fit even at %g times the time."
                      % (100.0 * args.friction, 100.0 * args.friction_viscous, 12.0))
            else:
                print("            with friction worth %.0f%% of each limit (and %.2f%% per rad/s) "
                      "the same move needs %.2f times the time: %.3f s, against %.2f and %.3f s "
                      "without it. The joint spends that torque, so it is added to what the motor "
                      "has to deliver."
                      % (100.0 * args.friction, 100.0 * args.friction_viscous, ts["scale"],
                         ts["duration_s"], plain["scale"], plain["duration_s"]))
    return r


def cmd_cable(args):
    """What a cable with a service loop at each joint costs the range."""
    from . import cable as cb
    if getattr(args, "shared", False):
        rep = cb.shared_sweep(slacks=tuple(args.slacks))
        print(cb.shared_markdown(rep))
        return rep
    rep = cb.slack_sweep(slacks=tuple(args.slacks))
    print(cb.slack_markdown(rep))
    return rep


def cmd_thermal(args):
    """What the flat joint limit does not say: how often the move can be repeated."""
    q = args.move if args.move else [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.6, -0.5, 0.7, 0.4, -0.3, 0.5]
    q0, q1 = q[:6], q[6:]
    text = " ".join("%g" % v for v in q)
    if args.park:
        rep = thermal.park_search(payload_kg=args.payload if args.payload is not None else 1.0,
                                  friction_frac=args.friction if args.friction > 0.0 else 0.0)
        if args.task:
            # the criterion the park table leaves out: a cheap park still has to be left. Several
            # --task points are a cell's task set, and then the numbers are the mean and the worst of
            # them rather than one pick's.
            tasks = [list(t) for t in args.task]
            rows = [{"task_xyz": t,
                     "best": thermal.park_travel(rep["best"]["pose"], t),
                     "zero": thermal.park_travel([0.0] * 6, t)} for t in tasks]
            rep["travel"] = rows[0] if len(rows) == 1 else {
                "task_xyz": None, "tasks": rows,
                "mean_best_rad": sum(r["best"].get("travel_rad", 0.0) for r in rows
                                     if r["best"]["reachable"]) / max(1, sum(1 for r in rows if r["best"]["reachable"])),
                "mean_zero_rad": sum(r["zero"].get("travel_rad", 0.0) for r in rows
                                     if r["zero"]["reachable"]) / max(1, sum(1 for r in rows if r["zero"]["reachable"])),
                "worst_best_rad": max((r["best"].get("travel_rad", 0.0) for r in rows
                                       if r["best"]["reachable"]), default=None),
                "n_reachable": sum(1 for r in rows if r["best"]["reachable"]),
                "n": len(rows)}
        if args.json:
            print(json.dumps(rep, indent=1))
            return rep
        print(thermal.park_markdown(rep))
        if rep.get("travel"):
            t = rep["travel"]
            print("")
            print(thermal.park_tasks_markdown(t) if "tasks" in t else thermal.park_travel_markdown(t))
        return rep
    if args.duty_floor:
        rows = thermal.duty_floor_rows(q0, q1,
                                       payloads=tuple(args.duty_payloads) if args.duty_payloads
                                       else (0.0, 0.5, 1.0, 1.5, 2.0),
                                       samples=args.samples)
        if args.json:
            print(json.dumps(rows, indent=1))
            return rows
        print(thermal.duty_floor_markdown(rows))
        return rows
    if args.hold_table:
        hold = args.hold_pose if args.hold_pose is not None else [0.0] * 6
        rep = thermal.hold_table(q0, q1, hold,
                                 holds=tuple(args.holds) if args.holds else thermal.HOLDS,
                                 payload_kg=args.payload if args.payload is not None else 1.0,
                                 samples=args.samples, tau_thermal_s=args.tau_thermal,
                                 rated_rise_k=args.rated_rise)
        if args.json:
            print(json.dumps(rep, indent=1))
            return rep
        print(thermal.hold_table_markdown(
            rep, text, "the zero pose" if args.hold_pose is None
            else " ".join("%g" % v for v in hold)))
        return rep
    if args.payload is not None:
        rep = thermal.move_thermal(q0, q1, samples=args.samples, payload_kg=args.payload,
                                   tau_thermal_s=args.tau_thermal, rated_rise_k=args.rated_rise)
        if args.json:
            print(json.dumps({k: v for k, v in rep.items() if k != "samples"}, indent=1))
            return rep
        print(thermal.to_markdown(rep, text))
        return rep
    payloads = args.payloads if args.payloads is not None else thermal.PAYLOADS
    rep = thermal.payload_table(q0, q1, payloads=payloads, samples=args.samples,
                                tau_thermal_s=args.tau_thermal, rated_rise_k=args.rated_rise)
    if args.json:
        print(json.dumps(rep, indent=1))
        return rep
    print(thermal.payload_table_markdown(rep, text))
    return rep


def cmd_track(args):
    """Follow the timed move with a closed loop and report the error at the tool."""
    from . import control
    q0 = np.array(args.move[:6], dtype=float)
    q1 = np.array(args.move[6:], dtype=float)
    rep = control.gain_sweep(q0, q1, bandwidths=tuple(args.bandwidths), payload_kg=args.payload,
                             time_scale=args.time_scale)
    if args.json:
        print(json.dumps(rep, indent=1))
        return rep
    print(control.gain_sweep_markdown(rep))
    return rep


def cmd_gearbox(args):
    """What a gearbox between the motor and the joint costs the same move."""
    q0 = np.array(args.move[:6], dtype=float)
    q1 = np.array(args.move[6:], dtype=float)
    eff = dynamics.gearbox_effect(q0, q1, payload_kg=args.payload,
                                  rotor_inertia_kgm2=args.rotor_inertia,
                                  ratios=tuple(args.ratios), efficiency=args.efficiency,
                                  samples=args.samples)
    if args.write:
        with open(args.write, "w") as fh:
            json.dump(eff, fh, indent=1)
    if args.json:
        print(json.dumps(eff, indent=1))
        return eff
    print(dynamics.gearbox_markdown(eff))
    return eff


def cmd_dyn(args):
    """Torque along a move: inertia and velocity, not just gravity."""
    if args.move:
        q0 = np.array(args.move[:6], dtype=float)
        q1 = np.array(args.move[6:], dtype=float)
        motor = None
        if args.motor_curve:
            motor = {"stall": dynamics.TORQUE_LIMITS, "no_load": timing.VMAX}
        friction = None
        if args.friction > 0.0 or args.friction_viscous > 0.0:
            friction = {"coulomb_frac": args.friction,
                        "viscous_frac_per_rad_s": args.friction_viscous}
        r = dynamics.torque_along_move(q0, q1, samples=args.samples, payload_kg=args.payload,
                                       motor=motor, friction=friction)
        if args.json:
            print(json.dumps(r, indent=1))
            return r
        print("Move from %s to %s" % ("  ".join("%+.2f" % v for v in q0),
                                      "  ".join("%+.2f" % v for v in q1)))
        print("Duration %.3f s on the trapezoidal profile, %d samples." % (r["duration_s"], args.samples))
        print("")
        print("joint   peak torque   limit   usage")
        for i, (t, lim, u) in enumerate(zip(r["peak_torque"], r["limits"],
                                            np.abs(r["peak_torque"]) / np.array(r["limits"]))):
            print("  %d     %9.3f   %6.3f   %6.1f%%" % (i + 1, t, lim, 100 * u))
        print("")
        print("Worst joint %d at %.0f%% of its limit. The move fits the torque limits: %s."
              % (r["worst_joint"] + 1, 100 * r["peak_usage"], "yes" if r["can_move"] else "no"))
        if motor is not None:
            flat = dynamics.torque_along_move(q0, q1, samples=args.samples, payload_kg=args.payload)
            print("With the torque falling as the joint speeds up, the worst point is joint %d at "
                  "%.2f rad/s: the move asks for %.0fx the torque the motor has there, against "
                  "%.0f%% of a flat limit."
                  % (r["worst_joint"] + 1, r["worst_joint_speed_rad_s"], r["peak_usage"],
                     100 * flat["peak_usage"]))
        if friction is not None:
            plain = dynamics.torque_along_move(q0, q1, samples=args.samples,
                                               payload_kg=args.payload, motor=motor)
            print("With friction worth %.0f%% of each limit (and %.2f%% per rad/s) the worst joint "
                  "is %d at %.0f%% of what the motor has there, against %.0f%% without it."
                  % (100.0 * args.friction, 100.0 * args.friction_viscous, r["worst_joint"] + 1,
                     100 * r["peak_usage"], 100 * plain["peak_usage"]))
        print("Masses, inertias and torque limits are assumed, not measured. %s, no gearbox, no "
              "controller%s."
              % ("Friction is an assumption too" if friction is not None else "No friction",
                 "" if motor is None else
                 "; the motor curve is assumed too: stall = the limit, no-load = the speed limit"))
        return r
    q = np.array(args.q or [0.0] * 6, dtype=float)
    qd = np.array(args.qd or [0.0] * 6, dtype=float)
    qdd = np.array(args.qdd or [0.0] * 6, dtype=float)
    tau = dynamics.inverse_dynamics(q, qd, qdd, payload_kg=args.payload)
    out = {"q": q.tolist(), "qd": qd.tolist(), "qdd": qdd.tolist(), "torque": tau.tolist(),
           "limits": dynamics.TORQUE_LIMITS.tolist()}
    if args.json:
        print(json.dumps(out, indent=1))
        return out
    print("Pose: %s" % "  ".join("%+.2f" % v for v in q))
    print("")
    print("joint   torque (N*m)   limit   usage")
    for i, (t, lim) in enumerate(zip(tau, dynamics.TORQUE_LIMITS)):
        print("  %d     %+9.3f   %6.3f   %6.1f%%" % (i + 1, t, lim, 100 * abs(t) / lim))
    print("")
    print("M(q) qdd + C(q, qd) qd + dP/dq, with masses and inertias assumed, not measured.")
    return out


def cmd_torque(args):
    """Gravity torque against the joint torque limits, or how the payload ceiling looks."""
    if args.payload_sweep:
        rows = dynamics.payload_sweep()
        print("| tool payload | poses the joints can hold | worst joint usage |")
        print("| --- | --- | --- |")
        for r in rows:
            print("| %.1f kg | %.1f%% of %d | %.0f%% |" % (
                r["payload_kg"], 100 * r["rate"], r["poses"], 100 * r["worst_usage"]))
        print("")
        print("Masses and torque limits are assumed, not measured. Holding still only: for a "
              "moving check use `armlab dyn --move`.")
        return rows
    q = np.array(args.q, dtype=float)
    r = dynamics.hold_check(q, payload_kg=args.payload)
    if args.json:
        print(json.dumps(r, indent=1))
        return r
    print(dynamics.to_markdown(q, r))
    if args.payload:
        print("with %.1f kg on the tool." % args.payload)
    return r


def cmd_path(args):
    """Follow a Cartesian line or circle: path error, branch continuity, joint speed."""
    edges = None
    if args.waypoints:
        wp = [args.waypoints[i:i + 3] for i in range(0, len(args.waypoints), 3)]
        if len(args.waypoints) % 3 or len(wp) < 2:
            raise SystemExit("--waypoints wants at least two x y z triples")
        pts, edges = path_mod.polyline(wp, per_segment=args.points)
        kind = "Waypoints (%d segments)" % len(edges)
    elif args.line:
        pts = path_mod.line(args.line[:3], args.line[3:], n=args.points)
        kind = "Line"
    elif args.circle:
        pts = path_mod.circle(args.circle[:3], args.circle[3], n=args.points, plane=args.plane)
        kind = "Circle"
    else:
        raise SystemExit("give --line x0 y0 z0 x1 y1 z1, --circle cx cy cz r, or --waypoints")
    seed = np.array(args.seed, dtype=float) if args.seed else None
    orient = "down" if args.down else None
    table = (args.table_half, args.table_top) if args.table_half else None
    r = path_mod.follow(pts, seed=seed, feed_mps=args.feed, margin=args.margin,
                        orientation=orient, refine_m=(1.0 if args.refine else None),
                        table=table)
    if args.json:
        print(json.dumps(r, indent=1))
        return r
    print(path_mod.to_markdown(kind, r))
    if args.refine:
        print("")
        print("Refined: %d samples added, so every interval left is shorter than the clearance at "
              "its own ends (%d intervals still longer than %.0f mm)."
              % (r["samples_added"], len(r["unrefined_intervals"]), 1000 * r["min_step_m"]))
    if edges:
        print("")
        print(path_mod.segments_markdown(path_mod.by_segment(r, edges)))
    print("")
    print("Closed-form IK at every point, each solved on the branch nearest the previous one. "
          "No dynamics: the speed column is the feed rate divided into joint motion, not a torque.")
    return r


def cmd_sweep(args):
    """Sweep a short stroke over a slice: how much of it can the tool move in."""
    if args.feed_sweep:
        rep = pathsweep.feed_sweep(nx=args.nx, nz=args.nz, stroke_m=args.stroke,
                                   margin=args.margin, points=args.points)
        if args.json:
            print(json.dumps(rep, indent=1))
        else:
            print(pathsweep.feed_sweep_markdown(rep))
        return rep
    table = (args.table_half, args.table_top) if args.table_half else None
    r = pathsweep.sweep(nx=args.nx, nz=args.nz, stroke_m=args.stroke, margin=args.margin,
                        feed_mps=args.feed, points=args.points, table=table)
    if args.json:
        print(json.dumps(r, indent=1))
        return r
    print(pathsweep.to_markdown(r))
    print("")
    print("Each stroke is solved point by point on the branch nearest the previous point, so a "
          "stroke that jumps branch is reported as a branch failure rather than quietly taking the "
          "other solution. Unreachable poses are answered by the closed form alone: the numeric "
          "fallback cannot reach a pose that is outside the workspace, and it costs two orders of "
          "magnitude more.")
    return r


def cmd_smooth(args):
    """The same move as a trapezoid and as jerk-limited S-curves."""
    q0 = np.array(args.q[:6], dtype=float)
    q1 = np.array(args.q[6:], dtype=float)
    rep = timing.smoothing(q0, q1, jerks=tuple(args.jerks))
    if args.json:
        print(json.dumps(rep, indent=1))
        return rep
    print(textwrap.fill(
        "The same joint-space move, timed as a trapezoid and as jerk-limited S-curves. Speed and "
        "acceleration limits are the package defaults; the jerk limit is per joint, in rad/s3.",
        width=92))
    print()
    print(timing.smoothing_markdown(rep))
    return rep


def cmd_collide(args):
    """Clearances for one pose, or how much of the reachable set survives collision checking."""
    if args.box_usage:
        table = (args.table_half, args.table_top) if args.table_half else None
        rep = collision.box_usage(poses=args.poses, steps=args.box_steps, margin=args.margin,
                                  radii=collision.RADII * args.radius_scale, table=table)
        if args.json:
            print(json.dumps(rep, indent=1))
            return rep
        print(collision.box_usage_markdown(rep))
        return rep
    if args.thickness_sweep:
        rep = collision.table_thickness_effect(n=args.poses, margin=args.margin,
                                               top_z=args.table_top,
                                               thickness=args.table_thickness)
        if args.json:
            print(json.dumps(rep, indent=1))
            return rep
        print(collision.table_thickness_markdown(rep))
        return rep
    table = (args.table_half, args.table_top) if args.table_half else None
    if args.sweep:
        r = collision.sweep(n=args.poses, radii=collision.RADII * args.radius_scale,
                            margin=args.margin, table=table)
        if args.json:
            print(json.dumps(r, indent=1))
            return r
        print("| what | value |")
        print("| --- | --- |")
        print("| poses checked | %d |" % r["poses"])
        print("| collision free | %d (%.1f%%) |" % (r["free"], 100 * r["rate"]))
        print("| margin required | %.0f mm |" % (1000 * r["margin_m"]))
        print("| tightest pose | %+.1f mm on %s |" % (1000 * r["tightest_m"], r["tightest_pair"]))
        print("")
        print("Capsule radii scaled by %.2f. Random poses inside the joint limits, not the reachable"
              " slice, so this is an upper bound on what survives." % args.radius_scale)
        if table is not None:
            print("The table is a slab of half extent %.2f m whose top is at %.2f m, so the arm is "
                  "bolted through it; the clearance to it is sampled along each capsule, which makes "
                  "it an upper bound too." % (table[0], table[1]))
        else:
            print("No table: the world is the floor at %.2f m and the arm itself, nothing else."
                  % collision.FLOOR_Z)
        return r
    q = np.array(args.q or [0.0] * 6, dtype=float)
    if args.json:
        print(json.dumps({"q": q.tolist(), "clearance": collision.clearances(q)}, indent=1))
        return
    print(collision.to_markdown(q))
    print("")
    print("Capsule radii are assumed (%.0f-%.0f mm) and the arm is taken to sit %.0f mm above the"
          " table." % (1000 * collision.RADII.min(), 1000 * collision.RADII.max(),
                       1000 * collision.PEDESTAL_M))


def cmd_encoder(args):
    """The tool error a joint encoder's count size costs."""
    if args.path:
        rows = bench.encoder_on_path(counts=tuple(args.counts))
        if args.json:
            print(json.dumps(rows, indent=2))
            return rows
        print("Tool error along the circle path, after rounding every waypoint's joint vector to the "
              "nearest encoder count:")
        print()
        print("| encoder counts per rev | joint step | median | p90 | worst |")
        print("| --- | --- | --- | --- | --- |")
        for r in rows:
            print("| %d | %.3f deg | %.3f mm | %.3f mm | %.3f mm |"
                  % (r["counts"], r["step_deg"], r["median_mm"], r["p90_mm"], r["max_mm"]))
        return rows
    rows = bench.encoder(counts=tuple(args.counts), n=args.poses)
    if args.json:
        print(json.dumps(rows, indent=2))
        return rows
    print("Tool position error from rounding every joint to the nearest encoder count, "
          "%d random in-limit configurations:" % args.poses)
    print()
    print("| encoder counts per rev | joint step | median | p90 | worst |")
    print("| --- | --- | --- | --- | --- |")
    for r in rows:
        print("| %d | %.3f deg | %.3f mm | %.3f mm | %.3f mm |"
              % (r["counts"], r["step_deg"], r["median_mm"], r["p90_mm"], r["max_mm"]))
    return rows

def cmd_calibrate(args):
    """What measuring a few poses buys back from a wrong joint zero."""
    if args.pose:
        return cmd_calibrate_pose(args)
    rows = bench.calibrate_offsets(angles_deg=tuple(args.deg), pose_counts=tuple(args.poses),
                                   n=args.test_poses, iterations=args.iterations,
                                   noise_mm=args.noise_mm, noise_deg=args.noise_deg)
    if args.json:
        print(json.dumps(rows, indent=2))
        return rows
    print("Tool error before and after solving for the joint zero offsets from a few measured poses, "
          "on %d random in-limit configurations:" % args.test_poses)
    print()
    print("| zero offset | poses | iterations | median before | median after | worst after | rotation after |")
    print("| --- | --- | --- | --- | --- | --- | --- |")
    for r in rows:
        print("| %.2f deg | %d | %d | %.3f mm | %.3f mm | %.3f mm | %.3f deg |"
              % (r["offset_deg"], r["poses"], r.get("iterations", 0), r["median_before_mm"],
                 r["median_after_mm"], r["max_after_mm"], r["median_rot_after_deg"]))
    print()
    noise = ""
    if args.noise_mm or args.noise_deg:
        noise = (" The measurement carries %.2f mm and %.2f deg of noise, drawn once per pose and "
                 "reused by every pass, so what is left is the noise the fit could not average away."
                 % (args.noise_mm, args.noise_deg))
    else:
        noise = (" There is no noise on the measurement, so this is the arithmetic floor of the "
                 "method, not what a real tracker would leave: --noise-mm and --noise-deg put the "
                 "tracker's own error on the poses.")
    print("The fit solves the linearised relation dp = J doff about the measured poses; --iterations "
          "re-linearises at the current estimate (Gauss-Newton) and is what makes a large offset "
          "converge instead of leaving a residual. The offset is the same magnitude on all six joints."
          + noise +
          " The rotation column is what a position-only calibration cannot fix: the wrist-roll offset "
          "turns the tool without moving its origin.")
    return rows


def cmd_calibrate_pose(args):
    """The same measured poses fitted twice: as points, then as full 6-D poses."""
    rows = bench.calibrate_compare(angles_deg=tuple(args.deg), pose_counts=tuple(args.poses),
                                   n=args.test_poses)
    if args.json:
        print(json.dumps(rows, indent=2))
        return rows
    print(textwrap.fill(
        "The same measured poses fitted twice on %d random in-limit configurations: once with the "
        "tool origin only, once with the origin and the tool orientation." % args.test_poses,
        width=92))
    print()
    print("What the tool does after the correction, over the test poses:")
    print()
    print("| offset | poses | position after | rotation after, point | rotation after, pose |")
    print("| --- | --- | --- | --- | --- |")
    for r in rows:
        print("| %.2f deg | %d | %.3f mm | %.4f deg | %.4f deg |"
              % (r["offset_deg"], r["poses"], r["median_after_mm_pose"],
                 r["rot_after_deg_point"], r["rot_after_deg_pose"]))
    print()
    print("And what the fit itself got wrong, against the offset that was actually applied:")
    print()
    print("| offset | poses | worst offset left, point | worst offset left, pose |")
    print("| --- | --- | --- | --- |")
    for r in rows:
        print("| %.2f deg | %d | %.4f deg | %.4f deg |"
              % (r["offset_deg"], r["poses"], r["worst_offset_deg_point"],
                 r["worst_offset_deg_pose"]))
    print()
    print(textwrap.fill(
        "The position column barely moves - it is already at a micron from three points - and the "
        "rotation column collapses: the wrist-roll zero is invisible to a point and obvious to a "
        "pose. The second table says the same thing from the other side, as the fit's own error "
        "against the offset that was actually applied: a position-only calibration leaves a tenth "
        "of a degree of offset in the model however many points it is given, and three 6-D poses "
        "leave four thousandths of one.", width=92))
    return rows


def cmd_offsets(args):
    """What a wrong joint zero costs at the tool: a bias, not noise."""
    try:
        rows = bench.zero_offset(angles_deg=tuple(args.deg), n=args.poses, joint=args.joint)
    except ValueError as exc:
        raise SystemExit(str(exc)) from None
    if args.json:
        print(json.dumps(rows, indent=2))
        return rows
    if args.joint is None:
        print("Tool position error from a joint zero that is wrong by the same amount on every joint, "
              "%d random in-limit configurations:" % args.poses)
        print()
        print("| joint zero offset | median | p90 | worst |")
        print("| --- | --- | --- | --- |")
        for r in rows:
            print("| %.2f deg | %.3f mm | %.3f mm | %.3f mm |"
                  % (r["offset_deg"], r["median_mm"], r["p90_mm"], r["max_mm"]))
    else:
        print("Fixed offset on joint %d only, %d in-limit configurations:" % (args.joint, args.poses))
        print()
        print("| offset | median position | worst position | median rotation | worst rotation |")
        print("| --- | --- | --- | --- | --- |")
        for r in rows:
            print("| %.2f deg | %.3f mm | %.3f mm | %.3f deg | %.3f deg |"
                  % (r["offset_deg"], r["median_mm"], r["max_mm"], r["median_deg"], r["max_deg"]))
    print()
    print("This is a bias: repeating the same pose does not average it away.")
    return rows


def cmd_refine(args):
    """Does the path check's refine rule find the tight spot a dense sample finds?"""
    rows = bench.refine_check(n_paths=args.paths, samples=args.samples)
    summ = bench.refine_summary(rows)
    if args.json:
        print(json.dumps({"summary": summ, "rows": rows}, indent=1))
        return rows
    print("| path | points after refining | refined minimum clearance | dense minimum clearance |"
          " refined minus dense |")
    print("| ---: | ---: | ---: | ---: | ---: |")
    for r in rows:
        print("| %d | %d | %.4f m | %.4f m | %+.5f m |" % (
            r["path"], r["refined_points"], r["refined_min_m"], r["dense_min_m"],
            r["overstated_m"]))
    print("")
    print(textwrap.fill(
        "%d random straight paths, each checked twice: once from %d waypoints with the refine rule on,"
        " once sampled %d times. The refined check overstated the minimum clearance on %d of them by"
        " more than %.1f mm, and its worst overstatement over all paths was %.2f mm. On clearances of"
        " 40 to 100 mm that is well under a percent, so the heuristic is a bound in practice - but it"
        " is still a heuristic: a path designed to a millimetre of clearance is relying on it."
        % (summ["paths"], 6, summ["dense_points"], summ["missed"], 1000.0 * summ["tolerance_m"],
           1000.0 * summ["worst_overstated_m"]), width=92))
    return rows


def cmd_bench(args):
    b = bench.run(full=not args.quick)
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    markdown = bench.to_markdown(b)      # built while the wall-clock numbers are still in b
    if not args.quick:
        with open(os.path.join(root, "results", "bench.json"), "w") as fh:
            json.dump(bench._strip_wall_clock(b), fh, indent=1)
        with open(os.path.join(root, "results", "bench.md"), "w") as fh:
            fh.write(markdown)
    print(markdown)


def cmd_reach(args):
    if args.pitches:
        rep = bench.orientation_effect(nx=args.n, nz=max(11, args.n // 2),
                                       pitches=tuple(args.pitches), margin=args.margin)
        print(bench.orientation_markdown(rep))
        return rep
    r = bench.reachability(nx=args.n, nz=max(11, args.n // 2), margin=args.margin)
    print("reachable fraction of the %.2f x %.2f m slice: %.1f%%" % (
        max(r["x"]) - min(r["x"]), max(r["z"]) - min(r["z"]), 100 * r["fraction"]))
    print("of those reachable cells, %.1f%% are blocked by the floor or by the arm itself "
          "(floor at z = %.2f m, margin %.0f mm): %d of %d cells" % (
              100 * (r["fraction_of_reachable_blocked"] or 0.0), r["floor_z"],
              1000 * r["margin_m"], r["blocked_cells"], r["reachable_cells"]))


def cmd_urdf(args):
    """Print the arm as a URDF, or write it to a file."""
    friction = None
    if args.friction > 0.0 or args.friction_viscous > 0.0:
        friction = {"coulomb_frac": args.friction,
                    "viscous_frac_per_rad_s": args.friction_viscous}
    text = urdf_mod.to_urdf(friction=friction)
    if args.out:
        with open(args.out, "w") as fh:
            fh.write(text)
        if args.check_q:
            q = np.array(args.check_q, dtype=float)
            d = np.abs(urdf_mod.chain(text, q) - rb.forward(q)).max()
            print("wrote %s, %d bytes; URDF chain vs forward kinematics: %.2e"
                  % (args.out, len(text), d))
        else:
            print("wrote %s, %d bytes" % (args.out, len(text)))
        return text
    sys.stdout.write(text)
    return text


def main(argv=None):
    p = argparse.ArgumentParser(prog="armlab", description="6R arm kinematics, measured.")
    sub = p.add_subparsers(dest="cmd", required=True)

    f = sub.add_parser("fk", help="forward kinematics for a joint vector")
    f.add_argument("q", type=float, nargs=6, metavar="q")
    f.set_defaults(func=cmd_fk)

    s = sub.add_parser("solve", help="inverse kinematics for a tool pose")
    s.add_argument("x", type=float)
    s.add_argument("y", type=float)
    s.add_argument("z", type=float)
    s.add_argument("--yaw", type=float, default=0.0, help="degrees, about z")
    s.add_argument("--pitch", type=float, default=0.0, help="degrees, about y")
    s.add_argument("--roll", type=float, default=0.0, help="degrees, about x")
    s.add_argument("--seed", type=float, nargs=6, metavar="q", help="preferred branch")
    s.add_argument("--json", action="store_true")
    s.set_defaults(func=cmd_solve)

    sm = sub.add_parser("smooth", help="the same move as a trapezoid and as jerk-limited S-curves")
    sm.add_argument("q", type=float, nargs=12, help="q0 (six angles) then q1 (six angles), rad")
    sm.add_argument("--jerks", type=float, nargs="+", default=[40.0, 80.0, 160.0, 320.0],
                    help="jerk limits to compare, rad/s3")
    sm.add_argument("--json", action="store_true")
    sm.set_defaults(func=cmd_smooth)

    ms = sub.add_parser("motor-shape",
                        help="what the shape of the motor curve is worth at the same stall and no-load")
    ms.add_argument("--q0", type=float, nargs=6, default=[0.0, -0.6, 1.2, 0.0, 0.6, 0.0])
    ms.add_argument("--q1", type=float, nargs=6, default=[0.6, 0.3, 0.6, 0.6, -0.3, 1.0])
    ms.add_argument("--payload", type=float, default=0.0)
    ms.add_argument("--json", action="store_true")
    ms.set_defaults(func=cmd_motor_shape)
    t = sub.add_parser("timing", help="time a joint move against speed and acceleration limits")
    t.add_argument("q0", type=float, nargs=6, metavar="q0")
    t.add_argument("q1", type=float, nargs=6, metavar="q1")
    t.add_argument("--vmax", type=float, nargs=6, help="per-joint speed limit, rad/s")
    t.add_argument("--amax", type=float, nargs=6, help="per-joint acceleration limit, rad/s^2")
    t.add_argument("--samples", type=int, default=101)
    t.add_argument("--payload", type=float, default=0.0, help="kg on the tool, for --torque")
    t.add_argument("--torque", action="store_true",
                   help="also check the move against the torque limits, and report the time "
                        "scale at which it would fit them")
    t.add_argument("--motor-curve", action="store_true",
                   help="with --torque, let the available torque fall with joint speed (stall "
                        "torque = the joint limit, no-load speed = the speed limit) instead of "
                        "assuming a flat limit at every speed")
    t.add_argument("--friction", type=float, default=0.0,
                   help="Coulomb friction as a fraction of each joint's torque limit (assumed); "
                        "the joint spends it, so the motor has to supply it too")
    t.add_argument("--friction-viscous", type=float, default=0.0,
                   help="viscous friction as a fraction of each joint's limit per rad/s (assumed)")
    t.add_argument("--json", action="store_true")
    t.set_defaults(func=cmd_timing)

    tq = sub.add_parser("torque", help="gravity torque against the joint torque limits")
    tq.add_argument("q", type=float, nargs="*", metavar="q")
    tq.add_argument("--payload", type=float, default=0.0, help="kg on the tool")
    tq.add_argument("--payload-sweep", action="store_true")
    tq.add_argument("--json", action="store_true")
    tq.set_defaults(func=cmd_torque)

    d = sub.add_parser("dyn", help="torque along a motion: inertia, velocity term, gravity")
    d.add_argument("--q", type=float, nargs=6)
    d.add_argument("--qd", type=float, nargs=6)
    d.add_argument("--qdd", type=float, nargs=6)
    d.add_argument("--move", type=float, nargs=12, metavar="Q",
                   help="twelve numbers: start pose then end pose, checked along the move")
    d.add_argument("--samples", type=int, default=101)
    d.add_argument("--payload", type=float, default=0.0)
    d.add_argument("--motor-curve", action="store_true",
                   help="with --move, measure the torque against what a motor can deliver at that "
                        "joint speed (stall = the limit, no-load = the speed limit)")
    d.add_argument("--friction", type=float, default=0.0,
                   help="Coulomb friction as a fraction of each joint's torque limit (assumed)")
    d.add_argument("--friction-viscous", type=float, default=0.0,
                   help="viscous friction as a fraction of each joint's limit per rad/s (assumed)")
    d.add_argument("--json", action="store_true")
    d.set_defaults(func=cmd_dyn)
    th = sub.add_parser("thermal", help="how often a move can be repeated before the winding is "
                                        "the limit, not the torque")
    th.add_argument("--move", type=float, nargs=12, metavar="Q",
                    help="twelve numbers: start pose then end pose")
    th.add_argument("--payloads", type=float, nargs="+", default=None,
                    help="payloads to report, kg")
    th.add_argument("--payload", type=float, default=None,
                    help="one payload instead of the sweep: report the duty table for it")
    th.add_argument("--task", type=float, nargs=3, default=None, metavar="X", action="append",
                    help="with --park: also report the joint travel from the best park pose, and from "
                         "the zero pose, to a task pose with the tool pointing down at X Y Z. Repeat it "
                         "for a cell's whole task set, which is the case the single pose cannot answer")
    th.add_argument("--friction", type=float, default=0.0,
                    help="Coulomb friction in the joints as a fraction of each joint's limit "
                         "(assumed), for --park: while the arm is still every joint's friction is "
                         "engaged and carries its share of the gravity torque")
    th.add_argument("--park", action="store_true",
                    help="where to leave the arm standing, if the winding's heat is what you save")
    th.add_argument("--duty-floor", action="store_true",
                    help="whether slowing the move can buy a duty cycle at all, and where the floor is")
    th.add_argument("--duty-payloads", type=float, nargs="+", default=None,
                    help="payloads to sweep for --duty-floor, kg")
    th.add_argument("--hold-table", action="store_true",
                    help="the same move with a dwell between repetitions, which is the hot part")
    th.add_argument("--hold-pose", type=float, nargs=6, default=None,
                    help="the pose held between moves (default the zero pose)")
    th.add_argument("--holds", type=float, nargs="+", default=None,
                    help="dwell times to report, s")
    th.add_argument("--samples", type=int, default=101)
    th.add_argument("--tau-thermal", type=float, default=thermal.TAU_THERMAL_S,
                    help="winding time constant, s (assumed)")
    th.add_argument("--rated-rise", type=float, default=thermal.RATED_RISE_K,
                    help="temperature rise at the joint's own limit, K (assumed)")
    th.add_argument("--json", action="store_true")
    th.set_defaults(func=cmd_thermal)

    tr = sub.add_parser("track", help="follow the timed move with a closed loop: tool error")
    tr.add_argument("--move", type=float, nargs=12, metavar="Q",
                    default=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.6, -0.5, 0.7, 0.4, -0.3, 0.5],
                    help="twelve numbers: start pose then end pose (defaults to the README's move)")
    tr.add_argument("--payload", type=float, default=1.2)
    tr.add_argument("--bandwidths", type=float, nargs="+", default=[10.0, 40.0])
    tr.add_argument("--time-scale", type=float, default=None,
                    help="multiple of the speed-limited time to follow (default: the pace the torque "
                         "check says fits)")
    tr.add_argument("--json", action="store_true")
    tr.set_defaults(func=cmd_track)

    gb = sub.add_parser("gearbox", help="what a gearbox between the motor and the joint costs")
    gb.add_argument("--move", type=float, nargs=12, metavar="Q",
                    default=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.6, -0.5, 0.7, 0.4, -0.3, 0.5],
                    help="twelve numbers: start pose then end pose (defaults to the README's move)")
    gb.add_argument("--payload", type=float, default=1.2)
    gb.add_argument("--rotor-inertia", type=float, default=dynamics.ROTOR_INERTIA_KGM2,
                    help="rotor inertia behind each joint, kg m^2 (assumed)")
    gb.add_argument("--ratios", type=float, nargs="+", default=[10.0, 50.0, 100.0],
                    help="gear ratios to compare")
    gb.add_argument("--efficiency", type=float, default=dynamics.GEARBOX_EFFICIENCY,
                    help="mesh efficiency, 0 to 1 (assumed)")
    gb.add_argument("--samples", type=int, default=41)
    gb.add_argument("--write", metavar="PATH",
                    help="save the numbers the table is built from, e.g. results/gearbox.json")
    gb.add_argument("--json", action="store_true")
    gb.set_defaults(func=cmd_gearbox)
    pa = sub.add_parser("path", help="follow a Cartesian line or circle through the solver")
    pa.add_argument("--line", type=float, nargs=6, metavar="XYZ")
    pa.add_argument("--circle", type=float, nargs=4, metavar="XYZR")
    pa.add_argument("--waypoints", type=float, nargs="+", metavar="XYZ",
                    help="x y z triples: straight segments through them, one corner each")
    pa.add_argument("--plane", default="xy", choices=["xy", "xz", "yz"])
    pa.add_argument("--feed", type=float, default=0.1, help="tool feed rate, m/s")
    pa.add_argument("--margin", type=float, default=0.0, help="required clearance along the path, m")
    pa.add_argument("--table-half", type=float, default=0.0,
                    help="half extent of a table slab centred on the base, m; 0 means no table")
    pa.add_argument("--table-top", type=float, default=-0.05,
                    help="height of the table's top surface, m, below the base joint")
    pa.add_argument("--down", action="store_true",
                    help="hold the tool pointing straight down, the orientation the reach map uses, "
                         "instead of inheriting the seed's")
    pa.add_argument("--points", type=int, default=101)
    pa.add_argument("--refine", action="store_true",
                    help="split the path until every interval is shorter than its own clearance, "
                         "so a collision cannot hide between two samples")
    pa.add_argument("--seed", type=float, nargs=6)
    pa.add_argument("--json", action="store_true")
    pa.set_defaults(func=cmd_path)
    sw = sub.add_parser("sweep", help="sweep a short stroke over a slice and count what survives")
    sw.add_argument("--nx", type=int, default=49, help="grid points across x")
    sw.add_argument("--nz", type=int, default=31, help="grid points up z")
    sw.add_argument("--stroke", type=float, default=0.15, help="stroke length, m")
    sw.add_argument("--margin", type=float, default=0.01, help="required clearance, m")
    sw.add_argument("--feed", type=float, default=0.1, help="tool feed rate, m/s")
    sw.add_argument("--feed-sweep", action="store_true",
                    help="sweep the feed rate instead of one feed: what the slice costs in speed")
    sw.add_argument("--points", type=int, default=21, help="samples along each stroke")
    sw.add_argument("--table-half", type=float, default=0.0,
                    help="half extent of a table slab centred on the base, m; 0 means no table")
    sw.add_argument("--table-top", type=float, default=-0.05,
                    help="height of the table's top surface, m, below the base joint")
    sw.add_argument("--json", action="store_true")
    sw.set_defaults(func=cmd_sweep)
    co = sub.add_parser("collide", help="capsule clearances: self-collision and the floor")
    co.add_argument("--q", type=float, nargs=6)
    co.add_argument("--sweep", action="store_true", help="check random poses instead of one")
    co.add_argument("--poses", type=int, default=2000)
    co.add_argument("--margin", type=float, default=0.05)
    co.add_argument("--radius-scale", type=float, default=1.0)
    co.add_argument("--table-half", type=float, default=0.0,
                    help="half extent of a table slab centred on the base, m; 0 means no table")
    co.add_argument("--table-top", type=float, default=-0.05,
                    help="height of the table's top surface, m, below the base joint")
    co.add_argument("--table-thickness", type=float, default=0.02,
                    help="thickness of the table under its top surface, m (0 = a solid block, "
                         "which is the half-space every earlier number used)")
    co.add_argument("--box-usage", action="store_true",
                    help="how much of each joint's own range is usable, with the other five at a "
                         "pose the arm can be in")
    co.add_argument("--box-steps", type=int, default=21,
                    help="samples along each joint's range for --box-usage")
    co.add_argument("--thickness-sweep", action="store_true",
                    help="compare a solid table against a slab with a thickness, over bench sizes")
    co.add_argument("--json", action="store_true")
    co.set_defaults(func=cmd_collide)
    u = sub.add_parser("urdf", help="the arm as a URDF, for another tool to load")
    u.add_argument("--out", help="write to this path instead of stdout")
    u.add_argument("--check-q", type=float, nargs=6,
                   help="with --out, also print how far the URDF chain is from forward kinematics")
    u.add_argument("--friction", type=float, default=0.0,
                   help="write each joint's Coulomb friction into the file, as a fraction of its "
                        "torque limit (assumed); URDF takes it as <dynamics friction=>")
    u.add_argument("--friction-viscous", type=float, default=0.0,
                   help="write each joint's viscous friction as a fraction of its limit per rad/s "
                        "(assumed); URDF takes it as <dynamics damping=>")
    u.set_defaults(func=cmd_urdf)

    b = sub.add_parser("bench", help="re-run the measurements and write results/")
    b.add_argument("--quick", action="store_true")
    b.set_defaults(func=cmd_bench)

    rf = sub.add_parser("refine", help="whether the path check's refine rule finds what a dense sample finds")
    rf.add_argument("--paths", type=int, default=12)
    rf.add_argument("--samples", type=int, default=1200)
    rf.add_argument("--json", action="store_true")
    rf.set_defaults(func=cmd_refine)

    zo = sub.add_parser("offsets", help="what a wrong joint zero costs at the tool")
    zo.add_argument("--deg", type=float, nargs="+", default=[0.05, 0.1, 0.2])
    zo.add_argument("--poses", type=int, default=200)
    zo.add_argument("--joint", type=int, choices=range(1, 7), help="perturb only this joint")
    zo.add_argument("--json", action="store_true")
    zo.set_defaults(func=cmd_offsets)

    ca = sub.add_parser("calibrate", help="what a few measured poses buy back from a wrong zero")
    ca.add_argument("--deg", type=float, nargs="+", default=[0.05, 0.1, 0.2])
    ca.add_argument("--poses", type=int, nargs="+", default=[3, 6, 12, 24],
                    help="how many calibration poses to solve from")
    ca.add_argument("--test-poses", type=int, default=200)
    ca.add_argument("--pose", action="store_true",
                    help="fit the same poses as full 6-D measurements, not points")
    ca.add_argument("--noise-mm", type=float, default=0.0,
                    help="tracker noise on the calibration poses, mm rms")
    ca.add_argument("--noise-deg", type=float, default=0.0,
                    help="tracker orientation noise on the calibration poses, degrees rms")
    ca.add_argument("--iterations", type=int, default=0,
                    help="re-linearise the fit this many times (Gauss-Newton); 0 is the linearised "
                         "solve the tables were built on")
    ca.add_argument("--json", action="store_true")
    ca.set_defaults(func=cmd_calibrate)

    en = sub.add_parser("encoder", help="what joint encoder resolution costs at the tool")
    en.add_argument("--counts", type=int, nargs="+", default=[1024, 4096, 16384],
                    help="encoder counts per revolution")
    en.add_argument("--poses", type=int, default=200)
    en.add_argument("--json", action="store_true")
    en.add_argument("--path", action="store_true",
                    help="price the encoder along the circle path instead of at random poses")
    en.set_defaults(func=cmd_encoder)

    r = sub.add_parser("reach", help="how much of a vertical slice is reachable and collision free")
    r.add_argument("--n", type=int, default=41)
    r.add_argument("--margin", type=float, default=0.0, help="required clearance, m")
    r.add_argument("--pitches", type=float, nargs="+",
                   help="tool pitches about the world y axis to compare, degrees; 0 is straight down")
    r.set_defaults(func=cmd_reach)

    cb_ = sub.add_parser("cable", help="what a cable with a service loop at each joint costs the range")
    cb_.add_argument("--shared", action="store_true",
                     help="one loop shared by two joints, which couples them")
    cb_.add_argument("--slacks", type=float, nargs="+", default=[0.05, 0.10, 0.20, 0.50])
    cb_.set_defaults(func=cmd_cable)

    args = p.parse_args(argv)
    if args.cmd == "torque" and not args.payload_sweep and len(args.q) != 6:
        p.error("torque needs six joint angles, or --payload-sweep")
    args.func(args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
