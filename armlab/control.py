"""Tracking the timed move: what a controller actually follows, against what the plan asks for.

`timing` says how long a move takes if every joint does exactly what it is told. Nothing here has
been told: the torque limits, the inertia and the gravity are all in `dynamics`, and a real drive
closes a loop around them. This module closes two, on the same trapezoidal move, and measures the
error at the tool rather than in joint space, because that is the number a cell cares about.

    tau = Kp e + Kd edot + G(q)                    PD with gravity feedforward
    tau = M(q)(qdd_ref + Kd edot + Kp e) + C qd + G(q)   computed torque, the same gains

The gains are inertia-scaled from a target bandwidth: Kp = M_ii w^2 and Kd = 2 zeta M_ii w, with M
taken at the reference midpoint of the move, so the two laws can be compared at the same bandwidth
without either of them being mistuned by hand. Both are clamped to the joint torque limits, so a run
that asks for more torque than the joint has says so instead of pretending.
"""
import math

import numpy as np

from . import dynamics, robot as rb, timing

#: the loop runs at this rate, Hz. The plan is sampled and the plant integrated at the same step.
LOOP_HZ = 500.0


def _gains(q_ref, bandwidth_hz, zeta, payload_kg):
    M = dynamics.inertia_matrix(q_ref, payload_kg=payload_kg)
    j = np.clip(np.diag(M), 1e-9, None)
    w = 2.0 * math.pi * bandwidth_hz
    return j * w * w, 2.0 * zeta * j * w


def track(q0, q1, bandwidth_hz=20.0, zeta=1.0, payload_kg=0.0, law="pd_gravity",
          samples=401, limits=None, hz=LOOP_HZ, time_scale=1.0, encoder_counts=None,
          derivative_filter_s=0.0, plant_payload_kg=None):
    """Follow the timed move with a closed loop and report the error at the tool.

    ``law`` is ``"pd_gravity"`` (PD plus the gravity term) or ``"computed_torque"`` (the full inverse
    dynamics along the reference). The reference is the trapezoidal plan from `timing.move`, sampled
    at the loop rate, and its derivatives are taken from the same analytic profile rather than by
    differentiating the samples, so the comparison is about the loop and not about numerics.

    ``plant_payload_kg`` is the payload the *plant* carries, which is not the one the controller
    believes it has: the model is wrong by that mass and the loop has to absorb the difference. It is
    the smallest honest form of the Limits' sentence that a loop closed against its own model is not a
    loop against a machine - the inertia, the Coriolis term and the gravity are all wrong by the same
    mass, in the direction a feedback loop cannot see until it has already moved. ``None`` is the
    plant the controller thinks it has, which is every other table in this module.

    ``derivative_filter_s`` puts a first-order filter on the measured velocity, which is what a real
    drive has between the encoder and the damping term. The encoder's velocity is a difference of two
    rounded counts divided by the loop period, so it is a staircase of large steps; the filter trades
    that step for a lag of ``tau``. Off at zero, and then the loop is the one every other table uses.
    """
    if law not in ("pd_gravity", "computed_torque"):
        raise ValueError("law must be 'pd_gravity' or 'computed_torque', got %r" % (law,))
    q0 = np.asarray(q0, dtype=float)
    q1 = np.asarray(q1, dtype=float)
    limits = dynamics.TORQUE_LIMITS if limits is None else np.asarray(limits, dtype=float)
    plan = timing.move(q0, q1, vmax=timing.VMAX / time_scale, amax=timing.AMAX / (time_scale ** 2),
                       samples=samples)
    dur = float(plan["duration_s"])
    dt = 1.0 / hz
    n = max(2, int(round(dur / dt)))
    # the plan's own profile, sampled at the loop rate
    prof = plan["v_peak_path"] if "v_peak_path" in plan else None
    if prof is None:
        raise ValueError("the plan carries no path profile")
    dq = q1 - q0
    with np.errstate(divide="ignore"):
        v_s = float(np.min(np.where(np.abs(dq) > 0, timing.VMAX / time_scale / np.abs(dq), np.inf)))
        a_s = float(np.min(np.where(np.abs(dq) > 0,
                                    timing.AMAX / time_scale ** 2 / np.abs(dq), np.inf)))
    tp = timing.trapezoid(1.0, v_s, a_s)
    Kp, Kd = _gains(0.5 * (q0 + q1), bandwidth_hz, zeta, payload_kg)
    # the computed-torque law multiplies the gains by M(q) itself, so it takes them unscaled
    w = 2.0 * math.pi * bandwidth_hz
    Kp_plain, Kd_plain = w * w, 2.0 * zeta * w
    q = q0.copy()
    qd = np.zeros(6)
    #: encoder resolution: the loop sees the joint rounded to a count, and differentiates that
    rad_per_count = (2.0 * math.pi / float(encoder_counts)) if encoder_counts else None
    q_meas = q.copy()
    qd_meas = np.zeros(6)
    qd_filt = np.zeros(6)
    alpha = (dt / (derivative_filter_s + dt)) if derivative_filter_s > 0.0 else 1.0
    peak_use = 0.0
    errs = []
    for k in range(n + 1):
        t = k * dt
        s = timing._s_of_t(t, tp, 1.0)
        sd = timing._sdot_of_t(t, tp)
        ta, tf = tp["t_acc"], tp["t_flat"]
        a_path = (tp["v_peak"] / ta) if (ta > 0 and t <= ta) else (
            -(tp["v_peak"] / ta) if (ta > 0 and t > ta + tf) else 0.0)
        q_ref = q0 + s * dq
        qd_ref = sd * dq
        qdd_ref = a_path * dq
        if rad_per_count is None:
            e = q_ref - q
            ed = qd_ref - qd
        else:
            # a drive with an encoder has no true velocity: it differentiates what it measures
            e = q_ref - q_meas
            ed = qd_ref - qd_filt
        G = dynamics.potential_gradient(q, payload_kg=payload_kg)
        M = dynamics.inertia_matrix(q, payload_kg=payload_kg)
        C = dynamics.coriolis(q, qd, payload_kg=payload_kg)
        if law == "pd_gravity":
            tau = Kp * e + Kd * ed + G
        else:
            tau = M @ (qdd_ref + Kd_plain * ed + Kp_plain * e) + C + G
        tau = np.clip(tau, -limits, limits)
        peak_use = max(peak_use, float(np.max(np.abs(tau) / limits)))
        errs.append(float(np.linalg.norm(rb.forward(q_ref)[:3, 3] - rb.forward(q)[:3, 3])))
        # plant: the same equations the inverse dynamics solves, at the same state - unless the
        # plant is carrying a payload the controller has not been told about, in which case its
        # inertia, its Coriolis term and its gravity are all that mass's
        if plant_payload_kg is None:
            qdd = np.linalg.solve(M, tau - C - G)
        else:
            M_p = dynamics.inertia_matrix(q, payload_kg=plant_payload_kg)
            C_p = dynamics.coriolis(q, qd, payload_kg=plant_payload_kg)
            G_p = dynamics.potential_gradient(q, payload_kg=plant_payload_kg)
            qdd = np.linalg.solve(M_p, tau - C_p - G_p)
        qd = qd + qdd * dt
        q = q + qd * dt
        if rad_per_count is not None:
            q_prev = q_meas
            q_meas = np.round(q / rad_per_count) * rad_per_count
            qd_meas = (q_meas - q_prev) / dt
            qd_filt = qd_filt + alpha * (qd_meas - qd_filt)
    errs = np.asarray(errs)
    return {"law": law, "bandwidth_hz": bandwidth_hz, "zeta": zeta, "payload_kg": payload_kg,
            "encoder_counts": encoder_counts,
            "duration_s": dur, "steps": int(n + 1), "loop_hz": hz,
            "peak_tool_error_mm": 1000.0 * float(np.max(errs)),
            "rms_tool_error_mm": 1000.0 * float(np.sqrt(np.mean(errs ** 2))),
            "final_tool_error_mm": 1000.0 * float(errs[-1]),
            "peak_torque_usage": peak_use,
            "errs_mm": [1000.0 * float(e) for e in errs]}


def gain_sweep(q0, q1, bandwidths=(10.0, 40.0), payload_kg=0.0, time_scale=None, **kw):
    """The same move at several bandwidths, both laws, so the price of the loop is a number.

    ``time_scale`` defaults to the pace the torque check says the move fits at, so the comparison is
    between controllers rather than between a controller and an impossible plan.
    """
    if time_scale is None:
        time_scale = dynamics.time_scale_for_torque(q0, q1, payload_kg=payload_kg, samples=51)["scale"]
        if time_scale is None:
            raise ValueError("this move does not fit the torque limits at any pace this sweeps")
    rows = []
    for bw in bandwidths:
        for law in ("pd_gravity", "computed_torque"):
            r = track(q0, q1, bandwidth_hz=bw, payload_kg=payload_kg, law=law,
                      time_scale=time_scale, **kw)
            rows.append(r)
    return {"payload_kg": float(payload_kg), "time_scale": float(time_scale), "rows": rows}


def gain_sweep_markdown(rep):
    import textwrap
    lines = ["| bandwidth | law | peak tool error | rms tool error | peak torque |",
             "| --- | --- | --- | --- | --- |"]
    for r in rep["rows"]:
        lines.append("| %.0f Hz | %s | %.2f mm | %.2f mm | %.0f%% |" % (
            r["bandwidth_hz"], "PD + gravity" if r["law"] == "pd_gravity" else "computed torque",
            r["peak_tool_error_mm"], r["rms_tool_error_mm"], 100.0 * r["peak_torque_usage"]))
    lines.append("")
    pd_rows = [r for r in rep["rows"] if r["law"] == "pd_gravity"]
    ct_rows = [r for r in rep["rows"] if r["law"] == "computed_torque"]
    lines.append(textwrap.fill(
        "The move is the one above, run at %.2f times the speed-limited time, which is the pace the "
        "torque check says fits. PD plus the gravity term leaves %.0f mm of tool error at %.0f Hz and "
        "%.0f mm at %.0f Hz: gravity is not the torque the move needs, it is the torque that keeps the "
        "arm up, and a law that only compensates that has nothing to say about accelerating the links. "
        "Computed torque, which cancels the inertia and the velocity term as well, tracks the same "
        "plan to %.2f mm and %.2f mm."
        % (rep["time_scale"], pd_rows[0]["peak_tool_error_mm"], pd_rows[0]["bandwidth_hz"],
           pd_rows[-1]["peak_tool_error_mm"], pd_rows[-1]["bandwidth_hz"],
           ct_rows[0]["peak_tool_error_mm"], ct_rows[-1]["peak_tool_error_mm"]), width=92))
    lines.append("")
    lines.append(textwrap.fill(
        "The computed-torque column is a floor, not an accuracy claim: the plant it is driving is the "
        "same model it inverts, so the only thing left is the loop's own discretisation. There is no "
        "friction in this model, no gearbox, no unmodelled flexibility and no sensor noise, and every "
        "one of those would land in that column first."
        , width=92))
    return "\n".join(lines)
