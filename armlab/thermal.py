"""What a joint limit does not say: how often the move can be repeated.

Every torque number in this repository is checked against a flat joint limit, and a flat limit is
read as if it were there forever. A winding is not a torque source: copper loss heats it, the heat
leaves through a thermal resistance, and what a drive can do continuously is set by the temperature
it settles at, not by the torque it can reach for a second. This is the one limit the rest of the
package leaves out.

Both constants are assumed and both are stated, because the point of the module is the shape of the
answer rather than its absolute temperature: the joint torque limit is read as the **continuous**
rating, so holding it forever is exactly what reaches ``RATED_RISE_K``, and the winding's time
constant is ``TAU_THERMAL_S``. Copper loss goes as torque squared, so the first-order model is

    d(theta)/dt = (u^2 * RATED_RISE_K - theta) / TAU_THERMAL_S

with ``u`` the torque as a fraction of the joint's own limit. Two consequences fall out of that
equation and both are checked in the tests: the temperature a repeated move settles at depends on
the *mean square* of the torque and not on its peak, so the continuous rating is an RMS criterion;
and the peak of a move can be far above the limit while the RMS is not, which is the whole reason a
drive can do a short move it could not hold.
"""
import textwrap

import numpy as np

from . import dynamics

#: the winding's temperature rise at the joint's own torque limit, K. Assumed: the limit is read as
#: the continuous rating, so holding the limit forever is what reaches this rise.
RATED_RISE_K = 100.0

#: thermal time constant of a small joint's winding, s. Assumed, and it is the number that decides
#: how much a burst buys: a move shorter than this is nearly adiabatic.
TAU_THERMAL_S = 60.0

#: rise at which the winding is at its insulation class limit and the drive has to back off, K
MAX_RISE_K = 130.0

#: duty cycles to report, as the fraction of wall-clock time the move runs
DUTIES = (1.0, 0.5, 0.25)


def _u2_profile(taus, limits):
    """Torque squared as a fraction of the limit, per sample, per joint."""
    a = np.asarray(taus, dtype=float) / np.asarray(limits, dtype=float)
    return a ** 2


def move_thermal(q0, q1, samples=101, payload_kg=0.0, limits=None, duties=DUTIES,
                 tau_thermal_s=TAU_THERMAL_S, rated_rise_k=RATED_RISE_K,
                 max_rise_k=MAX_RISE_K, dt=0.02, horizons=10.0):
    """A repeated move: peak and RMS usage, the duty cycle it may run at, and where it settles.

    ``horizons`` is how many thermal time constants to integrate for, so the last number in each
    row is a settled temperature and not a transient.
    """
    rep = dynamics.torque_along_move(q0, q1, samples=samples, payload_kg=payload_kg, limits=limits)
    limits = np.asarray(rep["limits"], dtype=float)
    ts = np.array([s["t"] for s in rep["samples"]], dtype=float)
    taus = np.array([s["torque"] for s in rep["samples"]], dtype=float)
    u2 = _u2_profile(taus, limits)
    t_move = float(rep["duration_s"])
    peak_usage = np.max(np.abs(taus), axis=0) / limits
    rms_usage = np.sqrt(np.mean(u2, axis=0))
    # the duty cycle whose mean-square torque is exactly the continuous rating
    worst_rms = float(np.max(rms_usage))
    duty_allowed = 1.0 / (worst_rms ** 2) if worst_rms > 0 else float("inf")
    rows = []
    for duty in duties:
        period = t_move / duty if duty > 0 else float("inf")
        n = int(horizons * tau_thermal_s / dt)
        t = np.arange(n) * dt
        phase = np.mod(t, period) if np.isfinite(period) else np.full(n, np.inf)
        # inside the move the torque is the move's; outside it the joint is holding, which this
        # model charges nothing for, so the dwell is free - the assumption is named in the README
        drive = np.where(phase <= t_move, np.interp(phase, ts, np.ones_like(ts)), 0.0)
        u2_t = np.empty((n, u2.shape[1]))
        for j in range(u2.shape[1]):
            u2_t[:, j] = np.interp(phase, ts, u2[:, j], right=0.0) * drive
        theta = np.zeros(u2.shape[1])
        crossed = np.full(u2.shape[1], np.inf)
        for i in range(n):
            theta = theta + dt * (u2_t[i] * rated_rise_k - theta) / tau_thermal_s
            if np.isfinite(period):
                for j in np.where((crossed == np.inf) & (theta > max_rise_k))[0]:
                    crossed[j] = t[i]
        rows.append({"duty": duty, "period_s": period,
                     "settled_rise_k": theta.tolist(),
                     "crossed_at_s": [None if not np.isfinite(c) else float(c) for c in crossed],
                     "repeats_to_limit": [None if not np.isfinite(c) else float(c / period)
                                          if np.isfinite(period) else None for c in crossed]})
    return {"duration_s": t_move, "limits": limits.tolist(),
            "peak_usage": peak_usage.tolist(), "rms_usage": rms_usage.tolist(),
            "duty_allowed": float(duty_allowed), "worst_joint": int(np.argmax(rms_usage)),
            "rows": rows, "tau_thermal_s": tau_thermal_s, "rated_rise_k": rated_rise_k,
            "max_rise_k": max_rise_k, "samples": rep["samples"]}


#: payloads to report, kg. The question is what the arm can hold *repeatedly*, which is not the
#: same as what it can hold once.
PAYLOADS = (0.0, 0.5, 1.0, 1.5, 2.0, 3.0)


def payload_table(q0, q1, payloads=PAYLOADS, samples=101, limits=None, duties=DUTIES,
                  tau_thermal_s=TAU_THERMAL_S, rated_rise_k=RATED_RISE_K, **kw):
    """The same move at a range of payloads: what the flat limit refuses and what heat refuses.

    Two verdicts per row, and they are not the same question. The flat limit asks whether the peak
    torque anywhere in the move fits; the thermal model asks whether the *mean square* of it fits
    the duty cycle the move is repeated at. For a trapezoidal move the peak is only about 1.2 times
    the RMS, so the flat limit is the stricter of the two - which means a move it calls impossible
    can still be repeated forever, and that is worth knowing before a payload is refused.
    """
    rows = []
    duration = 0.0
    for payload in payloads:
        rep = move_thermal(q0, q1, samples=samples, payload_kg=payload, limits=limits,
                           duties=duties, tau_thermal_s=tau_thermal_s,
                           rated_rise_k=rated_rise_k, **kw)
        duration = rep["duration_s"]
        peak = float(np.max(rep["peak_usage"]))
        rms = float(np.max(rep["rms_usage"]))
        rows.append({"payload_kg": payload, "peak_usage": peak, "rms_usage": rms,
                     "peak_fits": peak <= 1.0, "duty_allowed": rep["duty_allowed"],
                     "worst_joint": rep["worst_joint"] + 1,
                     "settled_rise_k": rep["rows"][0]["settled_rise_k"],
                     "rows": rep["rows"]})
    return {"rows": rows, "duties": list(duties), "duration_s": duration,
            "tau_thermal_s": tau_thermal_s, "rated_rise_k": rated_rise_k}


def payload_table_markdown(rep, move_text=None):
    head = textwrap.fill(
        "The move %s, %.3f s of motion, repeated until its winding settles. Peak is the largest "
        "torque anywhere in the move as a fraction of its joint's limit; RMS is what the temperature "
        "settles from, and the duty cycle allowed is 1 over the RMS fraction squared. The last "
        "column is the rise the move would settle at if it were run back to back, which is the case "
        "the duty column exists to rule out."
        % (move_text or "", rep["duration_s"]), width=100)
    lines = [head, "",
             "| payload | peak | RMS | flat limit | duty allowed | continuous settle |",
             "| --- | --- | --- | --- | --- | --- |"]
    for r in rep["rows"]:
        verdict = "fits" if r["peak_fits"] else "refused"
        duty = ("continuous" if r["duty_allowed"] >= 1.0
                else "%.0f%%" % (100.0 * r["duty_allowed"]))
        settled = max(r["settled_rise_k"])
        lines.append("| %.1f kg | %.0f%% | %.0f%% | %s | %s | %.0f K |"
                     % (r["payload_kg"], 100.0 * r["peak_usage"], 100.0 * r["rms_usage"],
                        verdict, duty, settled))
    return "\n".join(lines)


def to_markdown(rep, move_text=None):
    """The table the README quotes: per joint the peak and RMS usage, then where the move settles."""
    lines = [textwrap.fill(
        "Move %s, %.3f s of motion, winding rated to %.0f K rise at the joint's own torque limit and "
        "a %.0f s time constant, both assumed."
        % (move_text or "", rep["duration_s"], rep["rated_rise_k"], rep["tau_thermal_s"]),
        width=100), "",
             "| joint | peak usage | RMS usage | duty cycle allowed |",
             "| --- | --- | --- | --- |"]
    for j in range(len(rep["peak_usage"])):
        lines.append("| %d | %.0f%% | %.0f%% | %s |"
                     % (j + 1, 100.0 * rep["peak_usage"][j], 100.0 * rep["rms_usage"][j],
                        ("%.0f%%" % (100.0 * rep["duty_allowed"]))
                        if rep["duty_allowed"] < 1.0 else "continuous"))
    lines += ["", "| duty | period | " + " | ".join("joint %d settles" % (j + 1)
                                                    for j in range(len(rep["peak_usage"])))
              + " |", "| --- | --- | " + " | ".join("---" for _ in rep["peak_usage"]) + " |"]
    for r in rep["rows"]:
        duty = "continuous" if r["duty"] >= 1.0 else "%.0f%%" % (100.0 * r["duty"])
        period = "%.2f s" % r["period_s"] if np.isfinite(r["period_s"]) else "-"
        cells = []
        for j, th in enumerate(r["settled_rise_k"]):
            cross = r["crossed_at_s"][j]
            mark = "" if cross is None else " (past the class limit after %.1f s)" % cross
            cells.append("%.0f K%s" % (th, mark))
        lines.append("| %s | %s | %s |" % (duty, period, " | ".join(cells)))
    return "\n".join(lines)
