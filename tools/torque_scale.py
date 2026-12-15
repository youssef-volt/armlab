"""The payload table in the README, from the computation that produces it.

Run from the repository root: python3 tools/torque_scale.py

The table is hand-written in the README; this writes the same runs to results/torque_scale.json and
tests/test_armlab.py reads the table back out and compares it cell by cell, so a drifted number fails
instead of ageing quietly.
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from armlab import dynamics

#: the move every row is about: the same one the timing section times at 0.767 s
MOVE = ([0.0, 0.3, -0.4, 0.0, 0.5, 0.0], [1.2, -0.5, 0.9, 0.6, -0.3, 1.1])
PAYLOADS = (0.0, 1.0, 1.1, 1.2, 1.3, 1.4)


def sweep():
    q0, q1 = (np.array(v, dtype=float) for v in MOVE)
    rows = []
    for payload in PAYLOADS:
        r = dynamics.time_scale_for_torque(q0, q1, payload_kg=payload)
        rows.append({
            "payload_kg": payload,
            "usage_at_timed": r["usage_at_speed_limited_time"],
            "worst_joint": r["worst_joint"],
            "fits_as_timed": bool(r["fits"] and r["scale"] is not None and abs(r["scale"] - 1.0) < 1e-9),
            "scale": r["scale"],
            "duration_s": r["duration_s"],
            "usage": r["usage"],
            "fits": bool(r["fits"]),
        })
    return {"move": {"q0": MOVE[0], "q1": MOVE[1]}, "rows": rows}


def main():
    rep = sweep()
    os.makedirs("results", exist_ok=True)
    with open(os.path.join("results", "torque_scale.json"), "w") as fh:
        json.dump(rep, fh, indent=1)
    print("%-9s %14s %s" % ("payload", "torque @ 0.767 s", "what it takes"))
    for r in rep["rows"]:
        if r["fits_as_timed"]:
            takes = "fits as timed"
        elif r["scale"] is None:
            takes = "does not fit at any speed"
        else:
            takes = "%.2fx the time, %.2f s" % (r["scale"], r["duration_s"])
        print("%7.1f kg %13.0f%% %s" % (r["payload_kg"], 100 * r["usage_at_timed"], takes))
    print("")
    print("wrote results/torque_scale.json (%d payloads)" % len(rep["rows"]))


if __name__ == "__main__":
    main()
