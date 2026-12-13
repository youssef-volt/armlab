"""Check that the browser solver and the Python solver return the same joint vectors.

The demo would be a decoration if its numbers came from somewhere else, so this runs
demo/engine.js under node on a set of poses, and compares each answer against the Python
closed form: same branch, same pose error, both inside the joint limits.
"""
import json
import os
import subprocess
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from armlab import ik, robot as rb

RUNNER = r"""
const eng = require(process.argv[2]);
const cases = JSON.parse(require('fs').readFileSync(process.argv[3], 'utf8'));
const out = cases.map((c) => {
  const T = { R: c.R, t: c.t };
  const r = eng.solve(T, c.seed);
  const err = r.q ? eng.poseError(T, eng.forward(r.q).T) : null;
  return { q: r.q, n: r.all.length, inside: r.inside, pos: err ? err.pos : null,
           rot: err ? err.rot : null };
});
process.stdout.write(JSON.stringify(out));
"""


def make_cases(n=40, seed=0):
    rng = np.random.default_rng(seed)
    cases = []
    for _ in range(n):
        q = rb.random_config(rng, margin=0.05)
        T = rb.forward(q)
        cases.append({"R": T[:3, :3].tolist(), "t": T[:3, 3].tolist(),
                      "seed": [0.0] * 6, "q_true": q.tolist()})
    # a target that no joint-limited branch can reach, to compare the refusal too
    T = np.eye(4)
    T[:3, 3] = [0.95, 0.0, 0.10]
    cases.append({"R": T[:3, :3].tolist(), "t": T[:3, 3].tolist(), "seed": [0.0] * 6,
                  "q_true": None})
    return cases


def main():
    node = None
    for candidate in ("node", "nodejs"):
        from shutil import which
        node = which(candidate)
        if node:
            break
    if node is None:
        print("node not found: cannot run the parity check")
        return 1
    cases = make_cases()
    tmp = os.path.join(ROOT, "results", "_parity_cases.json")
    with open(tmp, "w") as fh:
        json.dump(cases, fh)
    runner = os.path.join(ROOT, "results", "_parity_runner.js")
    with open(runner, "w") as fh:
        fh.write(RUNNER)
    proc = subprocess.run([node, runner, os.path.join(ROOT, "demo", "engine.js"), tmp],
                          capture_output=True, text=True)
    if proc.returncode != 0:
        print(proc.stderr)
        return 1
    js = json.loads(proc.stdout)

    worst_q, worst_pos, worst_rot = 0.0, 0.0, 0.0
    mismatches = []
    for case, got in zip(cases, js):
        T = np.eye(4)
        T[:3, :3] = np.array(case["R"])
        T[:3, 3] = np.array(case["t"])
        py_all = ik.analytic(T)
        py = ik.solve(T, seed=np.zeros(6))
        py_inside = [s for s in py_all if rb.in_limits(s)]
        js_inside = [np.array(q) for q in got["inside"]]
        if (got["q"] is None) != (py["solver"] != "analytic"):
            mismatches.append((case["t"], "refusal disagrees"))
            continue
        if len(js_inside) != len(py_inside):
            mismatches.append((case["t"], "solution count %d vs %d" % (len(js_inside), len(py_inside))))
            continue
        # every solution on one side has a twin on the other
        for a in py_inside:
            worst_q = max(worst_q, min(float(np.abs(ik.wrap(a - b)).max()) for b in js_inside))
        for b in js_inside:
            worst_q = max(worst_q, min(float(np.abs(ik.wrap(b - a)).max()) for a in py_inside))
            dp, dr = rb.pose_error(T, rb.forward(b))
            worst_pos = max(worst_pos, dp)
            worst_rot = max(worst_rot, dr)
            assert rb.in_limits(b), b
    os.remove(tmp)
    os.remove(runner)

    print("cases: %d" % len(cases))
    print("worst joint difference  %.2e rad" % worst_q)
    print("worst position error    %.2e m" % worst_pos)
    print("worst orientation error %.2e deg" % np.degrees(worst_rot))
    print("refusal mismatches: %d" % len(mismatches))
    ok = worst_q < 1e-9 and worst_pos < 1e-9 and not mismatches
    print("parity:", "ok" if ok else "FAILED")
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
