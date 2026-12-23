"""Generate demo/index.html: a page that runs the real solver in the browser.

The kinematics come from demo/engine.js, inlined here so the page is one self-contained file
with no network calls. The numbers in the cards come from results/bench.json.
"""
import json
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "demo", "index.html")

PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>armlab</title>
<style>
 :root { color-scheme: dark; }
 * { box-sizing: border-box; }
 body { background:#0e1116; color:#e6edf3; margin:0; padding:26px;
        font:15px/1.55 -apple-system,Segoe UI,Roboto,Helvetica,Arial,sans-serif; }
 .wrap { max-width:1080px; margin:0 auto; }
 h1 { font-size:22px; margin:0 0 2px; }
 p.sub { color:#9aa7b4; margin:0 0 20px; }
 h2 { font-size:13px; text-transform:uppercase; letter-spacing:.07em; color:#9aa7b4;
      margin:28px 0 10px; }
 .grid { display:grid; grid-template-columns:repeat(4,1fr); gap:10px; }
 .card { background:#161b22; border:1px solid #232a33; border-radius:8px; padding:11px 13px; }
 .card .k { color:#9aa7b4; font-size:11px; text-transform:uppercase; letter-spacing:.05em; }
 .card .v { font-size:22px; font-variant-numeric:tabular-nums; }
 .panel { display:grid; grid-template-columns:310px 1fr; gap:16px; align-items:start; }
 .controls { background:#161b22; border:1px solid #232a33; border-radius:8px; padding:13px 14px; }
 label { display:block; font-size:12px; color:#9aa7b4; margin:9px 0 3px; }
 input[type=range] { width:100%; }
 .row { display:flex; justify-content:space-between; font-variant-numeric:tabular-nums;
        font-size:12px; color:#9aa7b4; }
 canvas { width:100%; height:430px; display:block; background:#11161d;
          border:1px solid #232a33; border-radius:8px; cursor:crosshair; }
 table { width:100%; border-collapse:collapse; font-variant-numeric:tabular-nums; }
 th, td { text-align:left; padding:5px 7px; border-bottom:1px solid #232a33; font-size:13px; }
 th { color:#9aa7b4; font-weight:600; }
 .ok { color:#63e6be; } .bad { color:#ff8787; }
 .note { color:#9aa7b4; font-size:12.5px; }
 .badge { display:inline-block; padding:2px 8px; border-radius:999px; font-size:12px; }
 .solved { background:#12331f; color:#7ee2a8; } .nope { background:#3a1414; color:#ffb3b3; }
 .mono { font-family:ui-monospace,SFMono-Regular,Menlo,monospace; }
</style></head>
<body><div class="wrap">
<h1>armlab</h1>
<p class="sub">A six-axis arm with a spherical wrist. Drag the target: the closed-form inverse
kinematics solves it in the page, the forward kinematics checks the answer, and the numbers
under the arm are that check, not a claim.</p>

<div class="grid">
  <div class="card"><div class="k">poses solved in the benchmark</div><div class="v">__N__</div></div>
  <div class="card"><div class="k">median position error</div><div class="v">__POS__</div></div>
  <div class="card"><div class="k">worst orientation error</div><div class="v">__ROT__</div></div>
  <div class="card"><div class="k">closed form against the numeric solve</div><div class="v">__SPEEDUP__</div></div>
</div>
<p class="note">All four are reproducible: the first three to the last digit, and the fourth as a
band because a wall-clock ratio moves with the machine and with what else is running. The exact
milliseconds stay in the benchmark's own output and are not committed, so nothing on this page is a
number the generator cannot produce again.</p>

<h2>Drag the target</h2>
<div class="panel">
  <div class="controls">
    <label for="tx">target x (m)</label><input id="tx" type="range" min="-0.75" max="0.75" step="0.005" value="0.30">
    <div class="row"><span>-0.75</span><span id="txv">0.30</span></div>
    <label for="tz">target z (m)</label><input id="tz" type="range" min="-0.15" max="0.95" step="0.005" value="0.45">
    <div class="row"><span>-0.15</span><span id="tzv">0.45</span></div>
    <label for="ty">target y (m), depth</label><input id="ty" type="range" min="-0.60" max="0.60" step="0.005" value="0.00">
    <div class="row"><span>-0.60</span><span id="tyv">0.00</span></div>
    <label for="yaw">tool yaw (deg)</label><input id="yaw" type="range" min="0" max="360" step="1" value="200">
    <div class="row"><span>0</span><span id="yawv">200</span></div>
    <label for="pitch">tool pitch (deg)</label><input id="pitch" type="range" min="-90" max="90" step="1" value="-70">
    <div class="row"><span>-90</span><span id="pitchv">-70</span></div>
    <label><input id="sweep" type="checkbox"> sweep the target around the base</label>
    <div id="status" style="margin-top:12px"></div>
    <div class="row" style="margin-top:10px"><span>position error</span><span id="perr" class="mono">-</span></div>
    <div class="row"><span>orientation error</span><span id="rerr" class="mono">-</span></div>
    <div class="row"><span>solutions inside limits</span><span id="nsol" class="mono">-</span></div>
  </div>
  <div>
    <canvas id="c" width="900" height="430"></canvas>
    <p class="note"><span class="badge solved">closed form</span> Every joint vector shown is an exact
    solution for the target; the green arm is the branch nearest the previous pose, so it moves the way
    a controller would. Red means no branch fits inside the joint limits.</p>
    <table id="joints"><tr><th>joint</th><th>1 base</th><th>2 shoulder</th><th>3 elbow</th>
    <th>4 wrist roll</th><th>5 wrist pitch</th><th>6 roll</th></tr>
    <tr><td>angle</td><td id="q0">-</td><td id="q1">-</td><td id="q2">-</td><td id="q3">-</td>
    <td id="q4">-</td><td id="q5">-</td></tr></table>
  </div>
</div>

<h2>What is behind the page</h2>
<p class="note">Link lengths 300 mm upper arm, 260 mm forearm, 80 mm wrist to flange, 120 mm base.
Joint limits are on every joint, so a target can be geometrically reachable and still have no
solution the arm can take. The solver is the same algebra as <span class="mono">armlab/ik.py</span>;
<span class="mono">tools/parity_check.py</span> runs this page's engine under node and compares it
with the Python solver.</p>
</div>
<script>
__ENGINE__

const ARM = (typeof module !== "undefined") ? null : window.__ARM__;
</script>
<script>
const el = (id) => document.getElementById(id);
const DEG = 180 / Math.PI;
const AZ = -55 * Math.PI / 180, EL = 22 * Math.PI / 180;
const U = [Math.cos(AZ), -Math.sin(AZ), 0];
const V = [-Math.sin(AZ) * Math.sin(EL), -Math.cos(AZ) * Math.sin(EL), Math.cos(EL)];
const SCALE = 430, CX = 0.34, CY = 0.86;

let state = { x: 0.30, y: 0.00, z: 0.45, yaw: 200, pitch: -70, seed: [0, 0, 0, 0, 0, 0] };
let sweeping = false, sweepT = 0;

function project(p) {
  const u = U[0] * p[0] + U[1] * p[1] + U[2] * p[2];
  const v = V[0] * p[0] + V[1] * p[1] + V[2] * p[2];
  return [u, v];
}

function unproject(u, v, y) {
  // solve the two screen equations for x and z with y held fixed
  const x = (u - U[1] * y) / U[0];
  const z = (v - V[0] * x - V[1] * y) / V[2];
  return [x, z];
}

function draw() {
  const c = el("c"), ctx = c.getContext("2d");
  const dpr = window.devicePixelRatio || 1;
  const box = c.getBoundingClientRect();
  const W = Math.round(box.width) || 900, H = Math.round(box.height) || 430;
  if (c.width !== Math.round(W * dpr) || c.height !== Math.round(H * dpr)) {
    c.width = Math.round(W * dpr); c.height = Math.round(H * dpr);
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);
  const cx = W * CX, cy = H * CY;
  const P = (p) => {
    const [u, v] = project(p);
    return [cx + u * SCALE, cy - v * SCALE];
  };

  // floor grid
  ctx.strokeStyle = "#1b2430"; ctx.lineWidth = 1;
  for (let g = -0.8; g <= 0.8001; g += 0.2) {
    for (const seg of [[[g, -0.8, 0], [g, 0.8, 0]], [[-0.8, g, 0], [0.8, g, 0]]]) {
      const a = P(seg[0]), b = P(seg[1]);
      ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
    }
  }

  // outer reach circle at the shoulder height
  ctx.strokeStyle = "#2b3542"; ctx.setLineDash([4, 5]);
  ctx.beginPath();
  const R = ARM.L2 + ARM.L3 + ARM.L6;
  for (let k = 0; k <= 96; k++) {
    const a = 2 * Math.PI * k / 96;
    const p = P([R * Math.cos(a), R * Math.sin(a), ARM.L1]);
    if (k === 0) ctx.moveTo(p[0], p[1]); else ctx.lineTo(p[0], p[1]);
  }
  ctx.stroke(); ctx.setLineDash([]);

  // target
  const T = targetPose();
  const tp = P(T.t);
  ctx.strokeStyle = "#f59f00"; ctx.lineWidth = 1.6;
  ctx.beginPath(); ctx.moveTo(tp[0] - 7, tp[1]); ctx.lineTo(tp[0] + 7, tp[1]);
  ctx.moveTo(tp[0], tp[1] - 7); ctx.lineTo(tp[0], tp[1] + 7); ctx.stroke();
  ctx.beginPath(); ctx.arc(tp[0], tp[1], 9, 0, 2 * Math.PI); ctx.stroke();
  // target approach axis
  const tz = [T.R[0][2], T.R[1][2], T.R[2][2]];
  const t2 = P([T.t[0] + 0.09 * tz[0], T.t[1] + 0.09 * tz[1], T.t[2] + 0.09 * tz[2]]);
  ctx.strokeStyle = "#f59f00"; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(tp[0], tp[1]); ctx.lineTo(t2[0], t2[1]); ctx.stroke();

  // the arm
  const sol = solve(T, state.seed);
  const reachable = !!sol.q;
  const colour = reachable ? "#12b886" : "#ff6b6b";
  if (reachable) state.seed = sol.q;
  const q = reachable ? sol.q : [0, 0.6, -1.0, 0, 0.6, 0];
  const fk = forward(q);
  const pts = [fk.frames[0].t, fk.frames[2].t, fk.frames[4].t, fk.frames[6].t, fk.T.t].map(P);
  ctx.strokeStyle = colour; ctx.lineWidth = 4; ctx.lineJoin = "round";
  ctx.beginPath();
  pts.forEach((p, i) => (i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])));
  ctx.stroke();
  ctx.fillStyle = "#11161d"; ctx.lineWidth = 2; ctx.strokeStyle = colour;
  pts.forEach((p) => { ctx.beginPath(); ctx.arc(p[0], p[1], 4.5, 0, 2 * Math.PI); ctx.fill(); ctx.stroke(); });

  // tool frame
  const fr = fk.T;
  const axes = [[0, "#f59f00"], [1, "#12b886"], [2, "#9775fa"]];
  axes.forEach(([i, col]) => {
    const a = P([fr.t[0], fr.t[1], fr.t[2]]);
    const b = P([fr.t[0] + 0.07 * fr.R[0][i], fr.t[1] + 0.07 * fr.R[1][i], fr.t[2] + 0.07 * fr.R[2][i]]);
    ctx.strokeStyle = col; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
  });

  // readout
  el("status").innerHTML = reachable
    ? '<span class="badge solved">reachable</span>'
    : '<span class="badge nope">no solution inside the joint limits</span>';
  if (reachable) {
    const err = poseError(T, fr);
    el("perr").textContent = err.pos.toExponential(1) + " m";
    el("rerr").textContent = (err.rot * DEG).toExponential(1) + " deg";
    el("nsol").textContent = sol.inside.length + " of " + sol.all.length;
    for (let i = 0; i < 6; i++) el("q" + i).textContent = (q[i] * DEG).toFixed(1) + "\u00b0";
  } else {
    el("perr").textContent = "-"; el("rerr").textContent = "-";
    el("nsol").textContent = "0 of " + sol.all.length;
    for (let i = 0; i < 6; i++) el("q" + i).textContent = "-";
  }
}

function targetPose() {
  const a = state.yaw / DEG, b = state.pitch / DEG;
  const R = mul3(rz(a).R, ry(b).R);
  return { R: R, t: [state.x, state.y, state.z] };
}

function sync() {
  el("txv").textContent = state.x.toFixed(2);
  el("tzv").textContent = state.z.toFixed(2);
  el("tyv").textContent = state.y.toFixed(2);
  el("yawv").textContent = state.yaw;
  el("pitchv").textContent = state.pitch;
  draw();
}

function readSliders() {
  state.x = parseFloat(el("tx").value);
  state.z = parseFloat(el("tz").value);
  state.y = parseFloat(el("ty").value);
  state.yaw = parseFloat(el("yaw").value);
  state.pitch = parseFloat(el("pitch").value);
}

["tx", "tz", "ty", "yaw", "pitch"].forEach((id) => {
  el(id).addEventListener("input", () => { readSliders(); sync(); });
});

el("sweep").addEventListener("change", (e) => {
  sweeping = e.target.checked;
  if (sweeping) requestAnimationFrame(step);
});

function step() {
  if (!sweeping) return;
  sweepT += 0.012;
  state.x = 0.40 * Math.cos(sweepT);
  state.y = 0.40 * Math.sin(sweepT);
  state.z = 0.46 + 0.16 * Math.sin(2 * sweepT);
  state.yaw = ((sweepT * 40) % 360 + 360) % 360;
  el("tx").value = state.x; el("tz").value = state.z; el("ty").value = state.y;
  el("yaw").value = state.yaw;
  sync();
  requestAnimationFrame(step);
}

let dragging = false;
const c = el("c");
function fromEvent(ev) {
  const box = c.getBoundingClientRect();
  const W = box.width, H = box.height;
  const px = ev.clientX - box.left, py = ev.clientY - box.top;
  const u = (px - W * CX) / SCALE, v = (H * CY - py) / SCALE;
  const [x, z] = unproject(u, v, state.y);
  state.x = Math.max(-0.75, Math.min(0.75, x));
  state.z = Math.max(-0.15, Math.min(0.95, z));
  el("tx").value = state.x; el("tz").value = state.z;
  sync();
}
c.addEventListener("pointerdown", (ev) => { dragging = true; c.setPointerCapture(ev.pointerId); fromEvent(ev); });
c.addEventListener("pointermove", (ev) => { if (dragging) fromEvent(ev); });
c.addEventListener("pointerup", () => { dragging = false; });
window.addEventListener("resize", () => draw());

readSliders();
sync();
</script>
</body></html>
"""


def main():
    root = ROOT
    with open(os.path.join(root, "demo", "engine.js")) as fh:
        engine = fh.read()
    # the engine assigns module.exports when node runs it; in the page it stays global
    engine = engine.replace(
        'if (typeof module !== "undefined") {\n  module.exports = { ARM, forward, analytic, solve, poseError, inLimits, wrap, ry, rz };\n}',
        'window.__ARM__ = ARM;')
    with open(os.path.join(root, "results", "bench.json")) as fh:
        b = json.load(fh)
    s = b["summary"] if "summary" in b else None
    rt = b["roundtrip"]
    html = (PAGE.replace("__ENGINE__", engine)
                .replace("__N__", "{:,}".format(rt["poses"]))
                .replace("__POS__", "%.1e m" % rt["pos_err_median_m"])
                .replace("__ROT__", "%.1e\u00b0" % rt["rot_err_max_deg"])
                .replace("__SPEEDUP__", b["timing"].get("speedup_band", "not run")))
    html = html.replace('const ARM = (typeof module !== "undefined") ? null : window.__ARM__;\n', '')
    with open(OUT, "w") as fh:
        fh.write(html)
    print("wrote", OUT, len(html), "bytes")


if __name__ == "__main__":
    main()
