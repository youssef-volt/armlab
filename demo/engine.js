// The arm model and the closed-form inverse kinematics, in plain JavaScript.
//
// This is the same geometry and the same algebra as armlab/robot.py and armlab/ik.py, so the
// demo runs the solver rather than playing back a recording. tools/parity_check.py runs this
// file under node against the Python solver and fails if the two disagree.

const ARM = {
  L1: 0.12, L2: 0.30, L3: 0.26, L6: 0.08,
  limits: [[-Math.PI, Math.PI], [-2.40, 2.40], [-2.60, 2.60],
           [-Math.PI, Math.PI], [-2.00, 2.00], [-Math.PI, Math.PI]],
};

function eye() { return [[1, 0, 0], [0, 1, 0], [0, 0, 1]]; }

function mul3(A, B) {
  const C = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
    let s = 0;
    for (let k = 0; k < 3; k++) s += A[i][k] * B[k][j];
    C[i][j] = s;
  }
  return C;
}

function mulV(A, v) {
  return [A[0][0] * v[0] + A[0][1] * v[1] + A[0][2] * v[2],
          A[1][0] * v[0] + A[1][1] * v[1] + A[1][2] * v[2],
          A[2][0] * v[0] + A[2][1] * v[1] + A[2][2] * v[2]];
}

function transpose(A) {
  return [[A[0][0], A[1][0], A[2][0]], [A[0][1], A[1][1], A[2][1]], [A[0][2], A[1][2], A[2][2]]];
}

function compose(T1, T2) {
  const t = mulV(T1.R, T2.t);
  return { R: mul3(T1.R, T2.R), t: [t[0] + T1.t[0], t[1] + T1.t[1], t[2] + T1.t[2]] };
}

function rz(a) { const c = Math.cos(a), s = Math.sin(a); return { R: [[c, -s, 0], [s, c, 0], [0, 0, 1]], t: [0, 0, 0] }; }
function ry(a) { const c = Math.cos(a), s = Math.sin(a); return { R: [[c, 0, s], [0, 1, 0], [-s, 0, c]], t: [0, 0, 0] }; }
function shift(x, y, z) { return { R: eye(), t: [x, y, z] }; }

function wrap(a) { return a - 2 * Math.PI * Math.floor((a + Math.PI) / (2 * Math.PI)); }

function forward(q) {
  const frames = [];
  let T = shift(0, 0, 0);
  frames.push({ R: T.R, t: T.t.slice() });
  T = compose(T, rz(q[0])); frames.push({ R: T.R, t: T.t.slice() });
  T = compose(T, shift(0, 0, ARM.L1)); frames.push({ R: T.R, t: T.t.slice() });
  T = compose(T, ry(q[1])); frames.push({ R: T.R, t: T.t.slice() });
  T = compose(T, shift(ARM.L2, 0, 0)); frames.push({ R: T.R, t: T.t.slice() });
  T = compose(T, ry(q[2])); frames.push({ R: T.R, t: T.t.slice() });
  T = compose(T, shift(ARM.L3, 0, 0)); frames.push({ R: T.R, t: T.t.slice() });
  const wrist = { R: T.R, t: T.t.slice() };
  T = compose(T, rz(q[3])); frames.push({ R: T.R, t: T.t.slice() });
  T = compose(T, ry(q[4])); frames.push({ R: T.R, t: T.t.slice() });
  T = compose(T, rz(q[5])); frames.push({ R: T.R, t: T.t.slice() });
  T = compose(T, shift(0, 0, ARM.L6)); frames.push({ R: T.R, t: T.t.slice() });
  return { frames: frames, wrist: wrist, T: T };
}

function zyz(M) {
  const sb = Math.hypot(M[0][2], M[1][2]);
  const out = [];
  if (sb > 1e-9) {
    const b = Math.atan2(sb, M[2][2]);
    const a = Math.atan2(M[1][2], M[0][2]);
    const c = Math.atan2(M[2][1], -M[2][0]);
    out.push([a, b, c]);
    out.push([a + Math.PI, -b, c + Math.PI]);
  } else {
    const b = M[2][2] > 0 ? 0 : Math.PI;
    const c = M[2][2] > 0 ? Math.atan2(-M[0][1], M[0][0]) : Math.atan2(M[0][1], -M[0][0]);
    out.push([0, b, c]);
    out.push([Math.PI, b, c + Math.PI]);
  }
  return out;
}

function inLimits(q, tol) {
  tol = tol || 1e-9;
  for (let i = 0; i < 6; i++) {
    if (q[i] < ARM.limits[i][0] - tol || q[i] > ARM.limits[i][1] + tol) return false;
  }
  return true;
}

// every exact solution for a pose {R, t}
function analytic(T) {
  const R = T.R, p = T.t;
  const axis = [R[0][2], R[1][2], R[2][2]];
  const pw = [p[0] - ARM.L6 * axis[0], p[1] - ARM.L6 * axis[1], p[2] - ARM.L6 * axis[2]];
  const rho = Math.hypot(pw[0], pw[1]);
  const sols = [];
  for (const sign of [1, -1]) {
    const theta1 = sign > 0 ? Math.atan2(pw[1], pw[0]) : Math.atan2(pw[1], pw[0]) + Math.PI;
    const u = sign * rho, v = ARM.L1 - pw[2];
    let c3 = (u * u + v * v - ARM.L2 * ARM.L2 - ARM.L3 * ARM.L3) / (2 * ARM.L2 * ARM.L3);
    if (c3 < -1 - 1e-9 || c3 > 1 + 1e-9) continue;
    c3 = Math.max(-1, Math.min(1, c3));
    for (const s3 of [1, -1]) {
      const theta3 = s3 * Math.acos(c3);
      const theta2 = Math.atan2(v, u) - Math.atan2(ARM.L3 * Math.sin(theta3),
                                                   ARM.L2 + ARM.L3 * Math.cos(theta3));
      const R03 = mul3(mul3(rz(theta1).R, ry(theta2).R), ry(theta3).R);
      const R36 = mul3(transpose(R03), R);
      for (const [a, b, c] of zyz(R36)) {
        const q = [theta1, theta2, theta3, a, b, c].map(wrap);
        let dup = false;
        for (const s of sols) {
          let m = 0;
          for (let i = 0; i < 6; i++) m = Math.max(m, Math.abs(wrap(q[i] - s[i])));
          if (m < 1e-9) { dup = true; break; }
        }
        if (!dup) sols.push(q);
      }
    }
  }
  return sols;
}

function poseError(Ta, Tb) {
  const dp = Math.hypot(Ta.t[0] - Tb.t[0], Ta.t[1] - Tb.t[1], Ta.t[2] - Tb.t[2]);
  const dR = mul3(Ta.R, transpose(Tb.R));
  const v = [(dR[2][1] - dR[1][2]) / 2, (dR[0][2] - dR[2][0]) / 2, (dR[1][0] - dR[0][1]) / 2];
  const s = Math.hypot(v[0], v[1], v[2]);
  const c = (dR[0][0] + dR[1][1] + dR[2][2] - 1) / 2;
  return { pos: dp, rot: Math.atan2(s, c) };
}

function solutionDistance(a, b) {
  let m = 0;
  for (let i = 0; i < 6; i++) m = Math.max(m, Math.abs(wrap(a[i] - b[i])));
  return m;
}

// the branch nearest the seed, or null when no branch fits inside the joint limits
function solve(T, seed) {
  const all = analytic(T);
  const inside = all.filter((q) => inLimits(q));
  if (!inside.length) return { q: null, all: all, inside: inside, error: null, reason: "outside the joint limits" };
  let best = inside[0], bestD = Infinity;
  for (const q of inside) {
    const d = solutionDistance(q, seed || [0, 0, 0, 0, 0, 0]);
    if (d < bestD) { bestD = d; best = q; }
  }
  return { q: best, all: all, inside: inside, error: poseError(T, forward(best).T), reason: "ok" };
}

if (typeof module !== "undefined") {
  module.exports = { ARM, forward, analytic, solve, poseError, inLimits, wrap, ry, rz };
}
