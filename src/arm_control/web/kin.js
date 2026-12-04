/*
 * Yoru Arm kinematics in the browser: the same maths as
 * arm_control/kinematics.py (forward kinematics by multiplying transforms
 * down the chain, inverse kinematics by damped least squares), so the online
 * demo and the lessons work without ROS. Tested against the Python version
 * (test/test_kin_js.py).
 *
 *   Kin.fk(q)                          -> 4x4 pose of tool0 (row-major nested arrays)
 *   Kin.toolPose(q)                    -> {x, y, z, roll, pitch, yaw} (radians)
 *   Kin.solve(x, y, z, roll, pitch, yaw, seed) -> {ok, q, message, iterations}
 */
(function (root) {
  "use strict";

  const CHAIN = [ // origin from the previous joint (q = 0), axis, limits: as in kinematics.py
    { origin: [0, 0, 0.10], axis: [0, 0, 1], lo: -3.1, hi: 3.1 },
    { origin: [0, 0, 0.10], axis: [0, 1, 0], lo: -2.1, hi: 2.1 },
    { origin: [0, 0, 0.28], axis: [0, 1, 0], lo: -2.6, hi: 2.6 },
    { origin: [0, 0, 0.24], axis: [0, 1, 0], lo: -2.6, hi: 2.6 },
    { origin: [0, 0, 0.075], axis: [1, 0, 0], lo: -2.6, hi: 2.6 },
    { origin: [0, 0, 0.075], axis: [0, 0, 1], lo: -3.1, hi: 3.1 },
  ];
  const TOOL = 0.020 + 0.087; // joint6 -> gripper mount -> tool0
  const R_DOWN = [[-1, 0, 0], [0, 1, 0], [0, 0, -1]]; // roll = pitch = yaw = 0: pointing straight down
  const HOME = [0.35, 0, 0.25, 0, 0, 0];

  // ---- small matrix helpers (3x3 and 4x4 as nested arrays) ----
  const mul = (A, B) => A.map((r) => B[0].map((_, j) => r.reduce((s, v, k) => s + v * B[k][j], 0)));
  const T = (A) => A[0].map((_, j) => A.map((r) => r[j]));
  const eye = (n) => Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => +(i === j)));
  function rotAxis(a, t) { // Rodrigues
    const [x, y, z] = a, c = Math.cos(t), s = Math.sin(t), C = 1 - c;
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C]];
  }
  const rx = (a) => rotAxis([1, 0, 0], a), ry = (a) => rotAxis([0, 1, 0], a), rz = (a) => rotAxis([0, 0, 1], a);
  function homog(R, p) { return [[...R[0], p[0]], [...R[1], p[1]], [...R[2], p[2]], [0, 0, 0, 1]]; }

  /** Rotation for (roll, pitch, yaw), same convention as kinematics.py: Rz(yaw) Ry(-pitch) Rx(roll) R_down */
  const rpyToMatrix = (roll, pitch, yaw) => mul(mul(mul(rz(yaw), ry(-pitch)), rx(roll)), R_DOWN);
  function matrixToRpy(R) {
    const M = mul(R, T(R_DOWN)); // = Rz(yaw) Ry(-pitch) Rx(roll)
    const p = Math.asin(Math.max(-1, Math.min(1, -M[2][0])));
    let roll, yaw;
    if (Math.abs(Math.cos(p)) > 1e-6) { roll = Math.atan2(M[2][1], M[2][2]); yaw = Math.atan2(M[1][0], M[0][0]); }
    else { roll = 0; yaw = Math.atan2(-M[0][1], M[1][1]); }
    return [roll, -p, yaw];
  }

  /** Pose of every link frame (link1..link6) and finally tool0 */
  function frames(q) {
    let F = eye(4);
    const out = [];
    CHAIN.forEach((j, i) => { F = mul(F, homog(rotAxis(j.axis, q[i]), j.origin)); out.push(F); });
    out.push(mul(F, homog(eye(3), [0, 0, TOOL])));
    return out;
  }
  const fk = (q) => frames(q)[6];
  function toolPose(q) {
    const F = fk(q), [roll, pitch, yaw] = matrixToRpy(F.slice(0, 3).map((r) => r.slice(0, 3)));
    return { x: F[0][3], y: F[1][3], z: F[2][3], roll, pitch, yaw };
  }

  function jacobian(q, F) {
    const p = [F[6][0][3], F[6][1][3], F[6][2][3]], cols = [];
    for (let i = 0; i < 6; i++) {
      const R = F[i], a = CHAIN[i].axis;
      const w = [0, 1, 2].map((r) => R[r][0] * a[0] + R[r][1] * a[1] + R[r][2] * a[2]);
      const o = [R[0][3], R[1][3], R[2][3]], d = [p[0] - o[0], p[1] - o[1], p[2] - o[2]];
      cols.push([w[1] * d[2] - w[2] * d[1], w[2] * d[0] - w[0] * d[2], w[0] * d[1] - w[1] * d[0], ...w]);
    }
    return T(cols); // 6x6
  }
  function rotLog(R) { // rotation matrix -> axis * angle
    const c = Math.max(-1, Math.min(1, (R[0][0] + R[1][1] + R[2][2] - 1) / 2)), t = Math.acos(c);
    const v = [R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]];
    if (t < 1e-9) return [0, 0, 0];
    if (Math.PI - t < 1e-4) { // 180 degrees: take the axis from the diagonal
      const ax = [0, 1, 2].map((i) => Math.sqrt(Math.max(0, (R[i][i] + 1) / 2)));
      if (R[0][1] < 0) ax[1] = -ax[1];
      if (R[0][2] < 0) ax[2] = -ax[2];
      return ax.map((x) => x * t);
    }
    return v.map((x) => (x * t) / (2 * Math.sin(t)));
  }
  function solveLinear(A, b) { // Gaussian elimination with pivoting (6x6)
    const n = b.length, M = A.map((r, i) => [...r, b[i]]);
    for (let c = 0; c < n; c++) {
      let p = c;
      for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
      [M[c], M[p]] = [M[p], M[c]];
      for (let r = c + 1; r < n; r++) {
        const f = M[r][c] / M[c][c];
        for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
      }
    }
    const x = Array(n).fill(0);
    for (let r = n - 1; r >= 0; r--) x[r] = (M[r][n] - M[r].slice(r + 1, n).reduce((s, v, k) => s + v * x[r + 1 + k], 0)) / M[r][r];
    return x;
  }
  const clamp = (q) => q.map((v, i) => Math.max(CHAIN[i].lo, Math.min(CHAIN[i].hi, v)));

  /** Damped least squares from one start; trace (optional) records each step for the lessons */
  function solveFrom(seed, goal, maxIter = 100, trace = null) {
    let q = clamp(seed), best = Infinity, stalled = 0, it = 0;
    const Rg = goal.slice(0, 3).map((r) => r.slice(0, 3)), pg = [goal[0][3], goal[1][3], goal[2][3]];
    const err = (F) => {
      const R = F.slice(0, 3).map((r) => r.slice(0, 3));
      return [pg[0] - F[0][3], pg[1] - F[1][3], pg[2] - F[2][3], ...rotLog(mul(Rg, T(R)))];
    };
    for (; it < maxIter; it++) {
      const F = frames(q), e = err(F[6]);
      const ep = Math.hypot(e[0], e[1], e[2]), er = Math.hypot(e[3], e[4], e[5]);
      if (trace) trace.push({ q: [...q], ep, er });
      if (ep < 1e-4 && er < 1e-3) break;
      const s = ep + 0.1 * er;
      if (s < best * 0.995) { best = s; stalled = 0; } else if (++stalled > 12) break;
      const J = jacobian(q, F), JJt = mul(J, T(J));
      for (let i = 0; i < 6; i++) JJt[i][i] += 0.03 * 0.03;
      const y = solveLinear(JJt, e);
      let dq = T(J).map((r) => r.reduce((acc, v, k) => acc + v * y[k], 0));
      const big = Math.max(...dq.map(Math.abs));
      if (big > 0.4) dq = dq.map((v) => (v * 0.4) / big);
      q = clamp(q.map((v, i) => v + dq[i]));
    }
    const e = err(fk(q));
    return { q, ep: Math.hypot(e[0], e[1], e[2]), er: Math.hypot(e[3], e[4], e[5]), iterations: it };
  }

  function solve(x, y, z, roll = 0, pitch = 0, yaw = 0, seed = null, trace = null) {
    const goal = homog(rpyToMatrix(roll, pitch, yaw), [x, y, z]);
    const heading = Math.hypot(x, y) > 1e-3 ? Math.atan2(y, x) : 0;
    const seeds = [];
    if (seed) seeds.push(seed);
    for (const e of [1, -1]) seeds.push([heading, 0.3 * e, 1.4 * e, 1.3 * e, 0, 0]);
    seeds.push([heading, 0.8, 0.9, 0.5, 0, 0]);
    let r = 7; // then a few random arm shapes (the same ones every time)
    const rand = () => ((r = (r * 1103515245 + 12345) % 2147483648) / 2147483648);
    for (let k = 0; k < 6; k++) seeds.push(CHAIN.map((j) => j.lo + rand() * (j.hi - j.lo)));
    let best = null;
    for (const s of seeds) {
      const r = solveFrom(s, goal, 100, best === null ? trace : null);
      if (r.ep < 1e-3 && r.er < 1e-2) return { ok: true, q: r.q, message: "ok", iterations: r.iterations, ep: r.ep };
      if (!best || r.ep + 0.1 * r.er < best.ep + 0.1 * best.er) best = r;
    }
    return { ok: false, q: best.q, iterations: best.iterations, ep: best.ep,
             message: best.ep > 1e-3 ? `out of reach: the gripper gets within ${(best.ep * 100).toFixed(1)} cm of that point`
                                     : "can't reach that orientation here" };
  }
  const home = () => solve(...HOME, [0, 0.3, 1.4, 1.44, 0, 0]).q;

  root.Kin = { CHAIN, TOOL, frames, fk, toolPose, solve, solveFrom, home, rpyToMatrix, matrixToRpy, jacobian, clamp, mul, homog };
})(typeof window !== "undefined" ? window : globalThis);
