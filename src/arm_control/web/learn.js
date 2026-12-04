/*
 * Yoru Arm lessons: the guides in docs/learn, with live widgets, a quiz at
 * the end of each chapter and challenges. Works inside the app (served by
 * web_control) and on the website (GitHub Pages). Progress is kept in this
 * browser (localStorage).
 *
 *   widgets (<!-- widget:NAME --> in the markdown): fk, ik, friction, pinhole, rrt
 */
(function () {
  "use strict";
  const $ = (id) => document.getElementById(id);
  const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
  const store = { get: (k, d) => localStorage.getItem("yoru.learn." + k) ?? d, set: (k, v) => localStorage.setItem("yoru.learn." + k, v) };
  const D = Math.PI / 180;

  const CHAPTERS = [
    ["README", "Start here"], ["01-robot-arm-basics", "1. Robot arm basics"], ["02-ros2-basics", "2. ROS 2 in 10 minutes"],
    ["03-forward-kinematics", "3. Forward kinematics"], ["04-inverse-kinematics", "4. Inverse kinematics"],
    ["05-controllers", "5. Controllers"], ["06-touch", "6. Touch and grip"], ["07-seeing", "7. Seeing"],
    ["08-planning", "8. Not crashing: planning"], ["09-safety", "9. Safety"],
    ["10-real-world", "10. The real world is messy"], ["11-learning", "11. Learning by trial and error"],
  ];

  // =============================================================== markdown
  function inline(s) {
    s = esc(s);
    s = s.replace(/`([^`]+)`/g, "<code>$1</code>");
    s = s.replace(/\*\*([^*]+)\*\*/g, "<b>$1</b>").replace(/(^|[^*])\*([^*\s][^*]*)\*/g, "$1<i>$2</i>");
    s = s.replace(/!\[([^\]]*)\]\(\.\.\/images\/([\w.-]+)\)/g, '<img class="lessonimg" alt="$1" src="images/$2">');
    s = s.replace(/\[([^\]]+)\]\(([^)\s]+)\)/g, (_, text, url) => {
      const m = url.match(/^([\w-]+)\.md(#.*)?$/); // another chapter
      if (m) return `<a href="#${m[1]}">${text}</a>`;
      if (/^\.\.\//.test(url)) url = "https://github.com/deshwind/Yoru_Robotic_Arm/blob/main/docs/learn/" + url;
      return `<a href="${url}" target="_blank" rel="noopener">${text}</a>`;
    });
    return s;
  }
  function render(md) {
    const lines = md.replace(/\r/g, "").split("\n"), out = [];
    let i = 0;
    const para = [];
    const flush = () => { if (para.length) { out.push(`<p>${inline(para.join(" "))}</p>`); para.length = 0; } };
    while (i < lines.length) {
      const l = lines[i];
      let m;
      if ((m = l.match(/^<!--\s*widget:(\w+)\s*-->/))) { flush(); out.push(`<div class="widget" data-widget="${m[1]}"></div>`); i++; continue; }
      if (/^<!--/.test(l)) { i++; continue; }
      if ((m = l.match(/^```/))) {
        flush(); const code = []; i++;
        while (i < lines.length && !/^```/.test(lines[i])) code.push(lines[i++]);
        out.push(`<pre><code>${esc(code.join("\n"))}</code></pre>`); i++; continue;
      }
      if ((m = l.match(/^(#{1,3})\s+(.*)/))) { flush(); out.push(`<h${m[1].length}>${inline(m[2])}</h${m[1].length}>`); i++; continue; }
      if (/^\|/.test(l)) {
        flush(); const rows = [];
        while (i < lines.length && /^\|/.test(lines[i])) rows.push(lines[i++]);
        const cells = (r) => r.replace(/^\||\|$/g, "").split("|").map((c) => c.trim());
        const body = rows.filter((r, k) => k !== 1 || !/^\|[\s:|-]+\|$/.test(r));
        out.push("<table>" + body.map((r, k) => `<tr>${cells(r).map((c) => k ? `<td>${inline(c)}</td>` : `<th>${inline(c)}</th>`).join("")}</tr>`).join("") + "</table>");
        continue;
      }
      if (/^\s*([-*]|\d+\.)\s+/.test(l)) {
        flush(); const ordered = /^\s*\d+\./.test(l), items = [];
        while (i < lines.length && (/^\s*([-*]|\d+\.)\s+/.test(lines[i]) || (/^\s{2,}\S/.test(lines[i]) && items.length))) {
          if (/^\s*([-*]|\d+\.)\s+/.test(lines[i])) items.push(lines[i].replace(/^\s*([-*]|\d+\.)\s+/, ""));
          else if (/^\s*```/.test(lines[i])) { // a code block inside a list item
            const code = []; i++;
            while (i < lines.length && !/^\s*```/.test(lines[i])) code.push(lines[i++].replace(/^\s{2,}/, ""));
            items[items.length - 1] += `\u0000${code.join("\n")}\u0000`;
          } else items[items.length - 1] += " " + lines[i].trim();
          i++;
        }
        const li = (t) => t.split("\u0000").map((part, k) => k % 2 ? `<pre><code>${esc(part)}</code></pre>` : inline(part)).join("");
        out.push(`<${ordered ? "ol" : "ul"}>${items.map((t) => `<li>${li(t)}</li>`).join("")}</${ordered ? "ol" : "ul"}>`);
        continue;
      }
      if (/^>\s?/.test(l)) {
        flush(); const q = [];
        while (i < lines.length && /^>\s?/.test(lines[i])) q.push(lines[i++].replace(/^>\s?/, ""));
        out.push(`<blockquote>${inline(q.join(" "))}</blockquote>`); continue;
      }
      if (!l.trim()) { flush(); i++; continue; }
      para.push(l.trim()); i++;
    }
    flush();
    return out.join("\n");
  }

  // =============================================================== shared bits
  function el(tag, attrs = {}, ...kids) {
    const n = document.createElement(tag);
    for (const [k, v] of Object.entries(attrs)) if (k === "class") n.className = v; else if (k.startsWith("on")) n[k] = v; else n.setAttribute(k, v);
    for (const k of kids) n.append(k);
    return n;
  }
  function slider(label, min, max, step, value, unit, oninput) {
    const s = el("input", { type: "range", min, max, step, value, "aria-label": label });
    const v = el("span", { class: "val" });
    const show = () => { v.textContent = `${(+s.value).toFixed(step < 1 ? (step < 0.01 ? 3 : 2) : 0)} ${unit}`; };
    s.oninput = () => { show(); oninput(+s.value); };
    show();
    return { row: el("label", { class: "srow" }, el("span", {}, label), s, v), input: s, set: (x) => { s.value = x; show(); } };
  }
  let robotSrc = null; // the arm for the mini 3D views: website files, or the running app
  async function robotSource() {
    if (robotSrc) return robotSrc;
    const site = await fetch("data/robot.json").then((r) => (r.ok ? r.json() : null)).catch(() => null);
    robotSrc = site ? { robot: async () => site, scene: async () => [] } : { robot: () => Arm.api.robot(), scene: async () => [] };
    return robotSrc;
  }
  async function miniArm(host) {
    const c = el("canvas", { class: "mini3d", "aria-label": "3D view of the arm" });
    host.appendChild(c);
    const v = new Arm.Viewer3D(c, { bg: [0.09, 0.09, 0.114], grid: [0.2, 0.2, 0.25], ghost: [0.61, 0.53, 0.96], bad: [0.95, 0.4, 0.48] });
    await v.load(await robotSource());
    v.view.dist = 1.5; v.view.target = [0.15, 0, 0.95];
    return v;
  }
  const J = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"];
  const jmap = (q) => Object.fromEntries(J.map((n, i) => [n, q[i]]).concat([["left_finger_joint", 0.04], ["right_finger_joint", 0.04]]));

  // =============================================================== widgets
  const WIDGETS = {};

  WIDGETS.fk = async (host) => { // move each joint, watch the hand's pose and the matrix
    host.append(el("div", { class: "wtitle" }, "Try it: forward kinematics live"),
      el("div", { class: "wsub" }, "Move one joint at a time. The numbers are Kin.fk(q): the same maths as kinematics.py, in your browser."));
    const grid = el("div", { class: "wgrid" }), left = el("div"), right = el("div");
    grid.append(left, right); host.appendChild(grid);
    const view = await miniArm(right).catch(() => null);
    const q = Kin.home(), out = el("div", { class: "wout" });
    const upd = () => {
      const F = Kin.fk(q), p = Kin.toolPose(q);
      out.innerHTML = `<b>hand</b> x ${(p.x * 100).toFixed(1)} · y ${(p.y * 100).toFixed(1)} · z ${(p.z * 100).toFixed(1)} cm<br>
        roll ${(p.roll / D).toFixed(0)}° · pitch ${(p.pitch / D).toFixed(0)}° · yaw ${(p.yaw / D).toFixed(0)}°
        <table class="mat">${F.map((r) => `<tr>${r.map((v) => `<td>${v.toFixed(3)}</td>`).join("")}</tr>`).join("")}</table>`;
      if (view) view.set({ joints: jmap(q) });
    };
    J.forEach((n, i) => left.appendChild(slider(n, -170, 170, 1, Math.round(q[i] / D), "°", (v) => { q[i] = v * D; upd(); }).row));
    left.appendChild(out);
    upd();
  };

  WIDGETS.ik = async (host) => { // pick a target, watch damped least squares walk to it
    host.append(el("div", { class: "wtitle" }, "Try it: inverse kinematics, step by step"),
      el("div", { class: "wsub" }, "Choose where the hand should go. Solve shows each step of the search and how the error shrinks."));
    const grid = el("div", { class: "wgrid" }), left = el("div"), right = el("div");
    grid.append(left, right); host.appendChild(grid);
    const view = await miniArm(right).catch(() => null);
    const t = { x: 0.35, y: 0.1, z: 0.1, yaw: 0 };
    let q = Kin.home(), anim = null;
    const msg = el("div", { class: "wout" }), plot = el("canvas", { width: 320, height: 110, class: "plot" });
    for (const [k, lo, hi, st, unit] of [["x", 0.1, 0.7, 0.01, "m"], ["y", -0.4, 0.4, 0.01, "m"], ["z", 0.02, 0.6, 0.01, "m"], ["yaw", -90, 90, 1, "°"]])
      left.appendChild(slider(k, lo, hi, st, t[k], unit, (v) => { t[k] = v; }).row);
    const go = el("button", { class: "btn primary", onclick: () => {
      cancelAnimationFrame(anim);
      const trace = [], r = Kin.solve(t.x, t.y, t.z, 0, 0, t.yaw * D, q, trace);
      let k = 0;
      const draw = () => {
        const g = plot.getContext("2d"), w = plot.width, h = plot.height, mx = Math.max(...trace.map((s) => s.ep), 1e-4);
        g.clearRect(0, 0, w, h); g.strokeStyle = "#9b87f5"; g.lineWidth = 2; g.beginPath();
        trace.slice(0, k + 1).forEach((s, i) => { const x = 10 + i / Math.max(1, trace.length - 1) * (w - 20), y = h - 10 - s.ep / mx * (h - 20); i ? g.lineTo(x, y) : g.moveTo(x, y); });
        g.stroke(); g.fillStyle = "#8c8c99"; g.font = "11px system-ui"; g.textAlign = "right"; g.fillText("distance to target", w - 10, 14); g.textAlign = "left";
      };
      const step = () => {
        const s = trace[Math.min(k, trace.length - 1)];
        if (view) view.set({ joints: jmap(s.q) });
        msg.innerHTML = `step ${k + 1} of ${trace.length}: the hand is <b>${(s.ep * 1000).toFixed(1)} mm</b> from the target, turned ${(s.er / D).toFixed(1)}° off`;
        draw();
        if (++k < trace.length) anim = setTimeout(step, 220);
        else { q = r.q; if (view) view.set({ joints: jmap(q) }); msg.innerHTML += r.ok ? `<br>✓ solved: joints ${r.q.map((v) => (v / D).toFixed(0) + "°").join(", ")}` : `<br>✗ ${esc(r.message)}`; }
      };
      step();
    } }, "Solve");
    left.append(go, msg, plot);
    if (view) view.set({ joints: jmap(q) });
  };

  WIDGETS.friction = (host) => { // can two pads hold it? and grip by touch, played out
    host.append(el("div", { class: "wtitle" }, "Try it: how hard to squeeze"),
      el("div", { class: "wsub" }, "Friction can carry μ × (F left + F right). The object weighs m × g."));
    const v = { m: 200, mu: 1.0, f: 1.5 };
    const out = el("div", { class: "wout" }), bar = el("div", { class: "meter" }), fill = el("div"), mark = el("div", { class: "mark" });
    bar.append(fill, mark);
    const upd = () => {
      const w = v.m / 1000 * 9.81, hold = v.mu * 2 * v.f, ok = hold >= w;
      fill.style.width = Math.min(100, hold / Math.max(w * 2, 0.01) * 100) + "%";
      fill.className = ok ? "ok" : "bad";
      mark.style.left = "50%";
      out.innerHTML = `weight ${w.toFixed(2)} N · friction can hold ${hold.toFixed(2)} N → <b>${ok ? "it holds" : "it slips"}</b>
        <br>lightest grip that holds: <b>${(w / (2 * v.mu)).toFixed(2)} N</b> per finger`;
    };
    host.append(slider("mass", 10, 1000, 10, v.m, "g", (x) => { v.m = x; upd(); }).row,
      slider("μ", 0.2, 1.5, 0.05, v.mu, "", (x) => { v.mu = x; upd(); }).row,
      slider("grip", 0.5, 15, 0.25, v.f, "N", (x) => { v.f = x; upd(); }).row, bar, out);
    const log = el("div", { class: "wout" });
    host.append(el("button", { class: "btn", onclick: () => { // play grip by touch
      const w = v.m / 1000 * 9.81, steps = [];
      for (let f = 1.5; f <= 15; f *= 1.5) { const ok = v.mu * 2 * f >= w; steps.push(`${f.toFixed(2)} N: ${ok ? "holds ✓" : "slips, squeeze harder"}`); if (ok) { steps.push(`carry with ${(Math.min(15, f * 1.3)).toFixed(2)} N (30 % extra for the bumps)`); break; } }
      log.innerHTML = "Grip by touch: " + steps.join(" → ");
    } }, "Play grip by touch"), log);
    upd();
  };

  WIDGETS.pinhole = (host) => { // a pixel's ray, from above the table
    host.append(el("div", { class: "wtitle" }, "Try it: from a pixel to a point"),
      el("div", { class: "wsub" }, "Seen from the side: the camera looks down; each pixel column u looks along its own ray. Depth says how far along."));
    const c = el("canvas", { width: 560, height: 230, class: "plot wide" }), out = el("div", { class: "wout" });
    const v = { u: 420, z: 0.30 }, fx = 420.9, cx = 320.5;
    const draw = () => {
      const g = c.getContext("2d"), W = c.width, H = c.height, s = 700, ox = W / 2, oy = 20; // 700 px per metre
      g.clearRect(0, 0, W, H);
      g.strokeStyle = "#3a3a46"; g.beginPath(); g.moveTo(0, oy + 0.3 * s); g.lineTo(W, oy + 0.3 * s); g.stroke(); // table
      g.fillStyle = "#8c8c99"; g.font = "11px system-ui"; g.fillText("table", 6, oy + 0.3 * s - 4);
      for (const uu of [0, 640]) { const x = (uu - cx) / fx * 0.3; g.strokeStyle = "#2a2a34"; g.beginPath(); g.moveTo(ox, oy); g.lineTo(ox + x * s, oy + 0.3 * s); g.stroke(); }
      const x = (v.u - cx) * v.z / fx;
      g.strokeStyle = "#9b87f5"; g.lineWidth = 2; g.beginPath(); g.moveTo(ox, oy); g.lineTo(ox + x * s, oy + v.z * s); g.stroke(); g.lineWidth = 1;
      g.fillStyle = "#9b87f5"; g.beginPath(); g.arc(ox + x * s, oy + v.z * s, 5, 0, 7); g.fill();
      g.fillStyle = "#e2e2e6"; g.fillRect(ox - 10, oy - 8, 20, 10); g.fillText("camera", ox + 14, oy);
      out.innerHTML = `x = (u − c<sub>x</sub>) · z / f<sub>x</sub> = (${v.u} − ${cx}) × ${v.z.toFixed(2)} / ${fx} = <b>${(x * 100).toFixed(1)} cm</b> from the middle`;
    };
    host.append(c, slider("pixel u", 0, 640, 1, v.u, "px", (x) => { v.u = x; draw(); }).row,
      slider("depth z", 0.05, 0.3, 0.005, v.z, "m", (x) => { v.z = x; draw(); }).row, out);
    draw();
  };

  // A 2-link arm in the plane, for planning (and the challenges)
  const ARM2 = { L1: 0.30, L2: 0.25 };
  const fk2 = (t1, t2) => [ARM2.L1 * Math.cos(t1) + ARM2.L2 * Math.cos(t1 + t2), ARM2.L1 * Math.sin(t1) + ARM2.L2 * Math.sin(t1 + t2)];
  function arm2Hits(t1, t2, obs) { // do the two links touch any circle?
    const p0 = [0, 0], p1 = [ARM2.L1 * Math.cos(t1), ARM2.L1 * Math.sin(t1)], p2 = fk2(t1, t2);
    const segDist = (a, b, c) => { const ab = [b[0] - a[0], b[1] - a[1]], t = Math.max(0, Math.min(1, ((c[0] - a[0]) * ab[0] + (c[1] - a[1]) * ab[1]) / (ab[0] ** 2 + ab[1] ** 2))); return Math.hypot(a[0] + ab[0] * t - c[0], a[1] + ab[1] * t - c[1]); };
    return obs.some((o) => segDist(p0, p1, o) < o[2] + 0.015 || segDist(p1, p2, o) < o[2] + 0.015);
  }
  WIDGETS.rrt = (host) => {
    host.append(el("div", { class: "wtitle" }, "Try it: RRT-Connect on a 2-joint arm"),
      el("div", { class: "wsub" }, "Left: the arm and obstacles (click to add or remove one). Right: every pair of joint angles; red = the arm would hit something. Plan grows two trees until they meet. The map's edges wrap round (−180° and +180° are the same angle), so a path may leave on one side and come back on the other."));
    const W = 300, Hh = 300;
    const ws = el("canvas", { width: W, height: Hh, class: "plot" }), cs = el("canvas", { width: W, height: Hh, class: "plot" });
    const out = el("div", { class: "wout" });
    let obs = [[0.32, 0.18, 0.05], [0.05, 0.35, 0.05]], start = [-0.3, 0.6], goal = [2.3, 0.4], path = null, trees = null, cspace = null;
    const N = 90, wrap = (a) => ((a + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI) - Math.PI;
    const computeC = () => {
      cspace = new Uint8Array(N * N);
      for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) cspace[i * N + j] = arm2Hits(-Math.PI + 2 * Math.PI * i / N, -Math.PI + 2 * Math.PI * j / N, obs) ? 1 : 0;
    };
    const SC = W / 2 / 0.6; // pixels per metre: the arm reaches 0.55 m
    const toWs = (x, y) => [W / 2 + x * SC, Hh / 2 - y * SC], toCs = (a, b) => [(a + Math.PI) / (2 * Math.PI) * W, Hh - (b + Math.PI) / (2 * Math.PI) * Hh];
    const drawArm = (g, t, col) => {
      const p1 = toWs(ARM2.L1 * Math.cos(t[0]), ARM2.L1 * Math.sin(t[0])), p2 = toWs(...fk2(t[0], t[1])), o = toWs(0, 0);
      g.strokeStyle = col; g.lineWidth = 6; g.lineCap = "round"; g.beginPath(); g.moveTo(...o); g.lineTo(...p1); g.lineTo(...p2); g.stroke(); g.lineWidth = 1;
    };
    let shown = start;
    const draw = () => {
      let g = ws.getContext("2d"); g.clearRect(0, 0, W, Hh);
      g.fillStyle = "#f2667a55"; for (const o of obs) { const [x, y] = toWs(o[0], o[1]); g.beginPath(); g.arc(x, y, o[2] * SC, 0, 7); g.fill(); }
      drawArm(g, start, "#4fd1a580"); drawArm(g, goal, "#f6c45380"); drawArm(g, shown, "#e2e2e6");
      g = cs.getContext("2d"); g.clearRect(0, 0, W, Hh);
      g.fillStyle = "#f2667a55"; const cw = W / N;
      for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) if (cspace[i * N + j]) g.fillRect(i * cw, Hh - (j + 1) * cw, cw + 0.5, cw + 0.5);
      if (trees) for (const [tree, col] of [[trees[0], "#4fd1a5"], [trees[1], "#f6c453"]]) {
        g.strokeStyle = col; g.globalAlpha = 0.6;
        for (const n of tree) if (n.p && Math.abs(n.q[0] - n.p.q[0]) < Math.PI && Math.abs(n.q[1] - n.p.q[1]) < Math.PI) { g.beginPath(); g.moveTo(...toCs(...n.q)); g.lineTo(...toCs(...n.p.q)); g.stroke(); }
        g.globalAlpha = 1;
      }
      if (path) { // across the edge, angles wrap round: the line continues on the other side
        g.strokeStyle = "#9b87f5"; g.lineWidth = 3; g.beginPath();
        path.forEach((p, i) => { const jump = i && (Math.abs(p[0] - path[i - 1][0]) > Math.PI || Math.abs(p[1] - path[i - 1][1]) > Math.PI); (i && !jump ? g.lineTo : g.moveTo).call(g, ...toCs(...p)); });
        g.stroke(); g.lineWidth = 1;
      }
      for (const [p, col] of [[start, "#4fd1a5"], [goal, "#f6c453"]]) { g.fillStyle = col; g.beginPath(); g.arc(...toCs(...p), 5, 0, 7); g.fill(); }
      g.fillStyle = "#8c8c99"; g.font = "11px system-ui"; g.fillText("joint 1 →", W - 60, Hh - 4); g.fillText("↑ joint 2", 4, 12);
    };
    // joint angles wrap round (-180 and +180 degrees are the same pose): differences go the short way
    const diff = (a, b) => [wrap(b[0] - a[0]), wrap(b[1] - a[1])];
    const dist = (a, b) => Math.hypot(...diff(a, b));
    const free = (a, b) => { // straight move in joint space clear?
      const [d0, d1] = diff(a, b), n = Math.max(2, Math.ceil(Math.hypot(d0, d1) / 0.04));
      for (let k = 1; k <= n; k++) if (arm2Hits(a[0] + d0 * k / n, a[1] + d1 * k / n, obs)) return false;
      return true;
    };
    async function plan() {
      path = null; trees = [[{ q: start, p: null }], [{ q: goal, p: null }]];
      if (arm2Hits(...goal, obs) || arm2Hits(...start, obs)) { out.textContent = "The start or the goal is inside an obstacle: remove it first."; draw(); return; }
      const near = (tree, q) => tree.reduce((b, n) => (dist(n.q, q) < dist(b.q, q) ? n : b));
      const extend = (tree, q, step = 0.2) => {
        const n = near(tree, q), d = dist(n.q, q), [d0, d1] = diff(n.q, q);
        const nq = d <= step ? q : [wrap(n.q[0] + d0 / d * step), wrap(n.q[1] + d1 / d * step)];
        if (!free(n.q, nq)) return null;
        const node = { q: nq, p: n }; tree.push(node); return node;
      };
      let a = 0;
      for (let it = 0; it < 3000; it++) {
        const r = Math.random() < 0.1 ? trees[1 - a][0].q : [wrap(Math.random() * 7), wrap(Math.random() * 7)];
        const nn = extend(trees[a], r);
        if (nn) {
          for (;;) { // the other tree reaches for the new node
            const m = extend(trees[1 - a], nn.q);
            if (!m) break;
            if (dist(m.q, nn.q) < 1e-9) {
              const walk = (n) => { const o = []; while (n) { o.push(n.q); n = n.p; } return o; };
              const pa = walk(nn), pb = walk(m);
              path = a === 0 ? [...pa.reverse(), ...pb.slice(1)] : [...pb.reverse(), ...pa.slice(1)];
              out.textContent = `Found a way: the trees met after ${it + 1} rounds (${trees[0].length + trees[1].length} poses tried). Watch the arm follow it.`;
              draw();
              for (const p of path) { shown = p; draw(); await new Promise((r) => setTimeout(r, 60)); }
              return;
            }
          }
        }
        a = 1 - a;
        if (it % 25 === 0) { draw(); await new Promise((r) => setTimeout(r, 16)); }
      }
      out.textContent = "No way found in 3000 rounds: is the goal walled off?"; draw();
    }
    ws.onclick = (e) => {
      const r = ws.getBoundingClientRect(), x = ((e.clientX - r.left) / r.width * W - W / 2) / SC, y = (Hh / 2 - (e.clientY - r.top) / r.height * Hh) / SC;
      const hit = obs.findIndex((o) => Math.hypot(o[0] - x, o[1] - y) < o[2]);
      if (hit >= 0) obs.splice(hit, 1); else obs.push([x, y, 0.05]);
      computeC(); trees = null; path = null; shown = start; draw();
    };
    const row = el("div", { class: "wgrid" }, ws, cs);
    host.append(row, el("button", { class: "btn primary", onclick: plan }, "Plan"), out);
    computeC(); draw();
  };

  // Learning to push, in the browser: the same practice world and neuroevolution as
  // arm_control/learning (push_env.py, train.py), small enough to train in seconds
  const PUSH = { DT: 0.1, HAND_R: 0.015, HALF: 0.025, MAX_V: 0.10, FRICTION: 0.55, X: [0.22, 0.46], Y: [-0.2, 0.2] };
  function pushWorld(rand) {
    const blk = [0.28 + rand() * 0.12, -0.1 + rand() * 0.2];
    let goal;
    for (;;) {
      const a = rand() * 6.283, d = 0.06 + rand() * 0.08;
      goal = [blk[0] + d * Math.cos(a), blk[1] + d * Math.sin(a)];
      if (goal[0] > PUSH.X[0] + 0.03 && goal[0] < PUSH.X[1] - 0.03 && goal[1] > PUSH.Y[0] + 0.03 && goal[1] < PUSH.Y[1] - 0.03) break;
    }
    let hand = [blk[0] + (rand() - 0.5) * 0.2, blk[1] + (rand() - 0.5) * 0.2];
    if (Math.max(Math.abs(hand[0] - blk[0]), Math.abs(hand[1] - blk[1])) < PUSH.HALF + PUSH.HAND_R) hand = [blk[0] - 0.07, blk[1]];
    return { blk, goal, hand, hv: [0, 0], bv: [0, 0], done: false, t: 0 };
  }
  const obsOf = (w) => [(w.blk[0] - w.hand[0]) * 10, (w.blk[1] - w.hand[1]) * 10, (w.goal[0] - w.blk[0]) * 10, (w.goal[1] - w.blk[1]) * 10, w.hv[0] / PUSH.MAX_V, w.hv[1] / PUSH.MAX_V];
  function pushStep(w, a) {
    const cl = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
    w.hv = [cl(a[0], -1, 1) * PUSH.MAX_V, cl(a[1], -1, 1) * PUSH.MAX_V];
    w.hand = [cl(w.hand[0] + w.hv[0] * PUSH.DT, PUSH.X[0], PUSH.X[1]), cl(w.hand[1] + w.hv[1] * PUSH.DT, PUSH.Y[0], PUSH.Y[1])];
    const d = [w.blk[0] - w.hand[0], w.blk[1] - w.hand[1]];
    const near = [cl(-d[0], -PUSH.HALF, PUSH.HALF), cl(-d[1], -PUSH.HALF, PUSH.HALF)], away = [-d[0] - near[0], -d[1] - near[1]];
    const dist = Math.hypot(...away);
    let n, ov;
    if (dist === 0) { const ax = Math.abs(d[0]) > Math.abs(d[1]) ? 0 : 1; n = [0, 0]; n[ax] = Math.sign(d[ax]); ov = PUSH.HAND_R; }
    else { n = [-away[0] / dist, -away[1] / dist]; ov = Math.max(0, PUSH.HAND_R - dist); }
    if (ov > 0) { w.blk = [w.blk[0] + n[0] * ov, w.blk[1] + n[1] * ov]; w.bv = [w.bv[0] + n[0] * ov / PUSH.DT * 0.5, w.bv[1] + n[1] * ov / PUSH.DT * 0.5]; }
    w.blk = [cl(w.blk[0] + w.bv[0] * PUSH.DT, PUSH.X[0], PUSH.X[1]), cl(w.blk[1] + w.bv[1] * PUSH.DT, PUSH.Y[0], PUSH.Y[1])];
    w.bv = [w.bv[0] * PUSH.FRICTION, w.bv[1] * PUSH.FRICTION];
    const gd = Math.hypot(w.goal[0] - w.blk[0], w.goal[1] - w.blk[1]);
    const rew = -gd * 10 - 0.2 * Math.max(0, Math.hypot(...d) - 0.06) + (gd < 0.015 ? 20 : 0);
    w.done = gd < 0.015; w.t++;
    return rew;
  }
  const NP = 6 * 16 + 16 + 16 * 2 + 2;
  function brainAct(th, o) {
    const h = new Array(16);
    for (let j = 0; j < 16; j++) { let s = th[96 + j]; for (let i = 0; i < 6; i++) s += o[i] * th[i * 16 + j]; h[j] = Math.tanh(s); }
    const out = [0, 0];
    for (let k = 0; k < 2; k++) { let s = th[112 + 32 + k]; for (let j = 0; j < 16; j++) s += h[j] * th[112 + j * 2 + k]; out[k] = Math.tanh(s); }
    return out;
  }
  WIDGETS.learning = (host) => {
    host.append(el("div", { class: "wtitle" }, "Try it: watch a brain learn to push"),
      el("div", { class: "wsub" }, "Top view of the table: the purple disc is the closed hand, the square the block, the ring the goal. Train tries 64 random brains, keeps the 10 best, breeds the next generation from them, and repeats."));
    const world = el("canvas", { width: 300, height: 240, class: "plot" }), curve = el("canvas", { width: 300, height: 240, class: "plot" });
    const out = el("div", { class: "wout" });
    host.append(el("div", { class: "wgrid" }, world, curve));
    let seed = 1;
    const rand = () => ((seed = (seed * 16807) % 2147483647) / 2147483647);
    const gauss = () => Math.sqrt(-2 * Math.log(rand() + 1e-12)) * Math.cos(6.283 * rand());
    let mean = new Array(NP).fill(0), std = new Array(NP).fill(0.5), hist = [], gen = 0, training = false, show = null;
    const drawWorld = (w) => {
      const g = world.getContext("2d"), W = world.width, H = world.height, S = W / 0.42;
      const P = (x, y) => [W / 2 - (y) * S, H - (x - 0.2) * S]; // x away from you (up), y to the left
      g.clearRect(0, 0, W, H);
      if (!w) return;
      g.strokeStyle = "#4fd1a5"; g.lineWidth = 2; g.beginPath(); g.arc(...P(...w.goal), 0.015 * S, 0, 7); g.stroke();
      g.fillStyle = "#d63b33"; const [bx, by] = P(...w.blk); g.fillRect(bx - PUSH.HALF * S, by - PUSH.HALF * S, 2 * PUSH.HALF * S, 2 * PUSH.HALF * S);
      g.fillStyle = "#9b87f5"; g.beginPath(); g.arc(...P(...w.hand), PUSH.HAND_R * S, 0, 7); g.fill();
    };
    const drawCurve = () => {
      const g = curve.getContext("2d"), W = curve.width, H = curve.height;
      g.clearRect(0, 0, W, H);
      g.strokeStyle = "#2a2a34"; g.lineWidth = 1;
      for (const v of [0, 50, 100]) { const y = H - 20 - v / 100 * (H - 40); g.beginPath(); g.moveTo(30, y); g.lineTo(W - 8, y); g.stroke(); g.fillStyle = "#8c8c99"; g.font = "11px system-ui"; g.fillText(`${v}%`, 2, y + 4); }
      g.fillText("generation →", W - 80, H - 4);
      if (!hist.length) return;
      g.strokeStyle = "#9b87f5"; g.lineWidth = 2; g.beginPath();
      hist.forEach((v, i) => { const x = 30 + (i / Math.max(40, hist.length - 1)) * (W - 40), y = H - 20 - v * (H - 40); i ? g.lineTo(x, y) : g.moveTo(x, y); });
      g.stroke();
    };
    const score = (th, worlds) => { let tot = 0, wins = 0; for (const w0 of worlds) { const w = JSON.parse(JSON.stringify(w0)); for (let t = 0; t < 120 && !w.done; t++) tot += pushStep(w, brainAct(th, obsOf(w))); wins += w.done; } return [tot / worlds.length, wins / worlds.length]; };
    async function train() {
      if (training) { training = false; return; }
      training = true; trainBtn.textContent = "Pause";
      while (training && gen < 80) {
        const worlds = Array.from({ length: 8 }, () => pushWorld(rand));
        const pop = Array.from({ length: 64 }, (_, k) => mean.map((m, i) => (k === 0 ? m : m + std[i] * gauss())));
        const scored = pop.map((th) => [score(th, worlds)[0], th]).sort((a, b) => b[0] - a[0]).slice(0, 10).map((x) => x[1]);
        mean = mean.map((_, i) => scored.reduce((s, th) => s + th[i], 0) / 10);
        std = std.map((_, i) => Math.sqrt(scored.reduce((s, th) => s + (th[i] - mean[i]) ** 2, 0) / 10) + 0.02 * (1 - gen / 80));
        const test = Array.from({ length: 24 }, () => pushWorld(rand));
        hist.push(score(mean, test)[1]); gen++;
        out.textContent = `generation ${gen}: the best guess pushes the block onto the goal in ${Math.round(hist[hist.length - 1] * 100)}% of 24 new tries`;
        drawCurve();
        await new Promise((r) => setTimeout(r, 0));
      }
      training = false; trainBtn.textContent = gen >= 80 ? "Trained ✓" : "Train";
    }
    function watch() {
      cancelAnimationFrame(show);
      const w = pushWorld(rand); let t = 0;
      const stepAnim = () => { if (w.done || t++ > 150) { drawWorld(w); out.textContent = w.done ? "✓ On the goal!" : "✗ Not this time"; return; } pushStep(w, brainAct(mean, obsOf(w))); drawWorld(w); show = requestAnimationFrame(stepAnim); };
      stepAnim();
    }
    const trainBtn = el("button", { class: "btn primary", onclick: train }, "Train");
    host.append(el("div", { class: "row" }, trainBtn, el("button", { class: "btn", onclick: watch }, "Watch the best brain push")), out);
    drawWorld(pushWorld(rand)); drawCurve();
  };

  // =============================================================== quizzes
  const QUIZ = {
    "01-robot-arm-basics": [
      ["Why does Yoru Arm need six joints?", ["To look like a real cobot", "To choose the hand's position (3 numbers) AND which way it points (3 numbers)", "One joint per object it can hold"], 1,
        "A hand in space has 6 degrees of freedom: x, y, z and roll, pitch, yaw. Fewer joints means some poses are impossible."],
      ["In base_link, which way does +x point?", ["Up", "To the left", "Forward, away from the robot"], 2, "x forward, y left, z up: the ROS convention."],
      ["What does roll = pitch = yaw = 0 mean for this arm?", ["The arm stands straight up", "The gripper points straight down", "Every joint is at zero"], 1,
        "The convention here is 'pointing down', which is how you pick things off a table."],
    ],
    "02-ros2-basics": [
      ["What's a ROS topic?", ["A named stream of messages anyone can publish or listen to", "A function you call and wait for", "A launch file"], 0, "Topics decouple publishers from subscribers."],
      ["Why can a real Arduino replace the simulated finger sensors without changing the grip code?", ["It runs Gazebo", "It publishes the same /gripper/flex topic", "It's faster"], 1, "Same topic, same message type: the listeners don't care who publishes."],
      ["'Where is the egg?' asked once, with one answer: topic or service?", ["Topic", "Service"], 1, "A question with one reply is a service (request → response)."],
    ],
    "03-forward-kinematics": [
      ["Forward kinematics turns…", ["a wanted hand pose into joint angles", "joint angles into the hand's pose", "camera pixels into points"], 1, "Forward: angles → pose. The reverse is inverse kinematics."],
      ["How is the hand's pose computed?", ["By multiplying a transform per joint, base to tip", "By a neural network", "By measuring it with the camera"], 0, "T_tool = T(offset1)·R(q1) · … · T(tool)."],
      ["With all joints at zero the hand is 0.977 m up. Turn only joint 1 by 90°. Where is the hand?", ["Still 0.977 m straight up", "0.977 m to the left", "On the table"], 0,
        "Joint 1 turns around the vertical axis the arm stands along: only the hand's yaw changes."],
    ],
    "04-inverse-kinematics": [
      ["Why does IK start its search from the arm's current angles?", ["It's faster to type", "To find the answer closest to where the arm is, so it doesn't flail or flip", "Because there's only one answer"], 1,
        "There can be several answers (forward, or turned round). Starting nearby picks the closest."],
      ["What does the damping λ in damped least squares prevent?", ["Huge steps near singular poses, like a stretched-out arm", "The arm moving too slowly", "Joint limits"], 0, "Near a singularity J Jᵀ is nearly not invertible; λ² I keeps the step sane."],
      ["IK reports 'out of reach: within 34.2 cm'. What happened?", ["A bug", "No set of angles puts the hand there: it's too far", "The camera lost the object"], 1, "The search got as close as it could, 34 cm short."],
    ],
    "05-controllers": [
      ["Why are the fingers force-controlled, not position-controlled?", ["Force control is faster", "So they stop when they meet the object and squeeze only as hard as asked", "Position control is more expensive"], 1,
        "Told 'close to 0 mm', a position-controlled gripper would crush an egg."],
      ["What does the arm's trajectory controller receive?", ["One target torque", "A list of joint angles, each with a time", "A camera picture"], 1, "A JointTrajectory: timed points it interpolates smoothly."],
      ["What does the integral term in grip_controller do?", ["Adds or removes a little force until the pad sensor reads the target", "Opens the hand", "Counts the objects"], 0, "It cancels friction so '3 N' really means 3 N on the object."],
    ],
    "06-touch": [
      ["Two pads each squeeze with 2 N, μ = 1. The heaviest thing they can hold weighs…", ["2 N (about 200 g)", "4 N (about 400 g)", "1 N (about 100 g)"], 1, "μ × (2 + 2) = 4 N ≈ 0.41 kg × 9.81."],
      ["Grip by touch starts gently and then…", ["squeezes as hard as it can", "squeezes 1.5× harder each time the object slips", "asks you"], 1, "1.5 → 2.25 → 3.4 N …, then carries with 30 % extra."],
      ["How does the arm estimate the weight of a soda can?", ["From the camera", "From the grip that slipped and the grip that held", "It's written on the can"], 1, "Held at F: weight < 2μF. Slipped at F′: weight > 2μF′."],
    ],
    "07-seeing": [
      ["A depth camera gives, for every pixel…", ["only the colour", "the colour and the distance", "the object's name"], 1, "Colour + depth: that's what makes 3D points possible."],
      ["How does Yoru Arm tell a round can from a square block from above?", ["Machine learning", "How much of its smallest surrounding circle the top fills", "By weight"], 1, "Round ≈ 100 %, square = 64 % (2/π)."],
      ["Why does the arm take a closer look at objects at the edge of the picture?", ["They're cut off, so their size and centre come out wrong", "The edge is blurry", "To show off"], 0, "A cut-off can looked like a 48 mm box and the fingers hit its rim."],
    ],
    "08-planning": [
      ["How is the arm modelled for collision checks?", ["Its full 3D meshes", "A chain of capsules (segments with a radius)", "One big box"], 1, "Capsules are quick to check: about 0.4 ms per pose."],
      ["RRT-Connect grows…", ["one tree from the start", "two trees, from the start and the goal, until they meet", "a grid of every pose"], 1, "Each new node pulls the other tree towards it."],
      ["After RRT finds a path, why shortcut it?", ["It's zig-zaggy: skip waypoints wherever the direct move is clear", "To make it longer", "To check for errors"], 0, "60 tries of 'is A→C clear? then drop B'."],
    ],
    "09-safety": [
      ["Yoru Arm's emergency stop is 'latching'. That means…", ["it un-stops after 5 seconds", "it stays stopped until a person releases it", "it only works once"], 1, "It never un-stops by itself."],
      ["During an emergency stop, the gripper…", ["drops what it's holding", "keeps its grip", "opens slowly"], 1, "A dropped object is a hazard too: freeze and keep holding."],
      ["On a real robot, what must the emergency stop do that software can't guarantee?", ["Cut motor power through a safety circuit", "Make a sound", "Save a log"], 0, "A hardware stop, independent of any program."],
    ],
  };
  function quiz(chapter, host) {
    const qs = QUIZ[chapter];
    if (!qs) return;
    const box = el("section", { class: "quiz" }, el("h2", {}, "Quiz"));
    const picks = qs.map(() => null);
    qs.forEach(([q, opts, ans, why], i) => {
      const item = el("div", { class: "qitem" }, el("div", { class: "qq" }, `${i + 1}. ${q}`));
      const fb = el("div", { class: "qfb" });
      opts.forEach((o, k) => item.appendChild(el("button", { class: "btn qopt", onclick: (e) => {
        picks[i] = k;
        item.querySelectorAll(".qopt").forEach((b) => b.classList.remove("right", "wrong"));
        e.target.classList.add(k === ans ? "right" : "wrong");
        fb.textContent = (k === ans ? "✓ Right. " : "✗ Not quite. ") + why;
        const score = picks.filter((p, j) => p === qs[j][2]).length;
        if (picks.every((p) => p !== null)) {
          store.set(`quiz.${chapter}`, `${score}/${qs.length}`);
          total.textContent = score === qs.length ? `All ${score} right: chapter done ✓` : `${score} of ${qs.length} right: try the others again`;
          nav();
        }
      } }, o)));
      item.appendChild(fb);
      box.appendChild(item);
    });
    const total = el("div", { class: "qtotal" });
    box.appendChild(total);
    host.appendChild(box);
  }

  QUIZ["10-real-world"] = [
    ["A robot's joints are each off by half a degree. Where does that hurt most?", ["At the base, near the joint", "At the hand: a small angle times a long arm is millimetres", "Nowhere: half a degree is nothing"], 1,
      "0.5° at the shoulder, with 0.6 m of arm after it, moves the hand about 5 mm."],
    ["Why does a close look with the wrist camera cancel joint errors?", ["The camera has a better lens up close", "The camera rides on the hand: it measures the object relative to the fingers, so the same error moves both", "It doesn't"], 1,
      "Eye-in-hand: what matters is the object's position relative to the hand, and that the camera measures directly."],
    ["Which error does a close look NOT fix?", ["Noisy depth pixels", "A camera mounted a few mm away from where the software thinks", "Joint zero marks"], 1,
      "A mis-placed camera is wrong in the same way from every pose: it needs calibrating."],
  ];
  QUIZ["11-learning"] = [
    ["What tells a learning robot what you want?", ["The reward (score)", "The neural network's size", "Gazebo"], 0, "The reward is the only description of the goal; the rest it works out."],
    ["Why practise in a simple 2D world instead of Gazebo?", ["It looks nicer", "Learning needs thousands of tries: the simple world does thousands a second", "Gazebo can't push"], 1, "Speed: a generation of 2,048 pushes takes a fraction of a second."],
    ["The brain works less well in Gazebo than in its practice world. That's called…", ["over-fitting the camera", "the sim-to-real gap", "a bug"], 1, "The practice world's physics isn't the real one; closing that gap is a big part of robot learning."],
  ];

  // =============================================================== challenges
  const TEMPLATE_FK = `// Two links: L1 = 0.30 m (shoulder to elbow), L2 = 0.25 m (elbow to hand).
// t1, t2 in radians. Return [x, y] of the hand.
function fk(t1, t2) {
  return [0, 0];
}`;
  const TEMPLATE_IK = `// Same arm (L1 = 0.30, L2 = 0.25). Return [t1, t2] that put the hand at (x, y).
// Hint: law of cosines for t2, then atan2. Any one of the two answers will do.
function ik(x, y) {
  return [0, 0];
}`;
  const CHALLENGES = [
    { id: "fk2", title: "Write forward kinematics", text: "Fill in fk(t1, t2) for a 2-link arm in a plane.", code: TEMPLATE_FK,
      check: (f) => { for (let k = 0; k < 40; k++) { const a = Math.random() * 6 - 3, b = Math.random() * 6 - 3, [x, y] = f.fk(a, b), [ex, ey] = fk2(a, b); if (Math.hypot(x - ex, y - ey) > 1e-6) return `fk(${a.toFixed(2)}, ${b.toFixed(2)}) gave [${x.toFixed(3)}, ${y.toFixed(3)}], expected [${ex.toFixed(3)}, ${ey.toFixed(3)}]`; } return null; } },
    { id: "ik2", title: "Write inverse kinematics", text: "Fill in ik(x, y): the hand must land within 1 mm, for any reachable point.", code: TEMPLATE_IK,
      check: (f) => { for (let k = 0; k < 40; k++) { const r = 0.08 + Math.random() * 0.45, a = Math.random() * 6.28, x = r * Math.cos(a), y = r * Math.sin(a); const [t1, t2] = f.ik(x, y), [hx, hy] = fk2(t1, t2); if (!(Math.hypot(hx - x, hy - y) < 0.001)) return `ik(${x.toFixed(3)}, ${y.toFixed(3)}) puts the hand at [${hx.toFixed(3)}, ${hy.toFixed(3)}]`; } return null; } },
    { id: "grip", title: "The lightest grip", text: "A 250 g jar, rubbery pads with μ = 0.6. What's the lightest grip per finger (in newtons) that still holds it? (Within 0.25 N above the true minimum.)", answer: true,
      check: (v) => { const min = 0.25 * 9.81 / (2 * 0.6); return v >= min - 0.005 && v <= min + 0.25 ? null : v < min ? "It would slip: friction can't carry the weight." : "That holds, but it's not the lightest: an egg would crack."; } },
    { id: "teleop_tower", title: "Stack three blocks by hand", text: "In the browser demo (Yoru Arm home page), stack the three wooden blocks using only the sliders and the Open / Close hand buttons. It notices when you've done it.", demo: true },
  ];
  function challenges(host) {
    host.innerHTML = "";
    host.appendChild(el("h1", {}, "Challenges"));
    host.appendChild(el("p", {}, "Small tasks that check your answer. Your progress stays in this browser."));
    for (const ch of CHALLENGES) {
      const done = store.get(`ch.${ch.id}`, "") === "done";
      const box = el("section", { class: "chal" + (done ? " done" : "") }, el("h2", {}, (done ? "✓ " : "") + ch.title), el("p", {}, ch.text));
      const msg = el("div", { class: "wout" });
      const ok = () => { store.set(`ch.${ch.id}`, "done"); box.classList.add("done"); box.querySelector("h2").textContent = "✓ " + ch.title; msg.textContent = "✓ Done! Well played."; nav(); };
      if (ch.code) {
        const ta = el("textarea", { class: "code", spellcheck: "false", rows: 9 });
        ta.value = store.get(`code.${ch.id}`, ch.code);
        ta.oninput = () => store.set(`code.${ch.id}`, ta.value);
        box.append(ta, el("button", { class: "btn primary", onclick: () => {
          try {
            const f = new Function(`${ta.value}\nreturn { fk: typeof fk === "function" ? fk : null, ik: typeof ik === "function" ? ik : null };`)();
            const bad = ch.check(f);
            if (bad) msg.textContent = "✗ " + bad; else ok();
          } catch (e) { msg.textContent = "✗ Error: " + e.message; }
        } }, "Check"), el("button", { class: "btn", onclick: () => { ta.value = ch.code; store.set(`code.${ch.id}`, ch.code); } }, "Start again"));
      } else if (ch.answer) {
        const inp = el("input", { type: "number", step: "0.01", class: "num", "aria-label": "Your answer in newtons" });
        box.append(inp, el("span", {}, " N "), el("button", { class: "btn primary", onclick: () => { const bad = ch.check(+inp.value); if (bad) msg.textContent = "✗ " + bad; else ok(); } }, "Check"));
      } else if (ch.demo) {
        box.append(el("a", { class: "btn primary", href: "index.html" }, "Open the demo"));
        if (done) msg.textContent = "✓ Done!";
      }
      box.appendChild(msg);
      host.appendChild(box);
    }
  }

  // =============================================================== pages
  function nav() {
    const box = $("toc");
    box.innerHTML = "";
    for (const [file, title] of CHAPTERS) {
      const sc = store.get(`quiz.${file}`, ""), full = sc && sc.split("/")[0] === sc.split("/")[1];
      const a = el("a", { href: `#${file}`, class: location.hash.slice(1) === file || (!location.hash && file === "README") ? "on" : "" }, title);
      if (sc) a.appendChild(el("span", { class: "badge" + (full ? " full" : "") }, full ? "✓" : sc));
      box.appendChild(a);
    }
    const n = CHALLENGES.filter((c) => store.get(`ch.${c.id}`, "") === "done").length;
    const a = el("a", { href: "#challenges", class: location.hash === "#challenges" ? "on" : "" }, "Challenges");
    a.appendChild(el("span", { class: "badge" + (n === CHALLENGES.length ? " full" : "") }, `${n}/${CHALLENGES.length}`));
    box.appendChild(a);
  }
  async function show() {
    const page = location.hash.slice(1) || "README", body = $("lesson");
    nav();
    if (page === "challenges") { challenges(body); window.scrollTo(0, 0); return; }
    if (!CHAPTERS.some(([f]) => f === page)) return;
    body.innerHTML = '<p class="muted">Loading…</p>';
    const md = await fetch(`lessons/${page}.md`).then((r) => (r.ok ? r.text() : Promise.reject(r.status))).catch(() => null);
    if (md === null) { body.innerHTML = '<p class="muted">Couldn\'t load this chapter.</p>'; return; }
    body.innerHTML = render(md);
    for (const w of body.querySelectorAll(".widget")) if (WIDGETS[w.dataset.widget]) WIDGETS[w.dataset.widget](w);
    quiz(page, body);
    const i = CHAPTERS.findIndex(([f]) => f === page);
    const pager = el("div", { class: "pager" });
    if (i > 0) pager.appendChild(el("a", { class: "btn", href: `#${CHAPTERS[i - 1][0]}` }, `← ${CHAPTERS[i - 1][1]}`));
    pager.appendChild(el("span", { class: "sp" }));
    if (i < CHAPTERS.length - 1) pager.appendChild(el("a", { class: "btn primary", href: `#${CHAPTERS[i + 1][0]}` }, `${CHAPTERS[i + 1][1]} →`));
    else pager.appendChild(el("a", { class: "btn primary", href: "#challenges" }, "Challenges →"));
    body.appendChild(pager);
    window.scrollTo(0, 0);
  }
  window.addEventListener("hashchange", show);
  show();
  window.YoruLearn = { render, fk2, QUIZ, CHALLENGES };
})();
