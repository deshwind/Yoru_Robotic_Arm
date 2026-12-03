/*
 * Shared by both web UIs: talks to the web_control node and draws the arm.
 * No libraries, no build step. Everything hangs off window.Arm.
 */
(function () {
  "use strict";

  const D2R = Math.PI / 180;
  const R2D = 180 / Math.PI;

  // Defaults; replaced by the real numbers from /api/state on first poll.
  let GEOM = { base_height: 0.05, turret_height: 0.1, L1: 0.25, L2: 0.2, wrist_len: 0.05, gripper_len: 0.05 };

  // ---------------------------------------------------------------- API ----
  async function getJSON(url, opts) {
    const res = await fetch(url, opts);
    const body = await res.json().catch(() => ({}));
    if (!res.ok && body.ok === undefined) body.ok = false;
    return body;
  }

  const api = {
    state: () => getJSON("/api/state"),
    topics: () => getJSON("/api/topics"),
    pose: (p) => getJSON("/api/pose", { method: "POST", body: JSON.stringify(p) }),
    joints: (positions, speed) =>
      getJSON("/api/joints", { method: "POST", body: JSON.stringify({ positions, speed }) }),
    stop: () => getJSON("/api/stop", { method: "POST", body: "{}" }),
  };

  /** Poll /api/state forever; cb(state | null on error). */
  function poll(cb, ms = 100) {
    let alive = true;
    (async function loop() {
      while (alive) {
        const t0 = performance.now();
        try {
          const s = await api.state();
          if (s.geometry) GEOM = s.geometry;
          cb(s);
        } catch (e) {
          cb(null);
        }
        await new Promise((r) => setTimeout(r, Math.max(0, ms - (performance.now() - t0))));
      }
    })();
    return () => (alive = false);
  }

  /**
   * Streams the LATEST value only: while a request is in flight, newer values
   * overwrite each other, so dragging a slider never queues up a backlog.
   */
  function streamer(send, minGapMs = 80, onResult = () => {}) {
    let pending = null, busy = false, last = 0;
    async function pump() {
      if (busy || pending === null) return;
      const wait = minGapMs - (performance.now() - last);
      if (wait > 0) return void setTimeout(pump, wait);
      const v = pending;
      pending = null;
      busy = true;
      last = performance.now();
      try {
        onResult(await send(v), v);
      } catch (e) {
        onResult({ ok: false, message: "web_control not reachable" }, v);
      }
      busy = false;
      pump();
    }
    return (v) => {
      pending = v;
      pump();
    };
  }

  // --------------------------------------------------------- kinematics ----
  /** Joint angles (DEGREES) -> 3D points of the arm + gripper frame. */
  function chain(qDeg) {
    const [q1, q2, q3, q4, q5] = qDeg.map((v) => v * D2R);
    const G = GEOM;
    const a2 = q2, a3 = q2 + q3, a4 = q2 + q3 + q4;
    const rz = [[0, 0], [0, G.base_height], [0, G.base_height + G.turret_height]];
    const step = (len, a) => {
      const [r, z] = rz[rz.length - 1];
      rz.push([r + len * Math.sin(a), z + len * Math.cos(a)]);
    };
    step(G.L1, a2); // elbow
    step(G.L2, a3); // wrist pitch
    step(G.wrist_len, a4); // wrist roll
    step(G.gripper_len, a4); // tool0
    const c = Math.cos(q1), s = Math.sin(q1);
    const pts = rz.map(([r, z]) => [r * c, r * s, z]);
    // gripper frame: d = approach axis, side/up = rotated by roll
    const d = [Math.sin(a4) * c, Math.sin(a4) * s, Math.cos(a4)];
    const u = [-s, c, 0];
    const v = cross(d, u);
    const side = add(scale(u, Math.cos(q5)), scale(v, Math.sin(q5)));
    const up = cross(d, side);
    return { pts, d, side, up };
  }

  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const scale = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

  // ------------------------------------------------------------- viewer ----
  /**
   * Minimal orthographic 3D view on a <canvas>. Drag to orbit, wheel to zoom.
   * theme: {bg, grid, link, linkEdge, joint, gripper, ghost, bad, x, y, z, text}
   */
  class Viewer {
    constructor(canvas, theme) {
      this.c = canvas;
      this.ctx = canvas.getContext("2d");
      this.t = theme;
      this.az = -0.65;
      this.el = 0.42;
      this.zoom = 1;
      this.q = null;
      this.ghost = null;
      this.ghostBad = false;
      let drag = null;
      canvas.style.touchAction = "none";
      canvas.addEventListener("pointerdown", (e) => {
        drag = { x: e.clientX, y: e.clientY, az: this.az, el: this.el };
        canvas.setPointerCapture(e.pointerId);
      });
      canvas.addEventListener("pointermove", (e) => {
        if (!drag) return;
        this.az = drag.az - (e.clientX - drag.x) * 0.008;
        this.el = Math.max(-0.1, Math.min(1.5, drag.el + (e.clientY - drag.y) * 0.008));
        this.draw();
      });
      canvas.addEventListener("pointerup", () => (drag = null));
      canvas.addEventListener("wheel", (e) => {
        e.preventDefault();
        this.zoom = Math.max(0.4, Math.min(3, this.zoom * Math.exp(-e.deltaY * 0.001)));
        this.draw();
      }, { passive: false });
      new ResizeObserver(() => this.resize()).observe(canvas);
      this.resize();
    }

    resize() {
      const dpr = window.devicePixelRatio || 1;
      const r = this.c.getBoundingClientRect();
      this.w = r.width;
      this.h = r.height;
      this.c.width = Math.round(r.width * dpr);
      this.c.height = Math.round(r.height * dpr);
      this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      this.draw();
    }

    set(q, ghost, ghostBad) {
      this.q = q;
      this.ghost = ghost || null;
      this.ghostBad = !!ghostBad;
      this.draw();
    }

    P(p) {
      const ca = Math.cos(this.az), sa = Math.sin(this.az);
      const ce = Math.cos(this.el), se = Math.sin(this.el);
      const x1 = p[0] * ca - p[1] * sa;
      const depth = p[0] * sa + p[1] * ca;
      const z = p[2] - 0.22;
      const k = Math.min(this.w, this.h) * 1.25 * this.zoom;
      return [this.w / 2 + x1 * k, this.h * 0.55 - (z * ce + depth * se) * k];
    }

    line(a, b, color, width, dash) {
      const ctx = this.ctx, A = this.P(a), B = this.P(b);
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      ctx.setLineDash(dash || []);
      ctx.beginPath();
      ctx.moveTo(A[0], A[1]);
      ctx.lineTo(B[0], B[1]);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    dot(p, r, fill, stroke) {
      const ctx = this.ctx, A = this.P(p);
      ctx.beginPath();
      ctx.arc(A[0], A[1], r, 0, Math.PI * 2);
      ctx.fillStyle = fill;
      ctx.fill();
      if (stroke) {
        ctx.strokeStyle = stroke;
        ctx.lineWidth = 1.5;
        ctx.stroke();
      }
    }

    drawArm(q, ghost) {
      const t = this.t;
      const { pts, d, side, up } = chain(q);
      const k = Math.min(this.w, this.h) / 420 * this.zoom;
      const linkColor = ghost ? (this.ghostBad ? t.bad : t.ghost) : t.link;
      const dash = ghost ? [6, 5] : null;
      const widths = [22, 14, 12, 10, 7, 4];
      if (!ghost) {
        // base plate
        this.ctx.fillStyle = t.linkEdge;
        this.ctx.beginPath();
        for (let i = 0; i <= 32; i++) {
          const a = (i / 32) * Math.PI * 2;
          const A = this.P([0.07 * Math.cos(a), 0.07 * Math.sin(a), 0]);
          i ? this.ctx.lineTo(A[0], A[1]) : this.ctx.moveTo(A[0], A[1]);
        }
        this.ctx.fill();
      }
      for (let i = 0; i < 5; i++) {
        if (!ghost) this.line(pts[i], pts[i + 1], t.linkEdge, (widths[i] + 3) * k);
        this.line(pts[i], pts[i + 1], linkColor, (ghost ? 2 : widths[i]) * k, dash);
      }
      // gripper: palm across `side`, two fingers along the approach axis
      const roll = pts[5], tip = pts[6];
      const g = (p, s) => add(p, scale(side, s));
      const gc = ghost ? linkColor : t.gripper;
      const gw = (ghost ? 2 : 4) * k;
      this.line(g(roll, -0.025), g(roll, 0.025), gc, gw, dash);
      this.line(g(roll, -0.025), g(tip, -0.014), gc, gw, dash);
      this.line(g(roll, 0.025), g(tip, 0.014), gc, gw, dash);
      if (!ghost) {
        for (let i = 1; i <= 5; i++) this.dot(pts[i], 4.5 * k, t.joint, t.linkEdge);
        // tool frame: approach (z, blue), side (y, green), up (x, red)
        const L = 0.07;
        this.line(tip, add(tip, scale(d, L)), t.z, 2.5);
        this.line(tip, add(tip, scale(side, L)), t.y, 2.5);
        this.line(tip, add(tip, scale(up, L)), t.x, 2.5);
      }
    }

    draw() {
      const ctx = this.ctx, t = this.t;
      if (!this.w) return;
      ctx.fillStyle = t.bg;
      ctx.fillRect(0, 0, this.w, this.h);
      for (let i = -5; i <= 5; i++) {
        const v = i * 0.1, strong = i === 0;
        this.line([v, -0.5, 0], [v, 0.5, 0], t.grid, strong ? 1.2 : 0.7);
        this.line([-0.5, v, 0], [0.5, v, 0], t.grid, strong ? 1.2 : 0.7);
      }
      this.line([0, 0, 0], [0.12, 0, 0], t.x, 2);
      this.line([0, 0, 0], [0, 0.12, 0], t.y, 2);
      if (this.ghost) this.drawArm(this.ghost, true);
      if (this.q) this.drawArm(this.q, false);
      else {
        ctx.fillStyle = t.text;
        ctx.font = "13px system-ui, sans-serif";
        ctx.textAlign = "center";
        ctx.fillText("waiting for /joint_states...", this.w / 2, this.h / 2);
      }
    }
  }

  const fmt = (v, digits = 1) => (v === null || v === undefined || isNaN(v) ? "--" : Number(v).toFixed(digits));

  window.Arm = { api, poll, streamer, chain, Viewer, fmt, D2R, R2D };
})();
