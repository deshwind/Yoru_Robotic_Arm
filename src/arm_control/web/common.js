/*
 * Yoru Arm shared code: talks to the web_control node and draws the robot
 * in WebGL. No libraries, no build step. Everything hangs off window.Arm.
 *
 * The 3D view is built from /api/robot (the URDF, parsed by web_control) and
 * the same meshes Gazebo uses (/meshes/*.json, made by make_meshes.py), so
 * what you see here matches the simulation.
 */
(function () {
  "use strict";

  const D2R = Math.PI / 180;
  const R2D = 180 / Math.PI;

  // ---------------------------------------------------------------- API ----
  async function getJSON(url, opts) {
    const res = await fetch(url, opts);
    const body = await res.json().catch(() => ({}));
    if (!res.ok && body.ok === undefined) body.ok = false;
    return body;
  }
  const post = (url, body) => getJSON(url, { method: "POST", body: JSON.stringify(body || {}) });

  const api = {
    state: () => getJSON("/api/state"),
    topics: () => getJSON("/api/topics"),
    robot: () => getJSON("/api/robot"),
    pose: (p) => post("/api/pose", p),
    joints: (positions, speed) => post("/api/joints", { positions, speed }),
    gripper: (body) => post("/api/gripper", body),
    home: () => post("/api/home"),
    stop: () => post("/api/stop"),
    resetBlocks: () => post("/api/reset_blocks"),
    scene: () => getJSON("/api/scene"),
    sceneKinds: () => getJSON("/api/scene/kinds"),
    get: (path) => getJSON(path),
    chat: (after) => getJSON(`/api/chat?after=${after}`),
    chatSend: (text) => post("/api/chat", { text }),
    chatStop: () => post("/api/chat/stop"),
    chatReset: () => post("/api/chat/reset"),
    chatKey: (key, remember = true) => post("/api/chat/key", { key, remember }),
    chatForgetKey: () => post("/api/chat/key/forget"),
    activity: (after) => getJSON(`/api/activity?after=${after}`),
    inspect: (u, v, view) => post("/api/inspect", { u, v, view }),
    skill: (body) => post("/api/skill", body),
    estopRelease: () => post("/api/estop/release"),
    post,
    demo: (action) => post("/api/demo", { action }),
  };

  /** Poll /api/state forever; cb(state | null on error). */
  function poll(cb, ms = 100) {
    let alive = true;
    (async function loop() {
      while (alive) {
        const t0 = performance.now();
        try {
          cb(await api.state());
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

  // -------------------------------------------------------- 4x4 matrices ----
  // Column-major Float32Arrays, like WebGL expects.
  const M = {
    ident() {
      const m = new Float32Array(16);
      m[0] = m[5] = m[10] = m[15] = 1;
      return m;
    },
    mul(a, b) {
      const o = new Float32Array(16);
      for (let c = 0; c < 4; c++)
        for (let r = 0; r < 4; r++) {
          let s = 0;
          for (let k = 0; k < 4; k++) s += a[k * 4 + r] * b[c * 4 + k];
          o[c * 4 + r] = s;
        }
      return o;
    },
    fromR(R, t = [0, 0, 0]) { // R: row-major 3x3 array of arrays
      const m = M.ident();
      for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) m[c * 4 + r] = R[r][c];
      m[12] = t[0]; m[13] = t[1]; m[14] = t[2];
      return m;
    },
    translate(t) { return M.fromR([[1, 0, 0], [0, 1, 0], [0, 0, 1]], t); },
    scale(s) {
      const m = M.ident();
      m[0] = s[0]; m[5] = s[1]; m[10] = s[2];
      return m;
    },
    axisAngle(a, ang) {
      const [x, y, z] = a, c = Math.cos(ang), s = Math.sin(ang), C = 1 - c;
      return M.fromR([
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
      ]);
    },
    rpy([r, p, y]) { // URDF convention: R = Rz(y) Ry(p) Rx(r)
      return M.mul(M.axisAngle([0, 0, 1], y), M.mul(M.axisAngle([0, 1, 0], p), M.axisAngle([1, 0, 0], r)));
    },
    quat([x, y, z, w]) {
      return M.fromR([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
      ]);
    },
    perspective(fovy, aspect, near, far) {
      const f = 1 / Math.tan(fovy / 2), m = new Float32Array(16);
      m[0] = f / aspect; m[5] = f;
      m[10] = (far + near) / (near - far); m[11] = -1;
      m[14] = (2 * far * near) / (near - far);
      return m;
    },
    invert(m) { // general 4x4 inverse (column-major), from the cofactor expansion
      const a = m, o = new Float32Array(16);
      const b00 = a[0] * a[5] - a[1] * a[4], b01 = a[0] * a[6] - a[2] * a[4], b02 = a[0] * a[7] - a[3] * a[4];
      const b03 = a[1] * a[6] - a[2] * a[5], b04 = a[1] * a[7] - a[3] * a[5], b05 = a[2] * a[7] - a[3] * a[6];
      const b06 = a[8] * a[13] - a[9] * a[12], b07 = a[8] * a[14] - a[10] * a[12], b08 = a[8] * a[15] - a[11] * a[12];
      const b09 = a[9] * a[14] - a[10] * a[13], b10 = a[9] * a[15] - a[11] * a[13], b11 = a[10] * a[15] - a[11] * a[14];
      const det = b00 * b11 - b01 * b10 + b02 * b09 + b03 * b08 - b04 * b07 + b05 * b06;
      if (!det) return null;
      const d = 1 / det;
      o[0] = (a[5] * b11 - a[6] * b10 + a[7] * b09) * d; o[1] = (a[2] * b10 - a[1] * b11 - a[3] * b09) * d;
      o[2] = (a[13] * b05 - a[14] * b04 + a[15] * b03) * d; o[3] = (a[10] * b04 - a[9] * b05 - a[11] * b03) * d;
      o[4] = (a[6] * b08 - a[4] * b11 - a[7] * b07) * d; o[5] = (a[0] * b11 - a[2] * b08 + a[3] * b07) * d;
      o[6] = (a[14] * b02 - a[12] * b05 - a[15] * b01) * d; o[7] = (a[8] * b05 - a[10] * b02 + a[11] * b01) * d;
      o[8] = (a[4] * b10 - a[5] * b08 + a[7] * b06) * d; o[9] = (a[1] * b08 - a[0] * b10 - a[3] * b06) * d;
      o[10] = (a[12] * b04 - a[13] * b02 + a[15] * b00) * d; o[11] = (a[9] * b02 - a[8] * b04 - a[11] * b00) * d;
      o[12] = (a[5] * b07 - a[4] * b09 - a[6] * b06) * d; o[13] = (a[0] * b09 - a[1] * b07 + a[2] * b06) * d;
      o[14] = (a[13] * b01 - a[12] * b03 - a[14] * b00) * d; o[15] = (a[8] * b03 - a[9] * b01 + a[10] * b00) * d;
      return o;
    },
    lookAt(eye, at, up) {
      const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
      const norm = (v) => { const l = Math.hypot(...v) || 1; return v.map((x) => x / l); };
      const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
      const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
      const z = norm(sub(eye, at)), x = norm(cross(up, z)), y = cross(z, x);
      const m = M.ident();
      m[0] = x[0]; m[4] = x[1]; m[8] = x[2];
      m[1] = y[0]; m[5] = y[1]; m[9] = y[2];
      m[2] = z[0]; m[6] = z[1]; m[10] = z[2];
      m[12] = -dot(x, eye); m[13] = -dot(y, eye); m[14] = -dot(z, eye);
      return m;
    },
  };

  // ---------------------------------------------------------- primitives ----
  function boxMesh() { // unit cube centred on the origin
    const P = [], N = [], I = [];
    const faces = [
      [[1, 0, 0], [[1, -1, -1], [1, 1, -1], [1, 1, 1], [1, -1, 1]]],
      [[-1, 0, 0], [[-1, 1, -1], [-1, -1, -1], [-1, -1, 1], [-1, 1, 1]]],
      [[0, 1, 0], [[1, 1, -1], [-1, 1, -1], [-1, 1, 1], [1, 1, 1]]],
      [[0, -1, 0], [[-1, -1, -1], [1, -1, -1], [1, -1, 1], [-1, -1, 1]]],
      [[0, 0, 1], [[-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]]],
      [[0, 0, -1], [[-1, 1, -1], [1, 1, -1], [1, -1, -1], [-1, -1, -1]]],
    ];
    for (const [n, quad] of faces) {
      const b = P.length / 3;
      for (const v of quad) { P.push(v[0] / 2, v[1] / 2, v[2] / 2); N.push(...n); }
      I.push(b, b + 1, b + 2, b, b + 2, b + 3);
    }
    return { positions: P, normals: N, indices: I };
  }

  function cylinderMesh(seg = 32) { // radius 1, length 1 along Z, centred
    const P = [], N = [], I = [];
    for (let i = 0; i <= seg; i++) {
      const a = (i / seg) * 2 * Math.PI, c = Math.cos(a), s = Math.sin(a);
      P.push(c, s, -0.5, c, s, 0.5);
      N.push(c, s, 0, c, s, 0);
      if (i < seg) { const b = i * 2; I.push(b, b + 2, b + 3, b, b + 3, b + 1); }
    }
    for (const z of [-0.5, 0.5]) {
      const ctr = P.length / 3;
      P.push(0, 0, z); N.push(0, 0, Math.sign(z));
      for (let i = 0; i <= seg; i++) {
        const a = (i / seg) * 2 * Math.PI;
        P.push(Math.cos(a), Math.sin(a), z); N.push(0, 0, Math.sign(z));
        if (i < seg) z > 0 ? I.push(ctr, ctr + 1 + i, ctr + 2 + i) : I.push(ctr, ctr + 2 + i, ctr + 1 + i);
      }
    }
    return { positions: P, normals: N, indices: I };
  }

  // ------------------------------------------------------------- viewer ----
  const VS = `
    attribute vec3 aPos; attribute vec3 aNor;
    uniform mat4 uModel; uniform mat4 uVP;
    varying vec3 vNor; varying vec3 vWorld;
    void main() {
      vec4 w = uModel * vec4(aPos, 1.0);
      vWorld = w.xyz;
      vNor = (uModel * vec4(aNor, 0.0)).xyz;
      gl_Position = uVP * w;
    }`;
  const FS = `
    precision mediump float;
    uniform vec4 uColor; uniform vec3 uLight; uniform vec3 uEye; uniform float uUnlit;
    varying vec3 vNor; varying vec3 vWorld;
    void main() {
      if (uUnlit > 0.5) { gl_FragColor = uColor; return; }
      vec3 n = normalize(vNor);
      vec3 v = normalize(uEye - vWorld);
      if (dot(n, v) < 0.0) n = -n;
      // studio lighting: a key light, a soft fill from the other side, sky-and-floor
      // ambient (brighter from above), a rim of light round the edges, and highlights
      float key = max(dot(n, uLight), 0.0);
      float fill = max(dot(n, normalize(vec3(-0.5, 0.6, 0.35))), 0.0);
      float hemi = 0.5 + 0.5 * n.z;
      vec3 ambient = mix(vec3(0.50, 0.47, 0.45), vec3(0.92, 0.95, 1.0), hemi) * 0.36;
      float rim = pow(1.0 - max(dot(n, v), 0.0), 3.0) * 0.28;
      vec3 h = normalize(uLight + v);
      float spec = pow(max(dot(n, h), 0.0), 64.0) * 0.26;
      vec3 c = uColor.rgb * (ambient + 0.6 * key + 0.15 * fill) + spec + rim * vec3(0.78, 0.82, 1.0);
      gl_FragColor = vec4(c, uColor.a);
    }`;

  /**
   * WebGL view of the robot + blocks. Drag = orbit, Shift/right-drag = pan, wheel = zoom.
   * theme: {bg, grid, ghost, bad} colours as [r, g, b] 0..1
   */
  class Viewer3D {
    constructor(canvas, theme) {
      this.c = canvas;
      this.t = theme;
      const gl = (this.gl = canvas.getContext("webgl", { antialias: true, stencil: true, preserveDrawingBuffer: true }));
      this.shadows = true; // soft shadows on the table (see draw)
      if (!gl) throw new Error("WebGL not available");
      const sh = (type, src) => {
        const s = gl.createShader(type);
        gl.shaderSource(s, src);
        gl.compileShader(s);
        if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
        return s;
      };
      const prog = (this.prog = gl.createProgram());
      gl.attachShader(prog, sh(gl.VERTEX_SHADER, VS));
      gl.attachShader(prog, sh(gl.FRAGMENT_SHADER, FS));
      gl.linkProgram(prog);
      this.loc = {};
      for (const n of ["aPos", "aNor"]) this.loc[n] = gl.getAttribLocation(prog, n);
      for (const n of ["uModel", "uVP", "uColor", "uLight", "uEye", "uUnlit"]) this.loc[n] = gl.getUniformLocation(prog, n);
      this.box = this.upload(boxMesh());
      this.cyl = this.upload(cylinderMesh());
      this.grid = this.makeGrid();
      this.meshes = {}; // url -> [{buf, color}]
      this.robot = null;
      this.state = { joints: {}, ghost: null, ghostBad: false, objects: [], baseT: M.translate([0, 0, 0.75]) };
      this.scene = {}; // object name -> shape spec from /api/scene
      this.view = { az: -0.75, el: 0.42, dist: 1.9, target: [0.2, 0, 0.82] };
      this.home = { ...this.view, target: [...this.view.target] };
      this.attachMouse();
      new ResizeObserver(() => this.resize()).observe(canvas);
      this.resize();
    }

    upload(m) {
      const gl = this.gl;
      const mk = (data, target, T) => { const b = gl.createBuffer(); gl.bindBuffer(target, b); gl.bufferData(target, new T(data), gl.STATIC_DRAW); return b; };
      return {
        pos: mk(m.positions, gl.ARRAY_BUFFER, Float32Array),
        nor: mk(m.normals, gl.ARRAY_BUFFER, Float32Array),
        idx: mk(m.indices, gl.ELEMENT_ARRAY_BUFFER, Uint16Array),
        count: m.indices.length,
      };
    }

    makeGrid() {
      const P = [];
      for (let i = -15; i <= 15; i++) {
        const v = i * 0.1;
        P.push(v, -1.5, 0, v, 1.5, 0, -1.5, v, 0, 1.5, v, 0);
      }
      const gl = this.gl;
      const pos = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, pos); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(P), gl.STATIC_DRAW);
      const nor = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, nor); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(P.length), gl.STATIC_DRAW);
      return { pos, nor, count: P.length / 3 };
    }

    /**
     * Fetch the robot description and its meshes (retries until web_control has them).
     * src: where from; defaults to the live server. The online demo passes static files.
     */
    async load(src = api) {
      let robot;
      for (;;) {
        robot = await src.robot().catch(() => null);
        if (robot && robot.joints) break;
        await new Promise((r) => setTimeout(r, 1000));
      }
      const urls = new Set();
      for (const vis of Object.values(robot.links)) for (const v of vis) if (v.mesh) urls.add(v.mesh);
      const scene = await src.scene().catch(() => []);
      for (const o of Array.isArray(scene) ? scene : []) {
        this.scene[o.name] = o;
        if (o.mesh) urls.add(o.mesh);
      }
      await Promise.all([...urls].map(async (u) => {
        const parts = await (await fetch(u)).json();
        this.meshes[u] = parts.map((p) => ({ buf: this.upload(p), color: p.color }));
      }));
      const children = new Set(robot.joints.map((j) => j.child));
      robot.root = Object.keys(robot.links).find((l) => !children.has(l)) || "world";
      robot.byParent = {};
      for (const j of robot.joints) (robot.byParent[j.parent] = robot.byParent[j.parent] || []).push(j);
      this.robot = robot;
      this.state.baseT = this.linkPoses({}).base_link || this.state.baseT;
      this.draw();
    }

    /** Forward kinematics over the URDF tree: {jointName: value} -> {link: 4x4}. */
    linkPoses(values) {
      const out = {}, r = this.robot;
      const walk = (link, T) => {
        out[link] = T;
        for (const j of r.byParent[link] || []) {
          let Tj = M.mul(T, M.mul(M.translate(j.xyz), M.rpy(j.rpy)));
          const q = values[j.name] || 0;
          if (j.type === "revolute" || j.type === "continuous") Tj = M.mul(Tj, M.axisAngle(j.axis, q));
          else if (j.type === "prismatic") Tj = M.mul(Tj, M.translate(j.axis.map((a) => a * q)));
          walk(j.child, Tj);
        }
      };
      walk(r.root, M.ident());
      return out;
    }

    set(s) {
      Object.assign(this.state, s);
      this.draw();
    }

    attachMouse() {
      const c = this.c;
      let drag = null;
      c.style.touchAction = "none";
      c.addEventListener("pointerdown", (e) => {
        drag = { x: e.clientX, y: e.clientY, view: { ...this.view, target: [...this.view.target] }, pan: e.shiftKey || e.button === 2 };
        // pressing on an object (left button) drags the OBJECT, not the view
        if (e.button === 0 && !e.shiftKey && this.onDropObject) drag.obj = this.pickObject(e.clientX, e.clientY);
        c.setPointerCapture(e.pointerId);
      });
      // a click (not a drag) on the view: let the page decide what to do with it
      c.addEventListener("pointerup", (e) => {
        const moved = drag ? Math.hypot(e.clientX - drag.x, e.clientY - drag.y) : 0;
        if (drag && drag.obj && moved >= 6 && this.state.dropMarker) this.onDropObject(drag.obj, this.state.dropMarker);
        else if (drag && moved < 5 && e.button === 0 && this.onClick) this.onClick(e.clientX, e.clientY);
        if (this.state.dropMarker) { this.state.dropMarker = null; this.draw(); }
      });
      c.addEventListener("contextmenu", (e) => e.preventDefault());
      c.addEventListener("pointermove", (e) => {
        if (!drag) return;
        if (drag.obj) { // dragging an object: show where it would go
          this.state.dropMarker = this.tableAt(e.clientX, e.clientY);
          this.draw();
          return;
        }
        const dx = e.clientX - drag.x, dy = e.clientY - drag.y, v = drag.view;
        if (drag.pan) {
          const k = v.dist * 0.0012, s = Math.sin(v.az), co = Math.cos(v.az);
          this.view.target = [v.target[0] + (dx * s + dy * co * Math.sin(v.el)) * k,
                              v.target[1] + (-dx * co + dy * s * Math.sin(v.el)) * k,
                              v.target[2] + dy * Math.cos(v.el) * k];
        } else {
          this.view.az = v.az - dx * 0.008;
          this.view.el = Math.max(-0.2, Math.min(1.5, v.el + dy * 0.008));
        }
        this.draw();
      });
      c.addEventListener("pointerup", () => (drag = null));
      c.addEventListener("wheel", (e) => {
        e.preventDefault();
        this.view.dist = Math.max(0.4, Math.min(6, this.view.dist * Math.exp(e.deltaY * 0.001)));
        this.draw();
      }, { passive: false });
    }

    setTheme(theme) {
      this.t = theme;
      this.draw();
    }

    /** World point -> [x, y] in CSS pixels relative to the canvas (or null if behind the camera). */
    project(p) {
      if (!this.VP) return null;
      const m = this.VP, x = p[0], y = p[1], z = p[2];
      const cx = m[0] * x + m[4] * y + m[8] * z + m[12];
      const cy = m[1] * x + m[5] * y + m[9] * z + m[13];
      const cw = m[3] * x + m[7] * y + m[11] * z + m[15];
      if (cw <= 0) return null;
      const r = this.c.getBoundingClientRect();
      return [(cx / cw * 0.5 + 0.5) * r.width, (0.5 - cy / cw * 0.5) * r.height];
    }

    /** Table-top point (base_link x, y) under a screen position, or null. */
    tableAt(clientX, clientY) {
      if (!this.VP) return null;
      const inv = M.invert(this.VP);
      if (!inv) return null;
      const r = this.c.getBoundingClientRect();
      const nx = ((clientX - r.left) / r.width) * 2 - 1, ny = 1 - ((clientY - r.top) / r.height) * 2;
      const un = (z) => {
        const v = [nx, ny, z, 1], o = [0, 0, 0, 0];
        for (let i = 0; i < 4; i++) for (let k = 0; k < 4; k++) o[i] += inv[k * 4 + i] * v[k];
        return [o[0] / o[3], o[1] / o[3], o[2] / o[3]];
      };
      const a = un(-1), b = un(1), tz = this.state.baseT[14];
      if (Math.abs(b[2] - a[2]) < 1e-9) return null;
      const t = (tz - a[2]) / (b[2] - a[2]);
      if (t < 0) return null;
      return { x: a[0] + t * (b[0] - a[0]) - this.state.baseT[12], y: a[1] + t * (b[1] - a[1]) - this.state.baseT[13] };
    }

    /** The objects changed (scene editor): new shapes, and any meshes not loaded yet. */
    async setScene(list) {
      const scene = {};
      for (const o of list) scene[o.name] = o;
      await Promise.all(list.filter((o) => o.mesh && !this.meshes[o.mesh]).map(async (o) => {
        const parts = await (await fetch(o.mesh)).json();
        this.meshes[o.mesh] = parts.map((p) => ({ buf: this.upload(p), color: p.color }));
      }));
      this.scene = scene;
    }

    /** The table object under a click, or null. Picks the nearest object centre on screen. */
    pickObject(clientX, clientY, maxPx = 45) {
      const r = this.c.getBoundingClientRect(), base = this.state.baseT;
      let best = null, bestD = maxPx;
      for (const o of this.state.objects || []) {
        const spec = this.scene[o.name];
        if (!spec) continue;
        const w = [base[12] + o.x, base[13] + o.y, base[14] + o.z];
        const s = this.project(w);
        if (!s) continue;
        const d = Math.hypot(s[0] - (clientX - r.left), s[1] - (clientY - r.top));
        if (d < bestD) { best = o; bestD = d; }
      }
      return best;
    }

    resetView() {
      this.view = { ...this.home, target: [...this.home.target] };
      this.draw();
    }

    resize() {
      const dpr = window.devicePixelRatio || 1, r = this.c.getBoundingClientRect();
      this.c.width = Math.max(1, Math.round(r.width * dpr));
      this.c.height = Math.max(1, Math.round(r.height * dpr));
      this.draw();
    }

    drawBuf(buf, model, color, alpha = 1, mode) {
      const gl = this.gl, L = this.loc;
      gl.bindBuffer(gl.ARRAY_BUFFER, buf.pos);
      gl.vertexAttribPointer(L.aPos, 3, gl.FLOAT, false, 0, 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, buf.nor);
      gl.vertexAttribPointer(L.aNor, 3, gl.FLOAT, false, 0, 0);
      if (this._shadow) { // shadow pass: squash onto the table along the light, draw as soft dark
        model = M.mul(this._shadow, model);
        color = [0, 0, 0];
        alpha = 0.24;
      }
      gl.uniformMatrix4fv(L.uModel, false, model);
      gl.uniform4f(L.uColor, color[0], color[1], color[2], alpha);
      if (mode !== undefined) return gl.drawArrays(mode, 0, buf.count);
      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, buf.idx);
      gl.drawElements(gl.TRIANGLES, buf.count, gl.UNSIGNED_SHORT, 0);
    }

    drawRobot(values, tint, alpha, skip = () => false) {
      const poses = this.linkPoses(values);
      for (const [link, visuals] of Object.entries(this.robot.links)) {
        if (skip(link)) continue;
        for (const v of visuals) {
          const T = M.mul(poses[link], M.mul(M.translate(v.xyz), M.rpy(v.rpy)));
          if (v.mesh && this.meshes[v.mesh]) {
            for (const p of this.meshes[v.mesh]) this.drawBuf(p.buf, T, tint || p.color, alpha);
          } else if (v.box) {
            this.drawBuf(this.box, M.mul(T, M.scale(v.box)), tint || [0.7, 0.7, 0.7], alpha);
          } else if (v.cylinder) {
            const [r, l] = v.cylinder;
            this.drawBuf(this.cyl, M.mul(T, M.scale([r, r, l])), tint || [0.7, 0.7, 0.7], alpha);
          }
        }
      }
    }

    /**
     * Shadows: every part of the arm and every object, flattened onto the table
     * top along the light's direction and drawn see-through dark. The stencil
     * buffer lets each pixel darken only once, so overlapping shadows don't
     * get darker where they cross.
     */
    drawShadows(s, l) {
      const gl = this.gl, h = s.baseT[14] + 0.0008; // the table top (+ a hair, so it doesn't flicker)
      const S = M.ident(); // column-major: p' = p - l (p.z - h) / l.z
      S[8] = -l[0] / l[2]; S[9] = -l[1] / l[2]; S[10] = 0;
      S[12] = (l[0] / l[2]) * h; S[13] = (l[1] / l[2]) * h; S[14] = h;
      gl.enable(gl.STENCIL_TEST);
      gl.clearStencil(0);
      gl.clear(gl.STENCIL_BUFFER_BIT);
      gl.stencilFunc(gl.EQUAL, 0, 0xff);
      gl.stencilOp(gl.KEEP, gl.KEEP, gl.INCR);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);
      gl.uniform1f(this.loc.uUnlit, 1);
      this._shadow = S;
      this.drawRobot(s.joints, null, 1, (link) => link === "table" || link === "world");
      for (const o of s.objects || []) if (this.scene[o.name] && !this.scene[o.name].flat) this.drawObject(o, this.scene[o.name], 1);
      this._shadow = null;
      gl.uniform1f(this.loc.uUnlit, 0);
      gl.depthMask(true);
      gl.disable(gl.BLEND);
      gl.disable(gl.STENCIL_TEST);
    }

    /** Cinematic camera: a slow, smooth orbit round the arm (for recording videos). */
    setCinema(on) {
      cancelAnimationFrame(this._cinema);
      this._cinema = null;
      if (!on) return;
      const start = performance.now(), az0 = this.view.az, d0 = this.view.dist;
      const loop = () => {
        const t = (performance.now() - start) / 1000;
        this.view.az = az0 + t * 0.16;
        this.view.el = 0.36 + 0.07 * Math.sin(t * 0.27);
        this.view.dist = d0 * (1 + 0.06 * Math.sin(t * 0.19));
        this.draw();
        this._cinema = requestAnimationFrame(loop);
      };
      loop();
    }

    /** One object on the table (pose from Gazebo = its centre; meshes are authored from their base). */
    drawObject(o, spec, alpha) {
      const T = M.mul(this.state.baseT, M.mul(M.translate([o.x, o.y, o.z]), M.quat(o.q)));
      const tint = o.broken ? [0.3, 0.26, 0.26] : null;
      if (spec.mesh && this.meshes[spec.mesh]) {
        const Tm = M.mul(T, M.translate([0, 0, -spec.height / 2]));
        for (const p of this.meshes[spec.mesh]) this.drawBuf(p.buf, Tm, tint || p.color, alpha);
      } else if (spec.shape === "box") {
        this.drawBuf(this.box, M.mul(T, M.scale(spec.size)), tint || spec.color, alpha);
      } else {
        const [r, h] = spec.size;
        this.drawBuf(this.cyl, M.mul(T, M.scale([r, r, h])), tint || spec.color, alpha);
      }
    }

    draw() {
      const gl = this.gl, L = this.loc, t = this.t, v = this.view;
      if (!gl) return;
      gl.viewport(0, 0, this.c.width, this.c.height);
      gl.clearColor(t.bg[0], t.bg[1], t.bg[2], 1);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      gl.enable(gl.DEPTH_TEST);
      gl.useProgram(this.prog);
      gl.enableVertexAttribArray(L.aPos);
      gl.enableVertexAttribArray(L.aNor);
      const eye = [
        v.target[0] + v.dist * Math.cos(v.el) * Math.cos(v.az),
        v.target[1] + v.dist * Math.cos(v.el) * Math.sin(v.az),
        v.target[2] + v.dist * Math.sin(v.el),
      ];
      const VP = M.mul(M.perspective(38 * D2R, this.c.width / this.c.height, 0.02, 30), M.lookAt(eye, v.target, [0, 0, 1]));
      gl.uniformMatrix4fv(L.uVP, false, VP);
      this.VP = VP;
      gl.uniform3fv(L.uEye, eye);
      const lt = [0.35, -0.45, 0.82], ll = Math.hypot(...lt);
      gl.uniform3f(L.uLight, lt[0] / ll, lt[1] / ll, lt[2] / ll);

      gl.uniform1f(L.uUnlit, 1);
      this.drawBuf(this.grid, M.ident(), t.grid, 1, gl.LINES);
      gl.uniform1f(L.uUnlit, 0);
      if (!this.robot) return;

      const s = this.state;
      this.drawRobot(s.joints, null, 1);
      const seeThrough = [];
      for (const o of s.objects || []) {
        const spec = this.scene[o.name];
        if (!spec) continue;
        if (spec.alpha < 1) { seeThrough.push(o); continue; }
        this.drawObject(o, spec, 1);
      }
      if (this.shadows) this.drawShadows(s, lt.map((c) => c / ll));
      const ZONE = { red: [0.9, 0.25, 0.2], green: [0.25, 0.75, 0.35], blue: [0.25, 0.45, 0.95], other: [0.6, 0.6, 0.65] };
      // ink: what the marker drew on the pad (thin dark strips just above the paper)
      for (const st of s.ink || []) {
        for (let i = 1; i < st.length; i++) {
          const [x0, y0] = st[i - 1], [x1, y1] = st[i], len = Math.hypot(x1 - x0, y1 - y0);
          if (len < 1e-4) continue;
          const T = M.mul(M.translate([(x0 + x1) / 2, (y0 + y1) / 2, (s.inkZ || 0.003) + 0.0004]),
            M.mul(M.axisAngle([0, 0, 1], Math.atan2(y1 - y0, x1 - x0)), M.scale([len + 0.0022, 0.0022, 0.0006])));
          this.drawBuf(this.box, M.mul(s.baseT, T), [0.1, 0.13, 0.32], 1);
        }
      }
      const flow = s.pour && s.pour.flowing ? s.pour : null;
      if (seeThrough.length || (s.zones && s.zones.length) || s.dropMarker || flow) {
        gl.enable(gl.BLEND);
        gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
        gl.depthMask(false);
        for (const z of s.zones || []) // sorting areas: flat coloured squares on the table
          this.drawBuf(this.box, M.mul(s.baseT, M.mul(M.translate([z.x, z.y, 0.0025]), M.scale([0.07, 0.07, 0.002]))), ZONE[z.color] || ZONE.other, 0.35);
        for (const o of seeThrough) this.drawObject(o, this.scene[o.name], this.scene[o.name].alpha + 0.15);
        if (s.dropMarker)
          this.drawBuf(this.cyl, M.mul(s.baseT, M.mul(M.translate([s.dropMarker.x, s.dropMarker.y, 0.002]), M.scale([0.035, 0.035, 0.004]))), t.ghost, 0.7);
        if (flow) { // pouring: drops falling from the cup's open top (just for show: the cups are empty)
          const [mx, my, mz] = flow.mouth, fall = Math.max(0.01, mz - flow.floor), now = performance.now() / 1000;
          for (let i = 0; i < 18; i++) {
            const k = (now * 1.6 + i / 18) % 1, z = mz - k * k * fall; // speeding up as it falls
            const wob = 0.004 * Math.sin(i * 2.3 + now * 7);
            this.drawBuf(this.cyl, M.mul(s.baseT, M.mul(M.translate([mx + wob, my + wob * 0.6, z]), M.scale([0.0045, 0.0045, 0.012]))), [0.35, 0.62, 0.95], 0.75);
          }
          this.drawBuf(this.cyl, M.mul(s.baseT, M.mul(M.translate([mx, my, flow.floor + 0.001]), M.scale([0.03, 0.03, 0.002]))), [0.35, 0.62, 0.95], 0.35);
          if (!this._pourAnim) this._pourAnim = requestAnimationFrame(() => { this._pourAnim = null; this.draw(); });
        }
        gl.depthMask(true);
        gl.disable(gl.BLEND);
      }
      if (s.ghost) {
        // see-through copy of the arm at the target joint angles
        gl.enable(gl.BLEND);
        gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
        gl.depthMask(false);
        this.drawRobot({ ...s.joints, ...s.ghost }, s.ghostBad ? t.bad : t.ghost, 0.28,
          (l) => l === "table" || l === "world" || l === "base_link");
        gl.depthMask(true);
        gl.disable(gl.BLEND);
      }
    }
  }

  const fmt = (v, digits = 1) => (v === null || v === undefined || isNaN(v) ? "--" : Number(v).toFixed(digits));

  /** {joint1: rad, ...} from the degree list in /api/state (+ finger position in metres). */
  function jointMap(names, degs, fingers) {
    const m = {};
    if (degs) names.forEach((n, i) => (m[n] = degs[i] * D2R));
    if (fingers !== undefined && fingers !== null) m.left_finger_joint = m.right_finger_joint = fingers;
    return m;
  }

  window.Arm = { api, poll, streamer, Viewer3D, M, fmt, jointMap, D2R, R2D };
})();
