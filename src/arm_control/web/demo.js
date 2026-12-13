/*
 * Yoru Arm, browser demo: the real arm model and kinematics (kin.js), in a
 * lightweight pretend world, so anyone can try it from a link, no install.
 *
 * What's simplified compared with the full version (ROS 2 + Gazebo):
 *   no physics: an object sticks to the fingers when they close round it,
 *   and settles on whatever is under it when they open. No camera, no
 *   force sensors, no collision checking: the arm travels above things.
 */
(function () {
  "use strict";
  const { Viewer3D, jointMap } = Arm;
  const $ = (id) => document.getElementById(id);
  const JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"];
  const TRAY = [0.08, 0.36], TRAY_FLOOR = 0.006;
  const TRAY_SPOTS = [[-0.06, -0.06], [0.06, -0.06], [-0.06, 0.06], [0.06, 0.06]];
  const ZONES = { red: -0.25, green: -0.12, blue: 0.01, other: 0.14 }, ZONE_X = [0.21, 0.13];
  const OPEN = 0.04, MAX_GRIP = 0.074;
  const THEME = { bg: [0.09, 0.09, 0.114], grid: [0.2, 0.2, 0.25], ghost: [0.61, 0.53, 0.96], bad: [0.95, 0.4, 0.48] };

  let viewer, scene = [], objects = [], q = null, finger = OPEN, held = null, busy = false, cancelled = false;
  let autoUsed = false; // a button did the work (for the "stack by hand" challenge)

  // ------------------------------------------------------------ world
  const height = (o) => o.height;
  const toolPose = () => Kin.toolPose(q);
  function render() {
    viewer.set({
      joints: jointMap(JOINTS, q.map((v) => v * 180 / Math.PI), finger),
      objects: objects.map((o) => ({ name: o.name, x: o.x, y: o.y, z: o.z, q: [0, 0, Math.sin(o.yaw / 2), Math.cos(o.yaw / 2)] })),
      zones: Object.entries(ZONES).flatMap(([c, y]) => ZONE_X.map((x) => ({ color: c, x, y }))),
    });
    const p = toolPose();
    $("pose").textContent = `hand at ${(p.x * 100).toFixed(0)}, ${(p.y * 100).toFixed(0)}, ${(p.z * 100).toFixed(0)} cm · ` +
      (held ? `holding the ${held.o.label}` : finger < OPEN - 0.002 ? "hand closed" : "hand open");
  }
  function followHand() { // a held object moves with the hand
    if (!held) return;
    const p = toolPose();
    held.o.x = p.x; held.o.y = p.y; held.o.z = p.z - held.off + held.o.height / 2;
    held.o.yaw = p.yaw + held.dyaw;
  }
  function supportAt(x, y, skip) { // what something put down at (x, y) comes to rest on
    let s = Math.abs(x - TRAY[0]) < 0.115 && Math.abs(y - TRAY[1]) < 0.115 ? TRAY_FLOOR : 0;
    for (const o of objects) {
      if (o === skip || o === (held && held.o)) continue;
      const r = o.shape === "box" ? Math.min(o.size[0], o.size[1]) / 2 : o.size[0];
      if (Math.hypot(o.x - x, o.y - y) < r + 0.01) s = Math.max(s, o.z + o.height / 2);
    }
    return s;
  }
  const topOf = (o) => o.z + o.height / 2;

  // ------------------------------------------------------------ motion
  const frame = () => new Promise((r) => requestAnimationFrame(r));
  function check() { if (cancelled) throw new Error("stopped"); }
  const ease = (t) => t * t * (3 - 2 * t);
  async function moveJoints(target, speed = 1.2) {
    const q0 = [...q], d = Math.max(...target.map((v, i) => Math.abs(v - q0[i])));
    const secs = Math.max(0.4, d / speed), t0 = performance.now();
    for (;;) {
      check();
      const t = Math.min(1, (performance.now() - t0) / 1000 / secs);
      q = q0.map((v, i) => v + (target[i] - v) * ease(t));
      followHand(); render();
      if (t >= 1) return;
      await frame();
    }
  }
  async function moveLine(x, y, z, yaw, speed = 0.14) { // the hand along a straight line, pointing down
    const p0 = toolPose(), dyaw = ((yaw - p0.yaw + 3 * Math.PI) % (2 * Math.PI)) - Math.PI;
    const dist = Math.hypot(x - p0.x, y - p0.y, z - p0.z), secs = Math.max(0.35, dist / speed, Math.abs(dyaw) / 1.5);
    const t0 = performance.now();
    for (;;) {
      check();
      const t = Math.min(1, (performance.now() - t0) / 1000 / secs), e = ease(t);
      const r = Kin.solve(p0.x + (x - p0.x) * e, p0.y + (y - p0.y) * e, p0.z + (z - p0.z) * e, 0, 0, p0.yaw + dyaw * e, q);
      if (!r.ok) throw new Error(`can't reach there: ${r.message}`);
      q = r.q; followHand(); render();
      if (t >= 1) return;
      await frame();
    }
  }
  async function moveFingers(to, secs = 0.5) {
    const f0 = finger, t0 = performance.now();
    for (;;) {
      check();
      const t = Math.min(1, (performance.now() - t0) / 1000 / secs);
      finger = f0 + (to - f0) * ease(t); render();
      if (t >= 1) return;
      await frame();
    }
  }
  const safeZ = () => Math.min(0.3, Math.max(0.16, Math.max(...objects.map(topOf)) + (held ? held.off : 0) + 0.05));
  function reachHeight(x, y, want, min, yaw) { // highest z <= want where the hand reaches (x, y) pointing down
    for (let z = want; z > min; z -= 0.01) if (Kin.solve(x, y, z, 0, 0, yaw, q).ok) return z;
    return min;
  }
  async function travel(x, y, zEnd, yaw = 0) { // up, across, down: never sweeping through things
    const p = toolPose();
    // as high as needed to clear everything, but no higher than the arm can reach at both ends
    const z = Math.min(reachHeight(p.x, p.y, safeZ(), p.z, p.yaw), reachHeight(x, y, safeZ(), zEnd, yaw));
    if (p.z < z - 0.01) await moveLine(p.x, p.y, z, p.yaw);
    if (Math.hypot(x - p.x, y - p.y) > 0.005) {
      const r = Kin.solve(x, y, z, 0, 0, yaw, q);
      if (!r.ok) throw new Error(`can't reach (${(x * 100).toFixed(0)}, ${(y * 100).toFixed(0)}) cm`);
      await moveJoints(r.q);
    }
    await moveLine(x, y, zEnd, yaw);
  }

  // ------------------------------------------------------------ skills
  function gripYaw(o) {
    if (o.shape !== "box") return 0;
    const narrowAcrossY = o.size[0] >= o.size[1]; // fingers close along the hand's y axis
    let yaw = o.yaw + (narrowAcrossY ? 0 : Math.PI / 2);
    yaw = ((yaw + Math.PI / 2) % Math.PI + Math.PI) % Math.PI - Math.PI / 2; // either way round will do
    return yaw;
  }
  async function pick(o) {
    if (held) throw new Error(`already holding the ${held.o.label}`);
    const width = o.shape === "box" ? Math.min(o.size[0], o.size[1]) : 2 * o.size[0];
    if (width > MAX_GRIP) throw new Error(`the ${o.label} is ${Math.round(width * 1000)} mm wide: the hand opens to 74`);
    if (objects.some((x) => x !== o && Math.hypot(x.x - o.x, x.y - o.y) < 0.03 && x.z > o.z)) throw new Error(`something is on top of the ${o.label}`);
    const top = topOf(o), bottom = o.z - o.height / 2, yaw = gripYaw(o);
    const z = Math.max(bottom + 0.026, top - 0.028);
    note(`Picking up the ${o.label}`);
    await moveFingers(OPEN, 0.3);
    await travel(o.x, o.y, Math.max(top + 0.06, z + 0.04), yaw);
    await moveLine(o.x, o.y, z, yaw, 0.08);
    await moveFingers(Math.max(0, width / 2 - 0.001), 0.6);
    held = { o, off: z - bottom, dyaw: o.yaw - toolPose().yaw, from: [o.x, o.y] };
    await moveLine(o.x, o.y, Math.max(top + 0.06, z + 0.06), yaw, 0.08);
  }
  async function place(x, y) {
    if (!held) throw new Error("not holding anything");
    const o = held.o, s = supportAt(x, y, o), yaw = toolPose().yaw;
    note(`Putting the ${o.label} down`);
    await travel(x, y, s + held.off + 0.01, yaw);
    await moveLine(x, y, s + held.off + 0.001, yaw, 0.05);
    o.z = s + o.height / 2;
    const h = held;
    held = null;
    await moveFingers(Math.min(OPEN, finger + 0.008), 0.25);
    await moveLine(x, y, s + h.off + 0.07, yaw, 0.1);
    await moveFingers(OPEN, 0.3);
    return h;
  }
  let trayUsed = [null, null, null, null];
  async function toTray() {
    const i = trayUsed.indexOf(null);
    if (i < 0) throw new Error("the tray is full");
    const name = held.o.name;
    await place(TRAY[0] + TRAY_SPOTS[i][0], TRAY[1] + TRAY_SPOTS[i][1]);
    trayUsed[i] = name;
  }
  const inTray = (o) => Math.abs(o.x - TRAY[0]) < 0.115 && Math.abs(o.y - TRAY[1]) < 0.115;
  const colourGroup = (o) => {
    const [r, g, b] = o.color, mx = Math.max(r, g, b);
    if (mx - Math.min(r, g, b) < 0.25) return "other";
    return r === mx ? (g > 0.6 * r ? "other" : "red") : g === mx ? "green" : "blue";
  };
  const home = () => moveJoints(Kin.home());

  // ------------------------------------------------------------ tasks
  async function run(name, fn, auto = true) {
    if (busy) return toast("Wait until it has finished (or press Stop)");
    busy = true; cancelled = false;
    if (auto) autoUsed = true;
    $("taskbar").hidden = false; $("tasktext").textContent = name;
    refreshButtons();
    try { await fn(); note("Done"); toast(`${name}: done`); }
    catch (e) { toast(e.message === "stopped" ? "Stopped" : e.message); }
    finally { busy = false; $("taskbar").hidden = true; refreshButtons(); renderCards(); }
  }
  function note(t) { $("tasktext").textContent = t; }
  const byName = (n) => objects.find((o) => o.name === n);
  const tasks = {
    tray: (o) => run(`Put the ${o.label} in the tray`, async () => { await pick(o); await toTray(); await home(); }),
    pick: (o) => run(`Pick up the ${o.label}`, () => pick(o)),
    putBack: () => run("Put it back", async () => { await place(...held.from); await home(); }),
    trayHeld: () => run("Put it in the tray", async () => { await toTray(); await home(); }),
    open: () => run("Open the hand", async () => {
      if (held) { const p = toolPose(), h = held; held = null; h.o.z = supportAt(p.x, p.y, h.o) + h.o.height / 2; }
      await moveFingers(OPEN, 0.3);
      checkHandTower();
    }, false),
    tidy: () => run("Tidy up", async () => {
      for (const o of [...objects].sort((a, b) => topOf(b) - topOf(a))) {
        if (inTray(o) || trayUsed.indexOf(null) < 0) continue;
        const w = o.shape === "box" ? Math.min(o.size[0], o.size[1]) : 2 * o.size[0];
        if (w > MAX_GRIP) continue;
        await pick(o); await toTray();
      }
      await home();
    }),
    sort: () => run("Sort by colour", async () => {
      const used = {};
      for (const o of objects) {
        if (inTray(o)) continue;
        const g = colourGroup(o), slots = ZONE_X.map((x) => [x, ZONES[g]]).filter(([x, y]) => !used[`${x},${y}`]);
        if (!slots.length) continue;
        await pick(o); await place(...slots[0]); used[`${slots[0][0]},${slots[0][1]}`] = 1;
      }
      await home();
    }),
    tower: () => run("Build a tower", async () => {
      const blocks = objects.filter((o) => /block/.test(o.name) && !inTray(o));
      if (blocks.length < 2) throw new Error("I need at least two wooden blocks on the table");
      const [base, ...rest] = blocks;
      for (const b of rest) { await pick(b); await place(base.x, base.y); }
      await home();
    }),
    home: () => run("Home", home, false),
    reset: () => { if (busy) return; resetWorld(); render(); renderCards(); toast("Table reset"); },
    move: (o, p) => run(`Move the ${o.label}`, async () => {
      await pick(o);
      if (Math.abs(p.x - TRAY[0]) < 0.12 && Math.abs(p.y - TRAY[1]) < 0.12) await toTray(); else await place(p.x, p.y);
      await home();
    }),
  };

  // ------------------------------------------------------------ teleop
  const sliders = { x: [0.15, 0.5, 0.35], y: [-0.35, 0.35, 0], z: [0.03, 0.4, 0.25], yaw: [-90, 90, 0] };
  function teleop() {
    if (busy) return;
    const v = Object.fromEntries(Object.keys(sliders).map((k) => [k, +$(`s-${k}`).value]));
    for (const k of Object.keys(sliders)) $(`v-${k}`).textContent = k === "yaw" ? `${v[k]}°` : `${Math.round(v[k] * 100)} cm`;
    const r = Kin.solve(v.x, v.y, v.z, 0, 0, v.yaw * Math.PI / 180, q);
    $("tmsg").textContent = r.ok ? `IK: ${r.iterations} step(s) to an exact answer` : r.message;
    $("tmsg").className = r.ok ? "msg" : "msg bad";
    if (r.ok) { q = r.q; followHand(); render(); }
  }

  // ------------------------------------------------------------ UI
  function toast(text) {
    const t = document.createElement("div");
    t.className = "toast"; t.textContent = text;
    $("toasts").appendChild(t);
    setTimeout(() => t.remove(), 3500);
  }
  function refreshButtons() {
    document.querySelectorAll("[data-busy]").forEach((b) => (b.disabled = busy));
    $("holdbar").hidden = !held || busy;
    if (held) $("holdtext").textContent = `Holding the ${held.o.label}`;
  }
  function renderCards() {
    const box = $("cards");
    box.innerHTML = "";
    for (const o of objects) {
      const c = document.createElement("div");
      c.className = "card";
      const sw = document.createElement("i");
      sw.style.background = `rgb(${o.color.map((v) => Math.round(v * 255)).join(",")})`;
      const nm = document.createElement("span");
      nm.className = "nm"; nm.textContent = o.label;
      if (inTray(o)) { const t = document.createElement("small"); t.textContent = " in the tray"; nm.appendChild(t); }
      const tray = document.createElement("button");
      tray.className = "btn primary"; tray.textContent = "Tray"; tray.dataset.busy = 1;
      tray.onclick = () => tasks.tray(o);
      tray.hidden = inTray(o);
      const pk = document.createElement("button");
      pk.className = "btn"; pk.textContent = "Pick up"; pk.dataset.busy = 1;
      pk.onclick = () => tasks.pick(o);
      c.append(sw, nm, tray, pk);
      box.appendChild(c);
    }
    refreshButtons();
  }
  function checkHandTower() { // challenge: three blocks stacked using only the sliders and the hand buttons
    const b = objects.filter((o) => /block/.test(o.name)).sort((a, c) => a.z - c.z);
    if (b.length < 3 || autoUsed) return;
    const stacked = b.every((o, i) => Math.hypot(o.x - b[0].x, o.y - b[0].y) < 0.02 && Math.abs(o.z - (0.02 + 0.04 * i)) < 0.006);
    if (stacked && localStorage.getItem("yoru.learn.ch.teleop_tower") !== "done") {
      localStorage.setItem("yoru.learn.ch.teleop_tower", "done");
      toast("🏆 Challenge done: you stacked three blocks by hand!");
    }
  }
  function resetWorld() {
    autoUsed = false;
    objects = scene.map((o) => ({ ...o, z: o.height / 2 }));
    held = null; finger = OPEN; trayUsed = [null, null, null, null];
    q = Kin.home();
  }

  async function main() {
    const get = (u) => fetch(u).then((r) => r.json());
    scene = await get("data/scene.json");
    viewer = new Viewer3D($("c3d"), THEME);
    await viewer.load({ robot: () => get("data/robot.json"), scene: async () => scene });
    viewer.view.dist = 1.6;
    viewer.onDropObject = (o, p) => { const ob = byName(o.name); if (ob) tasks.move(ob, p); };
    resetWorld(); render(); renderCards();
    for (const [k, [lo, hi, v]] of Object.entries(sliders)) {
      const s = $(`s-${k}`);
      Object.assign(s, { min: lo, max: hi, step: k === "yaw" ? 1 : 0.005, value: v });
      s.oninput = teleop;
      $(`v-${k}`).textContent = k === "yaw" ? `${v}°` : `${Math.round(v * 100)} cm`;
    }
    $("b-tidy").onclick = tasks.tidy; $("b-sort").onclick = tasks.sort; $("b-tower").onclick = tasks.tower;
    $("b-home").onclick = tasks.home; $("b-reset").onclick = tasks.reset;
    $("h-tray").onclick = tasks.trayHeld; $("h-back").onclick = tasks.putBack; $("h-drop").onclick = tasks.open;
    $("t-open").onclick = () => tasks.open();
    const grab = async () => { // close: grab whatever is between the fingers
      if (busy || held) return;
      const p = toolPose();
      const o = objects.find((o) => Math.hypot(o.x - p.x, o.y - p.y) < 0.02 && p.z > o.z - o.height / 2 && p.z < topOf(o) + 0.01);
      if (!o) { await moveFingers(0, 0.5); toast("Closed on nothing: move the hand around an object first"); return; }
      const w = o.shape === "box" ? Math.min(o.size[0], o.size[1]) : 2 * o.size[0];
      await moveFingers(w / 2 - 0.001, 0.5);
      held = { o, off: p.z - (o.z - o.height / 2), dyaw: o.yaw - p.yaw, from: [o.x, o.y] };
      refreshButtons();
    };
    $("t-close").onclick = grab;
    // tilt to steer (phones): tip the phone, the hand moves that way
    let tiltOn = null, tiltZero = null;
    const tv = { x: 0, y: 0 };
    $("b-tilt").hidden = !("ontouchstart" in window) || typeof DeviceOrientationEvent === "undefined";
    $("b-tilt").onclick = async () => {
      if (tiltOn) { window.removeEventListener("deviceorientation", tiltOn); tiltOn = null; tv.x = tv.y = 0; $("b-tilt").textContent = "📱 Tilt to steer"; return; }
      if (DeviceOrientationEvent.requestPermission && (await DeviceOrientationEvent.requestPermission().catch(() => "denied")) !== "granted") return toast("Motion sensors not allowed");
      tiltZero = null;
      tiltOn = (e) => {
        if (e.beta === null) return;
        if (!tiltZero) tiltZero = { b: e.beta, g: e.gamma };
        const f = (deg) => { const a = Math.max(-1, Math.min(1, deg / 25)); return Math.abs(a) < 0.15 ? 0 : a; };
        tv.x = f(-(e.beta - tiltZero.b)); tv.y = f(-(e.gamma - tiltZero.g));
      };
      window.addEventListener("deviceorientation", tiltOn);
      $("b-tilt").textContent = "Stop tilt (hold the phone flat to stay still)";
    };
    setInterval(() => {
      if (!tiltOn || busy || (!tv.x && !tv.y)) return;
      const p = toolPose(), r = Kin.solve(p.x + tv.x * 0.12 / 15, p.y + tv.y * 0.12 / 15, p.z, 0, 0, p.yaw, q);
      if (r.ok) { q = r.q; followHand(); render(); }
    }, 66);
    // hand control (webcam): the arm follows your hand, pinch to grip
    let handOn = false;
    const handStatus = (t) => ($("handstatus").textContent = t);
    $("b-hand").onclick = async () => {
      if (handOn) { handOn = false; YoruHand.stop(); $("handbox").hidden = true; $("b-hand").textContent = "✋ Hand control"; return; }
      handOn = true; $("handbox").hidden = false; $("b-hand").textContent = "Stop hand control";
      const ok = await YoruHand.start({
        video: $("handvideo"), overlay: $("handoverlay"), onStatus: handStatus,
        onTarget: (t) => {
          if (!handOn || busy) return;
          const r = Kin.solve(t.x, t.y, t.z, 0, 0, t.yaw, q);
          if (r.ok) { q = r.q; followHand(); render(); }
        },
        onGrip: (closed) => { if (handOn && !busy) closed ? grab() : tasks.open(); },
      });
      if (!ok) { handOn = false; $("b-hand").textContent = "✋ Hand control"; }
    };
    $("taskstop").onclick = () => (cancelled = true);
    $("b-cinema").onclick = () => {
      const on = document.body.classList.toggle("showoff");
      $("b-cinema").textContent = on ? "Leave show-off mode" : "🎬 Show-off mode";
      setTimeout(() => viewer.resize(), 50);
      viewer.setCinema(on);
    };
    $("loading").hidden = true;
  }
  main().catch((e) => { $("loading").textContent = `Couldn't load the demo: ${e.message}`; });
})();
