/*
 * Yoru Arm: ways to control the arm without chatting.
 *
 *   Objects tab   a card for everything the camera saw, with one-tap actions
 *   Routines tab  build step-by-step routines, run them, save them (in this browser)
 *   Voice         fixed spoken commands ("pick up the egg", "tidy up"); no AI
 *   Game pad      sticks move the gripper, triggers grip/open, B = emergency stop
 *   Settings      switch each of these (and the AI assistant tab) on or off
 *
 * Every action is sent to web_control as a "task" (POST /api/task), the same
 * way for all of them, so they all show the same progress bar and obey Stop.
 * Uses globals from index.html: api, $, esc, toast, store, last, stop, stream,
 * sceneInfo, nice, setSpeak, speakOn.
 */
(function () {
  "use strict";

  // ============================================================ helpers ====
  const GRIPS = { touch: "by touch", 2.5: "gently", 6: "normally", 12: "firmly" };
  const gripWord = (g) => GRIPS[g] || `${g} N`;
  const labels = () => Object.values(sceneInfo).map((o) => o.label).filter(Boolean);
  const busy = () => last && (last.busy || last.estop);

  async function runTask(name, steps) {
    if (last && last.estop) { toast("warn", "Emergency stop is on. Press Release first."); return false; }
    const r = await api.post("/api/task", { name, steps });
    if (!r.ok) { toast("warn", r.message || "couldn't start"); return false; }
    return true;
  }

  const DIRS = { forward: [1, 0], away: [1, 0], back: [-1, 0], backward: [-1, 0], towards: [-1, 0], left: [0, 1], right: [0, -1] };
  function pushWords(st) {
    const dx = st.dx || 0, dy = st.dy || 0, cm = Math.round(Math.hypot(dx, dy) * 100);
    const dir = Math.abs(dx) >= Math.abs(dy) ? (dx > 0 ? "forward" : "back") : (dy > 0 ? "left" : "right");
    return `${cm} cm ${dir}`;
  }
  const MAX_GRIP = 0.074; // widest thing the hand can get round (m)
  function sceneWidth(label) { // narrow side of a known object, from the simulator's list
    const o = Object.values(sceneInfo).find((s) => s.label === label);
    if (!o) return null;
    return o.shape === "box" ? Math.min(o.size[0], o.size[1]) : 2 * o.size[0];
  }

  function describe(st) {
    switch (st.do) {
      case "look": return "Look at the table";
      case "pick": return `Pick up the ${st.target === "any" ? "next thing" : st.target} ${gripWord(st.grip)}`;
      case "tray": return "Put it in the tray";
      case "put_back": return "Put it back where it was";
      case "place": return `Put it down at ${Math.round(st.x * 100)}, ${Math.round(st.y * 100)} cm`;
      case "open": return "Open the hand";
      case "home": return "Go home";
      case "wait": return `Wait ${st.seconds} s`;
      case "tidy": return "Tidy up (everything into the tray)";
      case "sort": return "Sort by colour";
      case "grip": return `Grip with ${st.force_n} N`;
      case "stack": return `Stack the ${st.target === "any" ? "next thing" : st.target} on the ${st.on}`;
      case "tower": return "Build a tower with the blocks";
      case "handover": return st.target ? `Hand me the ${st.target}` : "Hand it to me";
      case "undo": return "Undo the last move";
      case "draw": return st.text ? `Write “${String(st.text).toUpperCase()}” with the marker` : `Draw a ${st.shape} with the marker`;
      case "pour": return `Pour out the ${st.target || "thing it's holding"} into the tray`;
      case "push": return "dx" in st || "dy" in st
        ? `Push the ${st.target} ${pushWords(st)}`
        : `Push the ${st.target} to ${Math.round(st.x * 100)}, ${Math.round(st.y * 100)} cm`;
      case "move": return `Move to ${Math.round(st.x * 100)}, ${Math.round(st.y * 100)}, ${Math.round(st.z * 100)} cm` + (st.yaw ? `, twisted ${Math.round(st.yaw)}\u00b0` : "");
      default: return st.do;
    }
  }

  // ======================================================== control tabs ====
  let ctab = "objects";
  function showTab(name) {
    ctab = name;
    document.querySelectorAll("[data-ctab]").forEach((b) => b.classList.toggle("on", b.dataset.ctab === name));
    for (const t of ["objects", "routines", "assistant"]) $("ctab-" + t).hidden = t !== name;
    $("chathead").hidden = name !== "assistant";
    if (name === "routines") renderRoutines();
  }
  document.querySelectorAll("[data-ctab]").forEach((b) => (b.onclick = () => showTab(b.dataset.ctab)));

  // ============================================================ objects ====
  $("o-look").onclick = async () => { if (await runTask("Look", [{ do: "look" }])) document.querySelector('[data-cam="look"]').click(); };
  $("o-tidy").onclick = () => runTask("Tidy up", [{ do: "tidy" }]);
  $("o-sort").onclick = () => runTask("Sort by colour", [{ do: "sort" }]);
  $("o-tower").onclick = () => runTask("Build a tower", [{ do: "tower" }]);
  $("o-undo").onclick = () => runTask("Undo", [{ do: "undo" }]);
  $("h-give").onclick = () => runTask("Hand it to me", [{ do: "handover" }]);
  $("g-take").onclick = async () => {
    const r = await api.post("/api/handover/pull");
    if (!r.ok) toast("warn", r.message || "couldn't pull");
  };

  // Drag-and-drop (3D view or camera picture): pick it up by touch, put it where it was dropped
  function dropObject(target, label, p) {
    if ((sceneWidth(label) || 0) > MAX_GRIP) { // too wide to pick up: push it there instead
      toast("info", `Too wide to pick up: pushing the ${label} there`, 2500);
      return runTask(`Push the ${label}`, [{ do: "push", target, x: +p.x.toFixed(3), y: +p.y.toFixed(3) }]);
    }
    const inTray = p.x > -0.045 && p.x < 0.205 && p.y > 0.235 && p.y < 0.485;
    const steps = [{ do: "pick", target, grip: "touch" }, inTray ? { do: "tray" } : { do: "place", x: +p.x.toFixed(3), y: +p.y.toFixed(3) }];
    toast("info", inTray ? `Moving the ${label} to the tray` : `Moving the ${label} to ${Math.round(p.x * 100)}, ${Math.round(p.y * 100)} cm`, 2500);
    runTask(`Move the ${label}`, steps);
  }
  $("taskstop").onclick = () => api.post("/api/task/stop");
  $("h-tray").onclick = () => runTask("Put in tray", [{ do: "tray" }]);
  $("h-back").onclick = () => runTask("Put back", [{ do: "put_back" }]);
  $("h-drop").onclick = () => api.gripper({ action: "open" });

  let cardsKey = "";
  function renderCards(s) {
    const dets = s.detections || [];
    const broken = new Set((s.objects || []).filter((o) => o.broken).map((o) => nice(o.name)));
    const mem = s.memory || {};
    const key = dets.map((d) => `${d.id}:${d.label}:${d.x}:${d.y}`).join("|") + [...broken].join(",") + JSON.stringify(mem);
    if (key === cardsKey) return;
    cardsKey = key;
    const box = $("cards");
    if (!dets.length) {
      box.innerHTML = '<div class="empty">Press <b>Look</b> and I\'ll show you everything on the table.</div>';
      return;
    }
    box.innerHTML = "";
    const stamp = encodeURIComponent(key).slice(0, 40);
    for (const d of dets) {
      const name = d.label || `${d.color} object`;
      const isBroken = broken.has(d.label);
      const m = mem[(d.label || "").replace(/ \d+$/, "")]; // "egg 2" shares what was learned about eggs
      const learned = m ? `<span class="mem" title="Learned from ${m.picks} pick(s): it held with ${m.hold_force_n} N, so the next pick starts there. Weight ${m.weight_note === "under" ? "is under" : "is about"} ${m.weight_g} g (from how hard it had to squeeze).">&#129504; ${m.hold_force_n} N grip &middot; ${m.weight_note === "under" ? "&lt;" : "~"}${m.weight_g} g</span>` : "";
      // things it could go on top of: other objects with a flat top
      const bases = dets.filter((o) => o !== d && o.label && (o.shape === "box" || o.width >= 0.06) && !broken.has(o.label));
      const stackSel = d.label && bases.length ? `<select class="btn" data-a="stack" aria-label="Stack it on" title="Pick it up and put it on top of another object">
          <option value="">Put it on top of&hellip;</option>${bases.map((o) => `<option>${esc(o.label)}</option>`).join("")}</select>` : "";
      const tooWide = d.width > MAX_GRIP;
      const pourable = /glass|can|cup|mug|bottle/i.test(d.label || "");
      const pen = /marker|pen/i.test(d.label || "");
      const drawSel = pen ? `<select class="btn" data-a="draw" aria-label="Draw" title="Pick up the marker and draw on the pad">
          <option value="">Draw&hellip;</option><option>star</option><option>heart</option><option>circle</option><option>square</option>
          <option>triangle</option><option>spiral</option><option value="@text">Write a word&hellip;</option></select>` : "";
      const c = document.createElement("div");
      c.className = "card" + (isBroken ? " broken" : "");
      c.innerHTML = `<img src="/api/objects/${d.id}.jpg?k=${stamp}" alt="${esc(name)}">
        <div class="body"><span class="nm">${esc(name)}${isBroken ? " (broken)" : ""}</span>
        <span class="sz">${Math.round(d.width * 1000)} mm wide &middot; ${Math.round(d.height * 1000)} mm tall${d.partial ? " &middot; partly in view" : ""}${d.covered ? " &middot; under something" : d.base > 0 ? " &middot; on top of the pile" : ""}</span>
        ${learned}
        ${tooWide ? `<div class="acts"><span class="sz">Too wide to grip (${Math.round(d.width * 1000)} mm, the hand opens to 74): drag it in the 3D view to push it</span></div></div>`
          : `<div class="acts"><button class="btn primary" data-a="tray" title="Pick it up by touch and put it in the tray">Tray</button><button class="btn" data-a="pick" title="Pick it up by touch and hold it">Pick up</button>
          ${d.label ? '<button class="btn" data-a="give" title="Pick it up and hold it out for you to take">Hand me</button>' : ""}${pourable ? '<button class="btn" data-a="pour" title="Pick it up, pour it out over the tray and put it back">Pour</button>' : ""}${pen ? drawSel : stackSel}</div></div>`}`;
      c.querySelectorAll("button[data-a]").forEach((b) => (b.onclick = () => {
        const target = d.label || "any";
        if (b.dataset.a === "give") return runTask(`Hand me the ${name}`, [{ do: "handover", target }]);
        if (b.dataset.a === "pour") return runTask(`Pour out the ${name}`, [{ do: "pour", target }]);
        const steps = [{ do: "pick", target, grip: "touch" }];
        if (b.dataset.a === "tray") steps.push({ do: "tray" });
        runTask(`${b.dataset.a === "tray" ? "Put in tray" : "Pick up"}: ${name}`, steps);
      }));
      const dsel = c.querySelector("select[data-a=draw]");
      if (dsel) dsel.onchange = () => {
        let v = dsel.value;
        dsel.value = "";
        if (!v) return;
        if (v === "@text") {
          v = (prompt("What should I write? (up to 12 letters or digits)", "YORU ARM") || "").trim();
          if (v) runTask(`Write ${v.toUpperCase()}`, [{ do: "draw", text: v }]);
        } else runTask(`Draw a ${v}`, [{ do: "draw", shape: v }]);
      };
      const sel = c.querySelector("select[data-a=stack]");
      if (sel) sel.onchange = () => {
        if (sel.value) runTask(`Stack the ${name} on the ${sel.value}`, [{ do: "stack", target: d.label, on: sel.value }]);
        sel.value = "";
      };
      if (isBroken) c.querySelectorAll("button").forEach((b) => (b.disabled = true));
      box.appendChild(c);
    }
  }

  function onState(s) {
    const t = s.task || {};
    $("taskbar").hidden = !t.running;
    if (t.running) $("tasktext").textContent = `${t.name}: ${t.now}${t.total > 1 ? ` (step ${t.step} of ${t.total})` : ""}`;
    const g = s.gripper || {};
    const holding = !!s.holding;
    $("holdbar").hidden = !holding || t.running;
    if (holding) $("holdtext").textContent = `Holding the ${g.grasped ? nice(g.grasped) : (s.holding.color || "") + " object"}`;
    $("h-back").hidden = !s.can_put_back;
    const waiting = !!s.handover_waiting;
    $("givebar").hidden = !waiting;
    if (waiting) $("holdbar").hidden = true;
    const u = s.undo;
    $("o-undo").hidden = !u;
    if (u) $("o-undo").title = `Put the ${u.label || "last thing moved"} back where it was before`;
    $("trayinfo").textContent = s.tray_free !== undefined ? `Tray: ${4 - s.tray_free} of 4 used` : "";
    for (const b of document.querySelectorAll("#ctab-objects button:not(#taskstop):not(#g-take), #ctab-objects select, #ctab-routines [data-run]"))
      b.disabled = busy() || b.closest(".card.broken") !== null;
    renderCards(s);
    const recbar = $("recbar");
    if (recbar) {
      recbar.hidden = s.recording === null || s.recording === undefined;
      if (!recbar.hidden) $("rectext").textContent = `Recording: ${s.recording} step(s) so far. Use the cards, voice, controller or teleop.`;
    }
    if ($("set-careful")) $("set-careful").checked = !!s.careful;
    if (s.realism && document.activeElement !== $("set-realism")) {
      $("set-realism").value = s.realism.level;
      $("set-coping").checked = !!s.realism.coping;
      $("set-coping").disabled = s.realism.level === "perfect";
    }
  }

  // =========================================================== routines ====
  const BUILTIN = [
    { name: "Tidy up the table", steps: [{ do: "tidy" }] },
    { name: "Egg to the tray, gently", steps: [{ do: "pick", target: "egg", grip: "touch" }, { do: "tray" }] },
    { name: "Wooden blocks to the tray", steps: ["red", "green", "blue"].flatMap((c) => [{ do: "pick", target: `${c} block`, grip: "touch" }, { do: "tray" }]) },
    { name: "Show me the glass", steps: [{ do: "pick", target: "glass", grip: "touch" }, { do: "wait", seconds: 3 }, { do: "put_back" }] },
    { name: "Sort by colour", steps: [{ do: "sort" }] },
    { name: "Build a tower", steps: [{ do: "tower" }] },
    { name: "Red block on the blue block", steps: [{ do: "stack", target: "red block", on: "blue block" }] },
    { name: "Hand me the sponge", steps: [{ do: "handover", target: "sponge" }] },
    { name: "Pour the glass into the tray", steps: [{ do: "pour", target: "glass" }] },
    { name: "Draw a star", steps: [{ do: "draw", shape: "star" }] },
    { name: "Write YORU", steps: [{ do: "draw", text: "YORU" }] },
  ];
  const loadMine = () => { try { return JSON.parse(store.get("routines", "[]")); } catch (e) { return []; } };
  const saveMine = (list) => store.set("routines", JSON.stringify(list));
  let editing = null; // {name, steps, index (null = new)}

  function renderRoutines() {
    const box = $("ctab-routines");
    box.innerHTML = "";
    if (editing) return renderEditor(box);
    const head = document.createElement("div");
    head.className = "objhead";
    head.innerHTML = '<b>Routines</b><span class="m"></span><button class="qbtn" id="r-rec" title="Do things with the cards, voice, controller or teleop; they become a routine">&#9679; Teach by showing</button><button class="qbtn primary" id="r-new">+ New routine</button>';
    box.appendChild(head);
    head.querySelector("#r-new").onclick = () => { editing = { name: "My routine", steps: [{ do: "look" }], index: null }; renderRoutines(); };
    head.querySelector("#r-rec").onclick = async () => {
      const r = await api.post("/api/record", { action: "start" });
      toast(r.ok ? "info" : "warn", r.ok ? "Recording. Do the steps, then press Stop & save." : r.message, 4000);
    };
    const recbar = document.createElement("div");
    recbar.className = "bar task";
    recbar.id = "recbar";
    recbar.hidden = true;
    recbar.innerHTML = '<span style="color:var(--bad)">&#9679;</span><span class="t" id="rectext">Recording...</span><button class="btn primary" id="recstop">Stop &amp; save</button>';
    box.appendChild(recbar);
    recbar.querySelector("#recstop").onclick = async () => {
      const r = await api.post("/api/record", { action: "stop" });
      if (!r.steps || !r.steps.length) { toast("info", "Nothing was recorded."); return; }
      editing = { name: "Recorded routine", steps: r.steps, index: null };
      renderRoutines();
      toast("ok", `Recorded ${r.steps.length} step(s). Name it and press Save.`);
    };
    const mine = loadMine();
    const row = (r, i, builtin) => {
      const el = document.createElement("div");
      el.className = "routine";
      el.innerHTML = `<div style="flex:1"><div class="nm">${esc(r.name)}</div><div class="m">${r.steps.map(describe).map(esc).join(" &rarr; ")}</div></div>
        <button class="btn primary" data-run>Run</button><button class="btn" data-edit>${builtin ? "Copy" : "Edit"}</button>${builtin ? "" : '<button class="btn danger" data-del title="Delete">&#10005;</button>'}`;
      el.querySelector("[data-run]").onclick = () => runTask(r.name, r.steps);
      el.querySelector("[data-edit]").onclick = () => { editing = { name: builtin ? r.name + " (copy)" : r.name, steps: JSON.parse(JSON.stringify(r.steps)), index: builtin ? null : i }; renderRoutines(); };
      const del = el.querySelector("[data-del]");
      if (del) del.onclick = () => { if (confirm(`Delete "${r.name}"?`)) { mine.splice(i, 1); saveMine(mine); renderRoutines(); } };
      box.appendChild(el);
    };
    if (mine.length) { const h = document.createElement("div"); h.className = "sect"; h.textContent = "Mine"; box.appendChild(h); }
    mine.forEach((r, i) => row(r, i, false));
    const h2 = document.createElement("div"); h2.className = "sect"; h2.textContent = "Examples"; box.appendChild(h2);
    BUILTIN.forEach((r) => row(r, null, true));
    onState(last || {});
  }

  function renderEditor(box) {
    const ed = document.createElement("div");
    ed.className = "editor";
    const objOpts = ['<option value="any">the next thing</option>', ...labels().map((l) => `<option>${esc(l)}</option>`)].join("");
    ed.innerHTML = `
      <input type="text" id="e-name" value="${esc(editing.name)}" aria-label="Routine name" maxlength="60">
      <div id="e-steps" style="display:flex;flex-direction:column;gap:5px"></div>
      <div class="sect">Add a step</div>
      <div class="addrow">
        <select id="e-type" aria-label="Step type">
          <option value="look">Look at the table</option><option value="pick">Pick up...</option><option value="tray">Put it in the tray</option>
          <option value="put_back">Put it back</option><option value="place">Put it down at...</option><option value="open">Open the hand</option>
          <option value="grip">Grip with...</option><option value="home">Go home</option><option value="wait">Wait...</option>
          <option value="tidy">Tidy up</option><option value="sort">Sort by colour</option>
          <option value="stack">Stack ... on ...</option><option value="tower">Build a tower</option>
          <option value="handover">Hand me...</option><option value="undo">Undo the last move</option>
          <option value="pour">Pour out...</option><option value="push">Push...</option><option value="draw">Draw...</option></select>
        <span id="e-params" class="addrow"></span>
        <button class="btn" id="e-add">Add</button>
      </div>
      <div class="btns"><button class="btn primary" id="e-save">Save</button><button class="btn" id="e-run">Run now</button><button class="btn" id="e-cancel">Cancel</button></div>`;
    box.appendChild(ed);
    const params = () => {
      const t = $("e-type").value, p = $("e-params");
      p.innerHTML = t === "pick" ? `<select id="e-obj" aria-label="Which object">${objOpts}</select>
          <select id="e-grip" aria-label="Grip"><option value="touch">by touch</option><option value="2.5">gently</option><option value="6">normally</option><option value="12">firmly</option></select>`
        : t === "place" ? `<label>x <input type="number" id="e-x" value="35" step="1" style="width:64px"> cm</label><label>y <input type="number" id="e-y" value="0" step="1" style="width:64px"> cm</label>`
        : t === "stack" ? `<select id="e-obj" aria-label="Which object">${objOpts}</select> on <select id="e-on" aria-label="On top of">${labels().map((l) => `<option>${esc(l)}</option>`).join("")}</select>`
        : t === "draw" ? `<select id="e-shape" aria-label="What to draw"><option>star</option><option>heart</option><option>circle</option><option>square</option><option>triangle</option><option>spiral</option><option value="@text">a word:</option></select>
            <input type="text" id="e-text" placeholder="YORU" maxlength="12" style="width:90px" aria-label="Word to write">`
        : t === "pour" ? `<select id="e-obj" aria-label="Which object">${labels().map((l) => `<option>${esc(l)}</option>`).join("")}</select> into the tray`
        : t === "push" ? `<select id="e-obj" aria-label="Which object">${labels().map((l) => `<option>${esc(l)}</option>`).join("")}</select>
            <input type="number" id="e-cm" value="8" min="2" max="30" step="1" style="width:56px" aria-label="Centimetres"> cm
            <select id="e-dir" aria-label="Direction"><option>forward</option><option>back</option><option>left</option><option>right</option></select>`
        : t === "handover" ? `<select id="e-obj" aria-label="Which object"><option value="">what it's holding</option>${labels().map((l) => `<option>${esc(l)}</option>`).join("")}</select>`
        : t === "wait" ? `<input type="number" id="e-s" value="2" min="0" max="60" step="0.5" style="width:64px" aria-label="Seconds"> s`
        : t === "grip" ? `<input type="number" id="e-f" value="3" min="0.5" max="20" step="0.5" style="width:64px" aria-label="Newtons"> N` : "";
    };
    $("e-type").onchange = params;
    params();
    const drawSteps = () => {
      const list = $("e-steps");
      list.innerHTML = editing.steps.length ? "" : '<div class="m">No steps yet.</div>';
      editing.steps.forEach((st, i) => {
        const r = document.createElement("div");
        r.className = "steprow";
        r.innerHTML = `<span class="n">${i + 1}</span><span class="d">${esc(describe(st))}</span>
          <button class="ibtn" data-up title="Move up">&#8593;</button><button class="ibtn" data-dn title="Move down">&#8595;</button><button class="ibtn" data-rm title="Remove">&#10005;</button>`;
        r.querySelector("[data-up]").onclick = () => { if (i) { [editing.steps[i - 1], editing.steps[i]] = [editing.steps[i], editing.steps[i - 1]]; drawSteps(); } };
        r.querySelector("[data-dn]").onclick = () => { if (i < editing.steps.length - 1) { [editing.steps[i + 1], editing.steps[i]] = [editing.steps[i], editing.steps[i + 1]]; drawSteps(); } };
        r.querySelector("[data-rm]").onclick = () => { editing.steps.splice(i, 1); drawSteps(); };
        list.appendChild(r);
      });
    };
    drawSteps();
    $("e-add").onclick = () => {
      const t = $("e-type").value, st = { do: t };
      if (t === "pick") { st.target = $("e-obj").value; const g = $("e-grip").value; st.grip = g === "touch" ? "touch" : +g; }
      if (t === "stack") { st.target = $("e-obj").value; st.on = $("e-on").value; if (!st.on) return toast("info", "Press Look first so I know what's on the table."); }
      if (t === "handover" && $("e-obj").value) st.target = $("e-obj").value;
      if (t === "pour") st.target = $("e-obj").value;
      if (t === "draw") { if ($("e-shape").value === "@text") st.text = $("e-text").value.trim() || "YORU"; else st.shape = $("e-shape").value; }
      if (t === "push") {
        const [ux, uy] = DIRS[$("e-dir").value], cm = +$("e-cm").value / 100;
        Object.assign(st, { target: $("e-obj").value, dx: +(ux * cm).toFixed(3), dy: +(uy * cm).toFixed(3) });
      }
      if (t === "place") { st.x = +$("e-x").value / 100; st.y = +$("e-y").value / 100; }
      if (t === "wait") st.seconds = +$("e-s").value;
      if (t === "grip") st.force_n = +$("e-f").value;
      editing.steps.push(st);
      drawSteps();
    };
    $("e-name").oninput = () => (editing.name = $("e-name").value.trim() || "My routine");
    $("e-cancel").onclick = () => { editing = null; renderRoutines(); };
    $("e-run").onclick = () => editing.steps.length && runTask(editing.name, editing.steps);
    $("e-save").onclick = () => {
      if (!editing.steps.length) return toast("info", "Add at least one step first.");
      const mine = loadMine(), r = { name: editing.name, steps: editing.steps };
      if (editing.index === null) mine.push(r); else mine[editing.index] = r;
      saveMine(mine);
      toast("ok", `Saved "${r.name}"`);
      editing = null;
      renderRoutines();
    };
  }

  // ============================================================== voice ====
  // Fixed phrases, matched in the browser; no AI and nothing to pay for.
  const SYNONYMS = { cup: "glass", mug: "glass", soda: "can", coke: "can", drink: "can", cube: "block", box: "block" };
  const FILLER = /\b(the|a|an|one|please|for me|thing|object|up|it|that|this|and|then|now|carefully|gently|softly|firmly|hard|tightly|tight)\b/g;
  function parseVoice(raw) {
    let t = raw.toLowerCase().replace(/[^a-z0-9' ]/g, " ").replace(/\s+/g, " ").trim();
    // "box" means a block, except in names like "lunch box" and "tea box"
    for (const [w, r] of Object.entries(SYNONYMS)) t = t.replace(new RegExp(`(?<!\\b(?:lunch|tea) )\\b${w}\\b`, "g"), r);
    t = t.replace(/\b(\w+)( \1\b)+/g, "$1"); // "soda can" -> "can can" -> "can"
    if (/\b(stop|freeze|halt|emergency)\b/.test(t)) return { stop: true };
    if (/\b(release|unlock)\b/.test(t) && !/\bit\b/.test(t)) return { say: "For safety, press Release on the screen." };
    if (/\b(tidy|clean up|clear the table)\b/.test(t)) return { name: "Tidy up", steps: [{ do: "tidy" }] };
    if (/\b(sort|organi[sz]e)\b/.test(t)) return { name: "Sort by colour", steps: [{ do: "sort" }] };
    if (/\b(undo|take that back)\b/.test(t)) return { name: "Undo", steps: [{ do: "undo" }] };
    const draw = t.match(/\b(?:draw|sketch)\b\s+(?:a|an|me a)?\s*(star|heart|circle|square|triangle|spiral)\b/);
    if (draw) return { name: `Draw a ${draw[1]}`, steps: [{ do: "draw", shape: draw[1] }] };
    const write = raw.match(/\b(?:write|spell)\s+(?:the word\s+)?["“]?([A-Za-z0-9 !?.-]{1,12})["”]?\s*$/i);
    if (write) return { name: `Write ${write[1].toUpperCase()}`, steps: [{ do: "draw", text: write[1].trim() }] };
    const pour = t.match(/\b(?:pour|empty|tip)\b\s+(?:out\s+)?(.*?)(?:\s+(?:out|into|in|over)\b.*)?$/);
    if (pour) {
      const target = pour[1].replace(FILLER, " ").replace(/\s+/g, " ").trim();
      if (target) return { name: `Pour out the ${target}`, steps: [{ do: "pour", target }] };
    }
    const push = t.match(/\b(?:push|slide|shove|nudge)\b\s+(.*?)\s+(?:(\d+)\s*(?:cm|centimet\w*)\s+)?(?:to\s+(?:the\s+)?)?(forward|away|back|backward|towards|left|right)\b/);
    if (push) {
      const target = push[1].replace(FILLER, " ").replace(/\s+/g, " ").trim(), cm = (+push[2] || 10) / 100;
      const [ux, uy] = DIRS[push[3]];
      if (target) return { name: `Push the ${target} ${push[3]}`, steps: [{ do: "push", target, dx: +(ux * cm).toFixed(3), dy: +(uy * cm).toFixed(3) }] };
    }
    if (/\b(build|make|stack)\b.*\btower\b/.test(t)) return { name: "Build a tower", steps: [{ do: "tower" }] };
    const give = t.match(/\b(?:hand|give|pass|bring)\b(?: me| it to me| over)?\s*(.*?)(?:\s+to me)?$/);
    if (give && /\b(hand|give|pass)\b|\bbring\b.*\bme\b/.test(t)) {
      const target = give[1].replace(/\b(me|over|to)\b/g, " ").replace(FILLER, " ").replace(/\s+/g, " ").trim();
      return target ? { name: `Hand me the ${target}`, steps: [{ do: "handover", target }] } : { name: "Hand it to me", steps: [{ do: "handover" }] };
    }
    const onTop = t.match(/\b(?:stack|put|place|set)\b\s+(.+?)\s+\b(?:on top of|onto|on)\b\s+(.+)$/);
    if (onTop && !/\btray\b/.test(onTop[2])) {
      const clean = (x) => x.replace(FILLER, " ").replace(/\btop of\b/g, " ").replace(/\s+/g, " ").trim();
      const target = clean(onTop[1]), on = clean(onTop[2]);
      if (target && on) return { name: `Stack the ${target} on the ${on}`, steps: [{ do: "stack", target, on }] };
    }
    if (/\b(look|scan|what do you see|what's on the table|whats on the table)\b/.test(t)) return { name: "Look", steps: [{ do: "look" }] };
    if (/\b(go home|home)\b/.test(t)) return { name: "Home", steps: [{ do: "home" }] };
    if (/\b(put|place|set|move) (it |that )?back\b/.test(t)) return { name: "Put back", steps: [{ do: "put_back" }] };
    const grip = /\b(gently|carefully|softly)\b/.test(t) ? 2.5 : /\b(firmly|hard|tight|tightly)\b/.test(t) ? 12 : "touch";
    const toTray = /\b(in|into|to|on|onto) (the )?tray\b/.test(t);
    const pick = t.match(/\b(?:pick up|pick|grab|take|get|lift|put|move|place|bring)\b\s+(.*?)(?:\s+\b(?:in|into|to|on|onto) (?:the )?tray\b.*)?$/);
    if (pick) {
      const target = pick[1].replace(FILLER, " ").replace(/\s+/g, " ").trim();
      if (target && !/^(it|that)$/.test(target)) {
        const steps = [{ do: "pick", target, grip }];
        if (toTray) steps.push({ do: "tray" });
        return { name: `${toTray ? "Put in tray" : "Pick up"}: ${target}`, steps };
      }
      if (toTray) return { name: "Put in tray", steps: [{ do: "tray" }] };
    }
    if (toTray) return { name: "Put in tray", steps: [{ do: "tray" }] };
    if (/\b(open|let go|drop)\b/.test(t)) return { open: true };
    return null;
  }
  const Rec = window.SpeechRecognition || window.webkitSpeechRecognition;
  let rec = null, listening = false;
  if (Rec) {
    rec = new Rec();
    rec.lang = navigator.language || "en-US";
    rec.interimResults = false;
    rec.onresult = (e) => {
      const heard = e.results[0][0].transcript;
      const cmd = parseVoice(heard);
      if (!cmd) { toast("info", `Heard “${heard}”. Try: “pick up the egg”, “put it in the tray”, “hand me the sponge”, “put the red block on the blue block”, “build a tower”, “undo”, “tidy up”, “stop”.`, 6000); return; }
      toast("info", `“${heard}”`, 2500);
      if (cmd.stop) stop();
      else if (cmd.say) toast("warn", cmd.say);
      else if (cmd.open) api.gripper({ action: "open" });
      else runTask(cmd.name, cmd.steps);
    };
    rec.onend = () => { listening = false; $("voicebtn").classList.remove("rec"); };
    rec.onerror = (e) => { if (e.error !== "no-speech" && e.error !== "aborted") toast("warn", `Microphone: ${e.error}`); };
  }
  $("voicebtn").onclick = () => {
    if (!rec) return;
    if (listening) { rec.stop(); return; }
    listening = true;
    $("voicebtn").classList.add("rec");
    if (window.speechSynthesis) speechSynthesis.cancel();
    rec.start();
  };

  // =========================================================== game pad ====
  // Left stick: forwards/back + left/right.  Right stick: up/down + twist.
  // RT: grip (by touch force 3 N)  LT: open   A: look   X: put in tray   Y: home   B: EMERGENCY STOP
  let padOn = false, padTarget = null, padPrev = {}, padLast = performance.now();
  const DEAD = 0.18;
  const ax = (v) => (Math.abs(v) < DEAD ? 0 : (v - Math.sign(v) * DEAD) / (1 - DEAD));
  function padLoop() {
    const now = performance.now(), dt = Math.min(0.1, (now - padLast) / 1000);
    padLast = now;
    const pads = navigator.getGamepads ? [...navigator.getGamepads()].filter(Boolean) : [];
    $("padind").hidden = !(padOn && pads.length);
    if (padOn && pads.length) {
      const p = pads[0], b = (i) => p.buttons[i] && (p.buttons[i].pressed || p.buttons[i].value > 0.6);
      const edge = (i) => { const now2 = !!b(i), was = !!padPrev[i]; padPrev[i] = now2; return now2 && !was; };
      if (edge(1)) stop(); // B
      const free = last && !last.estop && !(last.task && last.task.running);
      if (free) {
        if (edge(7)) api.gripper({ action: "grip", force_n: 3 });
        if (edge(6)) api.gripper({ action: "open" });
        if (edge(0)) runTask("Look", [{ do: "look" }]);
        if (edge(2)) runTask("Put in tray", [{ do: "tray" }]);
        if (edge(3)) runTask("Home", [{ do: "home" }]);
        const lx = ax(p.axes[0] || 0), ly = ax(p.axes[1] || 0), rx = ax(p.axes[2] || 0), ry = ax(p.axes[3] || 0);
        if (lx || ly || rx || ry) {
          if (!padTarget && last && last.pose) padTarget = { x: last.pose.x, y: last.pose.y, z: last.pose.z, yaw: last.pose.yaw };
          if (padTarget) {
            padTarget.x += -ly * 0.15 * dt;
            padTarget.y += -lx * 0.15 * dt;
            padTarget.z = Math.max(0.03, padTarget.z - ry * 0.12 * dt);
            padTarget.yaw += -rx * 60 * dt;
            stream({ x: padTarget.x, y: padTarget.y, z: padTarget.z, roll: 0, pitch: 0, yaw: padTarget.yaw, speed: 2 });
          }
        } else padTarget = null;
      } else {
        padTarget = null;
        [0, 2, 3, 6, 7].forEach((i) => edge(i)); // keep edge tracking in sync
      }
    }
    requestAnimationFrame(padLoop);
  }
  window.addEventListener("gamepadconnected", (e) => padOn && toast("ok", `Game controller connected: ${e.gamepad.id.split("(")[0].trim()}. B = emergency stop.`));
  requestAnimationFrame(padLoop);

  // =========================================================== settings ====
  function applySettings() {
    const ai = store.get("ai", "0") === "1";
    $("assistanttab").hidden = !ai;
    if (!ai && ctab === "assistant") showTab("objects");
    if (!ai) $("keybox").hidden = true;
    $("voicebtn").hidden = !(Rec && store.get("voice", "1") === "1");
    padOn = store.get("pad", "1") === "1";
    $("set-ai").checked = ai;
    $("set-voice").checked = store.get("voice", "1") === "1";
    $("set-voice").disabled = !Rec;
    $("set-pad").checked = padOn;
    $("set-speak").checked = speakOn;
    $("set-sound").checked = store.get("sound", "1") === "1";
  }
  $("setbtn").onclick = (e) => { e.stopPropagation(); $("settings").hidden = !$("settings").hidden; };
  document.addEventListener("pointerdown", (e) => { if (!$("settings").hidden && !e.target.closest("#settings, #setbtn")) $("settings").hidden = true; });
  $("set-ai").onchange = () => { store.set("ai", $("set-ai").checked ? "1" : "0"); applySettings(); if ($("set-ai").checked) showTab("assistant"); };
  $("set-voice").onchange = () => { store.set("voice", $("set-voice").checked ? "1" : "0"); applySettings(); };
  $("set-pad").onchange = () => { store.set("pad", $("set-pad").checked ? "1" : "0"); applySettings(); };
  $("set-speak").onchange = () => setSpeak($("set-speak").checked);
  $("set-sound").onchange = () => { store.set("sound", $("set-sound").checked ? "1" : "0"); if ($("set-sound").checked) sfx("placed"); };
  const realism = async () => {
    const r = await api.post("/api/realism", { level: $("set-realism").value, coping: $("set-coping").checked });
    if (r.ok) toast("info", r.level === "perfect" ? "Realism off: a perfect world" :
      `Realism: ${r.level} (camera off by ${r.camera_offset_mm.map((v) => Math.round(v)).join(", ")} mm, joints by up to ${Math.max(...r.joint_bias_deg.map(Math.abs)).toFixed(1)}°)`, 4500);
    else toast("warn", r.message);
  };
  $("set-realism").onchange = realism;
  $("set-coping").onchange = realism;
  $("set-forget").onclick = async () => {
    if (!confirm("Forget the grips and weights learned for every object? It will learn them again, starting gently.")) return;
    const r = await api.post("/api/memory/forget");
    toast(r.ok ? "ok" : "warn", r.ok ? "Forgot every learned grip" : r.message);
  };
  $("set-careful").onchange = () => api.post("/api/settings", { careful: $("set-careful").checked })
    .then((r) => toast("info", r.careful ? "Slow & careful: half speed" : "Normal speed", 2000));
  applySettings();
  showTab("objects");

  window.Yoru = { onState, runTask, parseVoice, dropObject, showTab };
})();
