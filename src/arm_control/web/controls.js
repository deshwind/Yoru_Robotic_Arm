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

  // Drag-and-drop (3D view or camera picture): pick it up by touch, put it where it was dropped
  function dropObject(target, label, p) {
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
    const key = dets.map((d) => `${d.id}:${d.label}:${d.x}:${d.y}`).join("|") + [...broken].join(",");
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
      const c = document.createElement("div");
      c.className = "card" + (isBroken ? " broken" : "");
      c.innerHTML = `<img src="/api/objects/${d.id}.jpg?k=${stamp}" alt="${esc(name)}">
        <div class="body"><span class="nm">${esc(name)}${isBroken ? " (broken)" : ""}</span>
        <span class="sz">${Math.round(d.width * 1000)} mm wide &middot; ${Math.round(d.height * 1000)} mm tall${d.partial ? " &middot; partly in view" : ""}</span>
        <div class="acts"><button class="btn primary" data-a="tray" title="Pick it up by touch and put it in the tray">Tray</button><button class="btn" data-a="pick" title="Pick it up by touch and hold it">Pick up</button></div></div>`;
      c.querySelectorAll("[data-a]").forEach((b) => (b.onclick = () => {
        const steps = [{ do: "pick", target: d.label || "any", grip: "touch" }];
        if (b.dataset.a === "tray") steps.push({ do: "tray" });
        runTask(`${b.dataset.a === "tray" ? "Put in tray" : "Pick up"}: ${name}`, steps);
      }));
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
    $("trayinfo").textContent = s.tray_free !== undefined ? `Tray: ${4 - s.tray_free} of 4 used` : "";
    for (const b of document.querySelectorAll("#ctab-objects button:not(#taskstop), #ctab-routines [data-run]"))
      b.disabled = busy() || b.closest(".card.broken") !== null;
    renderCards(s);
    const recbar = $("recbar");
    if (recbar) {
      recbar.hidden = s.recording === null || s.recording === undefined;
      if (!recbar.hidden) $("rectext").textContent = `Recording: ${s.recording} step(s) so far. Use the cards, voice, controller or teleop.`;
    }
    if ($("set-careful")) $("set-careful").checked = !!s.careful;
  }

  // =========================================================== routines ====
  const BUILTIN = [
    { name: "Tidy up the table", steps: [{ do: "tidy" }] },
    { name: "Egg to the tray, gently", steps: [{ do: "pick", target: "egg", grip: "touch" }, { do: "tray" }] },
    { name: "Wooden blocks to the tray", steps: ["red", "green", "blue"].flatMap((c) => [{ do: "pick", target: `${c} block`, grip: "touch" }, { do: "tray" }]) },
    { name: "Show me the glass", steps: [{ do: "pick", target: "glass", grip: "touch" }, { do: "wait", seconds: 3 }, { do: "put_back" }] },
    { name: "Sort by colour", steps: [{ do: "sort" }] },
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
          <option value="tidy">Tidy up</option><option value="sort">Sort by colour</option></select>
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
    for (const [w, r] of Object.entries(SYNONYMS)) t = t.replace(new RegExp(`\\b${w}\\b`, "g"), r);
    t = t.replace(/\b(\w+)( \1\b)+/g, "$1"); // "soda can" -> "can can" -> "can"
    if (/\b(stop|freeze|halt|emergency)\b/.test(t)) return { stop: true };
    if (/\b(release|unlock)\b/.test(t) && !/\bit\b/.test(t)) return { say: "For safety, press Release on the screen." };
    if (/\b(tidy|clean up|clear the table)\b/.test(t)) return { name: "Tidy up", steps: [{ do: "tidy" }] };
    if (/\b(sort|organi[sz]e)\b/.test(t)) return { name: "Sort by colour", steps: [{ do: "sort" }] };
    if (/\b(look|scan|what do you see|what's on the table|whats on the table)\b/.test(t)) return { name: "Look", steps: [{ do: "look" }] };
    if (/\b(go home|home)\b/.test(t)) return { name: "Home", steps: [{ do: "home" }] };
    if (/\b(put|place|set|move) (it |that )?back\b/.test(t)) return { name: "Put back", steps: [{ do: "put_back" }] };
    const grip = /\b(gently|carefully|softly)\b/.test(t) ? 2.5 : /\b(firmly|hard|tight|tightly)\b/.test(t) ? 12 : "touch";
    const toTray = /\b(in|into|to) (the )?tray\b/.test(t);
    const pick = t.match(/\b(?:pick up|pick|grab|take|get|lift|put|move|place|bring)\b\s+(.*?)(?:\s+\b(?:in|into|to) (?:the )?tray\b.*)?$/);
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
      if (!cmd) { toast("info", `Heard “${heard}”. Try: “pick up the egg”, “put it in the tray”, “tidy up”, “look”, “go home”, “stop”.`, 6000); return; }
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
  }
  $("setbtn").onclick = (e) => { e.stopPropagation(); $("settings").hidden = !$("settings").hidden; };
  document.addEventListener("pointerdown", (e) => { if (!$("settings").hidden && !e.target.closest("#settings, #setbtn")) $("settings").hidden = true; });
  $("set-ai").onchange = () => { store.set("ai", $("set-ai").checked ? "1" : "0"); applySettings(); if ($("set-ai").checked) showTab("assistant"); };
  $("set-voice").onchange = () => { store.set("voice", $("set-voice").checked ? "1" : "0"); applySettings(); };
  $("set-pad").onchange = () => { store.set("pad", $("set-pad").checked ? "1" : "0"); applySettings(); };
  $("set-speak").onchange = () => setSpeak($("set-speak").checked);
  $("set-careful").onchange = () => api.post("/api/settings", { careful: $("set-careful").checked })
    .then((r) => toast("info", r.careful ? "Slow & careful: half speed" : "Normal speed", 2000));
  applySettings();
  showTab("objects");

  window.Yoru = { onState, runTask, parseVoice, dropObject, showTab };
})();
