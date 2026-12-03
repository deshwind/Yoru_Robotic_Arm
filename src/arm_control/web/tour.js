/*
 * Yoru Arm guided tour: a spotlight on one part of the page at a time, with
 * a short explanation and Back / Next / Skip. Starts from the setup guide
 * ("Take the tour") or the ? menu; offered once after the first setup.
 */
(function () {
  "use strict";

  const STEPS = [
    { sel: null, title: "Welcome to Yoru Arm", text: "A quick tour: about a minute. You can leave at any time with Skip or Esc." },
    { sel: "#view", title: "3D view", text: "The arm, the table and everything on it, live. Drag empty space to turn the view, scroll to zoom. Drag an object to a new spot and the arm moves it there." },
    { sel: "#camera", title: "What the arm sees", text: "The wrist camera. Click an object for actions, or drag it somewhere on the table. 'Last look' shows the numbered objects it found." },
    { sel: "#o-look", tab: "objects", title: "Look", text: "The arm moves above the table, takes a picture and finds every object: position, size and colour." },
    { sel: "#cards", tab: "objects", title: "Object cards", text: "One card per object. 'Tray' picks it up and puts it in the tray; 'Pick up' just holds it. The grip is chosen by touch: light first, harder only if it slips." },
    { sel: "#o-tidy", tab: "objects", title: "Tidy up and sort", text: "Tidy up puts everything in the tray. Sort by colour puts things into the coloured areas at the front of the table." },
    { sel: "#control", tab: "routines", title: "Routines", text: "Make step-by-step routines, or press 'Teach by showing' and just do it: your actions become the steps. Run them any time." },
    { sel: "#voicebtn", title: "Voice commands", text: "Click and say things like 'put the egg in the tray', 'tidy up', 'go home' or 'stop'. No AI needed.", optional: true },
    { sel: "#topstop", title: "Emergency stop", text: "Stops everything at once and locks the arm in place (Esc does the same; so does B on a game controller). It stays locked until you press Release and confirm the area is clear." },
    { sel: "#histbtn", title: "History", text: "Everything the arm did: picked, placed, slipped, broke. Notices also pop up at the top right." },
    { sel: "#setbtn", title: "Settings", text: "Voice, game controller, spoken feedback, slow & careful mode, and the optional AI chat assistant." },
    { sel: '.seg[aria-label="Layout"]', title: "Simple and Pro", text: "Pro mode shows the engineering panels: sliders for every axis, live plots of the finger forces, raw ROS messages. That's the tour. Have fun!" },
  ];

  let i = 0, active = false;
  const shade = document.createElement("div");
  const spot = document.createElement("div");
  const card = document.createElement("div");
  Object.assign(shade.style, { position: "fixed", inset: "0", zIndex: 95, background: "transparent" });
  Object.assign(spot.style, { position: "fixed", zIndex: 96, borderRadius: "10px", boxShadow: "0 0 0 9999px rgba(0,0,0,.55)",
                              outline: "2px solid var(--accent)", transition: "all .25s ease", pointerEvents: "none" });
  Object.assign(card.style, { position: "fixed", zIndex: 97, width: "min(340px, 92vw)", background: "var(--panel)", color: "var(--text)",
                              border: "1px solid var(--line)", borderRadius: "12px", boxShadow: "var(--shadow)", padding: "14px",
                              display: "flex", flexDirection: "column", gap: "8px", transition: "all .25s ease" });
  card.setAttribute("role", "dialog");

  function visible(el) { return el && el.offsetParent !== null && !el.hidden; }

  function show() {
    let st = STEPS[i];
    let el = st.sel ? document.querySelector(st.sel) : null;
    if (st.tab && window.Yoru) Yoru.showTab(st.tab);
    if (st.sel && st.optional && !visible(el)) { // skip steps for things that aren't switched on
      i += dir;
      if (i < 0 || i >= STEPS.length) return end();
      return show();
    }
    if (st.sel) el = document.querySelector(st.sel);
    const r = el && visible(el) ? el.getBoundingClientRect() : null;
    if (r) {
      Object.assign(spot.style, { left: r.left - 6 + "px", top: r.top - 6 + "px", width: r.width + 12 + "px", height: r.height + 12 + "px" });
    } else {
      Object.assign(spot.style, { left: "50%", top: "40%", width: "0px", height: "0px" });
    }
    card.innerHTML = `<b style="font-size:14px">${st.title}</b><span style="color:var(--muted);line-height:1.5">${st.text}</span>
      <div style="display:flex;gap:6px;align-items:center"><span style="color:var(--muted);font-size:11.5px;flex:1">${i + 1} / ${STEPS.length}</span>
      <button class="btn" data-k="skip">Skip</button>${i ? '<button class="btn" data-k="back">Back</button>' : ""}
      <button class="btn primary" data-k="next">${i === STEPS.length - 1 ? "Done" : "Next"}</button></div>`;
    // place the card beside the highlighted area (below if there's room, else above, else centred)
    const cw = Math.min(340, window.innerWidth * 0.92), ch = card.offsetHeight || 150;
    let left = r ? Math.min(window.innerWidth - cw - 10, Math.max(10, r.left)) : (window.innerWidth - cw) / 2;
    let top = r ? (r.bottom + 14 + ch < window.innerHeight ? r.bottom + 14 : Math.max(10, r.top - ch - 14)) : window.innerHeight * 0.35;
    if (r && r.height > window.innerHeight * 0.6) top = Math.max(10, r.top + 20);
    Object.assign(card.style, { left: left + "px", top: top + "px" });
    card.querySelector('[data-k="next"]').onclick = () => go(1);
    card.querySelector('[data-k="skip"]').onclick = end;
    const back = card.querySelector('[data-k="back"]');
    if (back) back.onclick = () => go(-1);
    card.querySelector('[data-k="next"]').focus();
  }
  let dir = 1;
  function go(d) {
    dir = d;
    i += d;
    if (i >= STEPS.length || i < 0) return end();
    show();
  }
  function start() {
    if (active) return;
    if (!$("setup").hidden) $("setup").hidden = true;
    active = true;
    i = 0;
    dir = 1;
    document.body.append(shade, spot, card);
    show();
  }
  function end() {
    active = false;
    shade.remove(); spot.remove(); card.remove();
    store.set("tourDone", "1");
    if (window.Yoru) Yoru.showTab("objects");
  }
  document.addEventListener("keydown", (e) => {
    if (!active) return;
    if (e.key === "Escape") { e.stopPropagation(); end(); }
    if (e.key === "ArrowRight") go(1);
    if (e.key === "ArrowLeft") go(-1);
  }, true);
  window.addEventListener("resize", () => active && show());

  $("tourbtn").onclick = start;
  // After the very first setup, offer the tour once
  $("setupdone").addEventListener("click", () => {
    if (store.get("tourDone", "0") !== "1") setTimeout(start, 400);
  });
  window.YoruTour = { start };
})();
