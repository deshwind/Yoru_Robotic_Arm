/*
 * Yoru Arm stats page: what the arm has done (GET /api/stats).
 *
 *   headline numbers   picks, success rate, slips caught, broken, routines
 *   picks per day      columns, last 14 days (failed picks in the tooltip / table)
 *   learned grip       ranked bars: how hard each object needs squeezing
 *   per object         table: picks, failed, slips, broken, grips, weight
 *   recent routines    list
 *
 * Charts are plain SVG in the app's accent colour (one series each, checked
 * for contrast on both themes). Every chart has a table view; hover and
 * keyboard focus show the same details. Labels go in with textContent.
 */
(function () {
  "use strict";

  const SVG = "http://www.w3.org/2000/svg";
  const view = $("statsview");
  let timer = null, data = null, lastJson = "";
  const tableOn = {}; // which cards show their table (kept across refreshes)

  const el = (tag, attrs = {}, text) => {
    const n = tag.startsWith("svg:") ? document.createElementNS(SVG, tag.slice(4)) : document.createElement(tag);
    for (const [k, v] of Object.entries(attrs)) n.setAttribute(k, v);
    if (text !== undefined) n.textContent = text;
    return n;
  };
  const fmtN = (v, d = 2) => (v === null || v === undefined ? "–" : `${(+v).toFixed(d).replace(/\.?0+$/, "")} N`);
  const niceMax = (v) => { // clean axis top: 1, 2, 5, 10, 20, 50...
    const p = 10 ** Math.floor(Math.log10(Math.max(v, 1e-9))), m = v / p;
    return (m <= 1 ? 1 : m <= 2 ? 2 : m <= 5 ? 5 : 10) * p;
  };
  // ~4 gridlines at clean whole steps (1, 2, 5, 10...): 0 2 4 6 8 10, never 0 3 5 8
  const ticks = (v) => {
    const step = Math.max(1, niceMax(Math.max(v, 1) / 4));
    const top = Math.ceil(Math.max(v, 1) / step) * step;
    return { top, list: Array.from({ length: top / step + 1 }, (_, k) => k * step) };
  };

  // ------------------------------------------------------------ tooltip
  const tip = el("div", { class: "vtip", role: "status" });
  tip.hidden = true;
  document.body.appendChild(tip);
  function showTip(evOrEl, value, label) {
    tip.replaceChildren(el("b", {}, value), el("span", {}, label));
    tip.hidden = false;
    const r = evOrEl.getBoundingClientRect ? evOrEl.getBoundingClientRect() : null;
    const x = evOrEl.clientX ?? (r.left + r.width / 2), y = evOrEl.clientY ?? r.top;
    const w = tip.offsetWidth, h = tip.offsetHeight;
    tip.style.left = Math.min(window.innerWidth - w - 8, Math.max(8, x - w / 2)) + "px";
    tip.style.top = Math.max(8, y - h - 12) + "px";
  }
  const hideTip = () => (tip.hidden = true);
  function hover(target, mark, value, label) {
    target.setAttribute("tabindex", "0");
    target.setAttribute("aria-label", `${label}: ${value}`);
    const on = (e) => { mark.classList.add("hot"); showTip(e.type === "focus" ? target : e, value, label); };
    const off = () => { mark.classList.remove("hot"); hideTip(); };
    target.addEventListener("pointermove", on);
    target.addEventListener("focus", on);
    target.addEventListener("pointerleave", off);
    target.addEventListener("blur", off);
  }

  // A rectangle with 4 px rounded corners at the data end only (square at the baseline)
  function barPath(x, y, w, h, horizontal) {
    const r = Math.min(4, horizontal ? w : h, horizontal ? h / 2 : w / 2);
    if (horizontal) // baseline on the left
      return `M${x},${y}H${x + w - r}Q${x + w},${y} ${x + w},${y + r}V${y + h - r}Q${x + w},${y + h} ${x + w - r},${y + h}H${x}Z`;
    return `M${x},${y + h}V${y + r}Q${x},${y} ${x + r},${y}H${x + w - r}Q${x + w},${y} ${x + w},${y + r}V${y + h}Z`;
  }

  // A chart card: title, subtitle, Chart/Table toggle
  function card(title, sub, drawChart, table) {
    const c = el("figure", { class: "vcard" });
    const head = el("div", { class: "vhead" });
    const t = el("div");
    t.append(el("div", { class: "vtitle" }, title), el("div", { class: "vsub" }, sub));
    const toggle = el("button", { class: "btn vtoggle", type: "button", "aria-pressed": "false" }, "Table");
    head.append(t, toggle);
    const body = el("div", { class: "vbody" });
    c.append(head, body);
    const draw = () => {
      const asTable = !!tableOn[title];
      toggle.textContent = asTable ? "Chart" : "Table";
      toggle.setAttribute("aria-pressed", asTable);
      body.replaceChildren(asTable ? table() : drawChart(body));
    };
    toggle.onclick = () => { tableOn[title] = !tableOn[title]; draw(); };
    c.redraw = draw;
    return c;
  }

  function makeTable(cols, rows) {
    const t = el("table", { class: "vtable" });
    const tr = el("tr");
    cols.forEach((c) => tr.appendChild(el("th", c.num ? { class: "num" } : {}, c.label)));
    t.appendChild(el("thead")).appendChild(tr);
    const tb = t.appendChild(el("tbody"));
    for (const r of rows) {
      const row = el("tr");
      cols.forEach((c) => row.appendChild(el("td", c.num ? { class: "num" } : {}, c.get(r))));
      tb.appendChild(row);
    }
    return t;
  }

  // ------------------------------------------------- picks per day (columns)
  function dayChart(host) {
    const days = data.per_day;
    const W = Math.max(320, host.clientWidth || 600), H = 190, L = 34, R = 8, T = 14, B = 26;
    const svg = el("svg:svg", { viewBox: `0 0 ${W} ${H}`, width: "100%", height: H, role: "img",
      "aria-label": "Successful picks per day, last 14 days" });
    const tk = ticks(Math.max(...days.map((d) => d.picked)));
    const max = tk.top;
    const y = (v) => T + (H - T - B) * (1 - v / max);
    for (const v of tk.list) { // hairline grid + clean ticks
      const yy = y(v);
      svg.append(el("svg:line", { x1: L, x2: W - R, y1: yy, y2: yy, class: v ? "vgrid" : "vbase" }),
        el("svg:text", { x: L - 6, y: yy + 4, class: "vtick", "text-anchor": "end" }, String(v)));
    }
    const band = (W - L - R) / days.length, bw = Math.min(24, band * 0.6);
    days.forEach((d, i) => {
      const cx = L + band * i + band / 2;
      const date = new Date(d.date + "T12:00:00");
      const last = days.length - 1; // every other day, ending on "Today" (never the day squeezed beside it)
      if (i === last || ((last - i) % 2 === 0 && last - i >= 2))
        svg.appendChild(el("svg:text", { x: cx, y: H - 8, class: "vtick", "text-anchor": "middle" },
          i === days.length - 1 ? "Today" : date.toLocaleDateString([], { day: "numeric", month: "short" })));
      const g = el("svg:g", { class: "vhit" });
      const mark = d.picked ? el("svg:path", { d: barPath(cx - bw / 2, y(d.picked), bw, y(0) - y(d.picked)), class: "vbar" })
                            : el("svg:line", { x1: cx - bw / 2, x2: cx + bw / 2, y1: y(0), y2: y(0), class: "vzero" });
      const hit = el("svg:rect", { x: cx - band / 2, y: T, width: band, height: H - T - B, fill: "transparent" });
      g.append(mark, hit);
      svg.appendChild(g);
      const when = date.toLocaleDateString([], { weekday: "short", day: "numeric", month: "short" });
      hover(g, mark, `${d.picked} picked`, `${when}${d.failed ? ` · ${d.failed} failed` : ""}`);
    });
    // label only the latest day's value (the one people look for)
    const lastD = days[days.length - 1];
    if (lastD.picked) svg.appendChild(el("svg:text", { x: L + band * (days.length - 0.5), y: y(lastD.picked) - 6,
      class: "vval", "text-anchor": "middle" }, String(lastD.picked)));
    return svg;
  }
  const dayTable = () => makeTable(
    [{ label: "Day", get: (d) => d.date }, { label: "Picked", num: 1, get: (d) => d.picked }, { label: "Failed", num: 1, get: (d) => d.failed }],
    [...data.per_day].reverse());

  // ------------------------------------- learned grip per object (ranked bars)
  function gripRows() {
    return data.objects.filter((o) => o.learned_grip_n || o.avg_grip_n)
      .map((o) => ({ ...o, grip: o.learned_grip_n ?? o.avg_grip_n }))
      .sort((a, b) => b.grip - a.grip);
  }
  function gripChart(host) {
    const rows = gripRows();
    if (!rows.length) return el("div", { class: "vempty" }, "Nothing picked up yet. Grips appear here as the arm learns them.");
    const W = Math.max(320, host.clientWidth || 600), rowH = 30, LBL = Math.min(170, W * 0.36), R = 64;
    const H = rows.length * rowH + 8;
    const svg = el("svg:svg", { viewBox: `0 0 ${W} ${H}`, width: "100%", height: H, role: "img",
      "aria-label": "Lightest grip that held, per object" });
    const max = niceMax(Math.max(...rows.map((r) => r.grip)));
    const x = (v) => LBL + (W - LBL - R) * (v / max);
    svg.appendChild(el("svg:line", { x1: LBL, x2: LBL, y1: 0, y2: H - 4, class: "vbase" }));
    rows.forEach((r, i) => {
      const yy = 4 + i * rowH, bh = 14, by = yy + (rowH - bh) / 2 - 2;
      svg.appendChild(el("svg:text", { x: LBL - 10, y: by + bh / 2 + 4, class: "vlabel", "text-anchor": "end" },
        r.label.length > 24 ? r.label.slice(0, 23) + "…" : r.label));
      const g = el("svg:g", { class: "vhit" });
      const mark = el("svg:path", { d: barPath(LBL, by, Math.max(2, x(r.grip) - LBL), bh, true), class: "vbar" });
      const hit = el("svg:rect", { x: 0, y: yy, width: W, height: rowH, fill: "transparent" });
      g.append(mark, hit);
      svg.appendChild(g);
      svg.appendChild(el("svg:text", { x: x(r.grip) + 6, y: by + bh / 2 + 4, class: "vval" }, fmtN(r.grip)));
      const weight = r.weight_g ? ` · ${r.weight_note === "under" ? "under" : "about"} ${r.weight_g} g` : "";
      hover(g, mark, fmtN(r.grip), `${r.label}${r.learned_grip_n ? " (learned)" : " (average)"}${weight}`);
    });
    return svg;
  }
  const objCols = [
    { label: "Object", get: (o) => o.label },
    { label: "Picks", num: 1, get: (o) => o.picks },
    { label: "Failed", num: 1, get: (o) => o.failed },
    { label: "Slips", num: 1, get: (o) => o.slips },
    { label: "Broken", num: 1, get: (o) => o.broken },
    { label: "Avg grip", num: 1, get: (o) => fmtN(o.avg_grip_n) },
    { label: "Learned grip", num: 1, get: (o) => fmtN(o.learned_grip_n) },
    { label: "Weight", num: 1, get: (o) => (o.weight_g ? `${o.weight_note === "under" ? "<" : "~"}${o.weight_g} g` : "–") },
  ];
  const gripTable = () => makeTable(objCols.filter((c) => ["Object", "Avg grip", "Learned grip", "Weight"].includes(c.label)), gripRows());

  // ------------------------------------------------------------- render
  function tile(label, value, note) {
    const t = el("div", { class: "vtile" });
    t.append(el("div", { class: "vtlabel" }, label), el("div", { class: "vtvalue" }, value));
    if (note) t.appendChild(el("div", { class: "vtnote" }, note));
    return t;
  }

  function render() {
    const tot = data.totals;
    const body = $("statsbody");
    body.style.opacity = 1;
    const since = tot.since ? new Date(tot.since * 1000).toLocaleDateString([], { day: "numeric", month: "long", year: "numeric" }) : null;
    $("statssince").textContent = since ? `Since ${since}` : "Nothing recorded yet: use the arm and come back.";
    const kpis = el("div", { class: "vkpis" });
    kpis.append(
      tile("Objects picked up", String(tot.picks), tot.failed ? `${tot.failed} attempt${tot.failed > 1 ? "s" : ""} failed` : "no failed attempts"),
      tile("Success rate", tot.success_rate === null ? "–" : `${Math.round(tot.success_rate * 100)}%`, "of all pick attempts"),
      tile("Slips caught", String(tot.slips), "started too gently, squeezed a bit harder"),
      tile("Broken", String(tot.broken), tot.broken ? "squeezed or knocked too hard" : "nothing broken"),
      tile("Routines finished", String(tot.tasks), tot.tasks_stopped ? `${tot.tasks_stopped} stopped early` : "none stopped early"));
    const days = card("Picks per day", "Objects picked up successfully, last 14 days", dayChart, dayTable);
    const grips = card("Lightest grip that held", "Per finger, learned by touch; the next pick starts here", gripChart, gripTable);
    const objs = el("figure", { class: "vcard vwide" });
    const wrap = el("div", { class: "vbody" });
    wrap.appendChild(data.objects.length ? makeTable(objCols, data.objects) : el("div", { class: "vempty" }, "Nothing picked up yet."));
    objs.append(el("div", { class: "vtitle" }, "Every object"), wrap);
    const tasks = el("figure", { class: "vcard vwide" });
    tasks.appendChild(el("div", { class: "vtitle" }, "Recent routines"));
    if (!data.recent_tasks.length) tasks.appendChild(el("div", { class: "vempty" }, "No routines run yet."));
    for (const t of data.recent_tasks) {
      const row = el("div", { class: "vtask" });
      row.append(el("span", { class: "vicon " + (t.ok ? "ok" : "warn"), "aria-hidden": "true" }, t.ok ? "✓" : "!"),
        el("span", { class: "vtname" }, t.name || "Routine"),
        el("span", { class: "vtmeta" }, `${t.ok ? "finished" : "stopped"}${t.seconds ? ` in ${Math.round(t.seconds)} s` : ""} · ${new Date(t.t * 1000).toLocaleString([], { day: "numeric", month: "short", hour: "2-digit", minute: "2-digit" })}`));
      tasks.appendChild(row);
    }
    const grid = el("div", { class: "vgridwrap" });
    grid.append(days, grips, objs, tasks);
    body.replaceChildren(kpis, grid);
    days.redraw(); grips.redraw();
  }

  async function load() {
    $("statsbody").style.opacity = data ? 0.6 : 1; // keep the old view while refreshing
    try {
      const json = await (await fetch("/api/stats")).text();
      if (json !== lastJson) { // redraw only when something changed (keeps hover and focus)
        lastJson = json;
        data = JSON.parse(json);
        hideTip();
        render();
      }
      $("statsbody").style.opacity = 1;
    } catch (e) {
      $("statsbody").style.opacity = 1;
    }
  }
  function open() {
    view.hidden = false;
    load();
    clearInterval(timer);
    timer = setInterval(load, 5000);
    $("statsclose").focus();
  }
  function close() { view.hidden = true; clearInterval(timer); hideTip(); }
  $("statsbtn").onclick = open;
  $("statsclose").onclick = close;
  view.addEventListener("pointerdown", (e) => { if (e.target === view) close(); });
  document.addEventListener("keydown", (e) => { if (e.key === "Escape" && !view.hidden) { e.stopPropagation(); close(); } }, true);
  $("statsclear").onclick = async () => {
    if (!confirm("Clear all statistics? (Learned grips are kept; forget those in Settings.)")) return;
    await fetch("/api/stats/clear", { method: "POST", body: "{}" });
    load();
  };
  let rt = null;
  window.addEventListener("resize", () => { if (!view.hidden && data) { clearTimeout(rt); rt = setTimeout(render, 150); } });
  window.YoruStats = { open, close };
})();
