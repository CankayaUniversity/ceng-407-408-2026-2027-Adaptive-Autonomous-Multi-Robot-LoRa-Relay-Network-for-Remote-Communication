"use strict";
const $ = (id) => document.getElementById(id), el = (tag, props = {}, ...kids) => { const e = Object.assign(document.createElement(tag), props); e.append(...kids); return e; };
const COLORS = ["#257de0", "#f47230", "#00b894"], RGB = COLORS.map((c) => [1, 3, 5].map((i) => parseInt(c.slice(i, i + 2), 16) / 255));
const LINK_COLOR = ["#8a8a84", "#008a17", "#f2a600", "#d92d2e"];
const NAME = ["", "EV1", "RV2", "EV3"], TYPE = ["", "DATA", "ACK", "BEACON", "TELEM", "CMD"], TYPE_COLOR = ["", "#191919", "#008a17", "#8d8d88", "#6a4ce2", "#d92d2e"];
const WX = [[20, 0, 0, 1, 0], [40, 0, 0, 2, 0], [13, 8, 0, 6, .1], [11, 40, 0, 16, .25], [-6, 0, 3, 5, .3], [6, 0, 0, 1, 1]];
const DEMO_SEED = [55, 32, 4];

let sim, lang = "tr", L = T.tr, map = 0, seed = DEMO_SEED[0], fleet = 2, speed = 20, paused = false, wx = [...WX[0]], wxIndex = 0;
let traffic = 0, view = 0, tool = -1, toolRot = 0, gotoFor = 0, popupFor = 0, site, obstacles = [], hover = null, drag = null, mouse = [0, 0];
let F = [], shown = [], hist = [], marks = [], trails = [[], [], []], heat = null, eventSeen = 0, log = [], tour = -1, tourTimer = null, clean = false;
let auto = true, truckHere = false, nextAuto = 0, placedAt = -999, wake = 0, wakeEnd = 0; // events of the free mode, without the guided demo
let antenna = .5, txPower = 22;
const vis = { rain: 0, snow: 0, wind: 1, fog: 0, dark: 0, flash: 0 };

/* ---------- simulator access ---------- */
const mem = () => sim.memory.buffer;
function readFleet(k) {
  const a = new Float32Array(mem(), sim.snapshot(k), 100), f = { t: a[0], v: [null], l: [] };
  for (let i = 0; i < 3; i++) { const b = 1 + i * 16; f.v.push({ x: a[b], y: a[b + 1], heading: a[b + 2], moving: a[b + 3] > 0, state: a[b + 4], soc: a[b + 5], volts: a[b + 6], on: a[b + 7] > 0, odo: a[b + 8], duty: a[b + 9], batt: a[b + 13], watt: a[b + 14], pause: a[b + 15] }); }
  for (let i = 0; i < 3; i++) { const b = 49 + i * 8; f.l.push({ snr: a[b], rx: a[b + 1], los: a[b + 2] > 0, p: a[b + 3], fsnr: a[b + 4], frssi: a[b + 5], state: a[b + 6], margin: a[b + 7] }); if (i < 2 && !(f.v[i + 1].on && f.v[i + 2].on)) Object.assign(f.l[i], { state: 3, margin: -99 }); }
  const m = 73;
  Object.assign(f, { sent: a[m], done: a[m + 1], ok: a[m + 2], direct: a[m + 3], latency: a[m + 4], connected: a[m + 5], degraded: a[m + 6], floor: a[m + 14] });
  return f;
}
const refresh = () => { F = [0, 1, 2].map(readFleet); };
// Hours until the pack is empty at the average power used so far.
const hoursLeft = (v) => v.on && v.watt > 0 ? v.soc * 47 * new Float32Array(mem(), sim.weather_effects(), 8)[6] / v.watt : NaN;
const battery = (v) => { const h = hoursLeft(v), p = v.soc * 100; return pct(p > 0 && p < 1 ? "<1" : Math.round(p)) + (Number.isNaN(h) ? "" : h < 1 ? `, ${Math.max(1, Math.round(h * 60))} ${L.min}` : `, ${Math.round(h)} ${L.hour}`); };
const weakest = (f) => f.v[1].on && f.v[2].on && f.v[3].on ? Math.min(f.l[0].margin, f.l[1].margin) : NaN;

// Runs the simulation and records one chart sample per simulated 2 seconds.
let carry = 0, dead = [];
function advance(ms) {
  carry += ms;
  while (carry >= 20) {
    const now = Math.round((F[0]?.t ?? 0) * 1000), next = 2000 - now % 2000, d = Math.min(Math.floor(carry / 20) * 20, next);
    sim.step(d); carry -= d; refresh();
    if ((now + d) % 2000 === 0) {
      hist.push([F[0].t, ...F.map(weakest)]);
      if (hist.length > 5400) hist.shift();
      F.forEach((f, k) => { const p = trails[k], q = p[p.length - 1], v = f.v[2]; if (!q || Math.hypot(q[0] - v.x, q[1] - v.y) > .5) { p.push([v.x, v.y]); if (p.length > 700) p.shift(); } });
      readEvents();
      F[fleet].v.forEach((v, i) => { if (!v) return; const empty = !v.on && v.soc <= 0; if (empty && !dead[i]) { addLog(F[0].t, L.ev.empty(NAME[i])); if (i === 2) marks.push([F[0].t, L.ev.emptyShort]); } dead[i] = empty; });
      autoEvent();
    }
  }
}

function readEvents() {
  const n = sim.event_count(fleet), E = L.ev;
  for (let i = Math.max(eventSeen, n - 120); i < n; i++) {
    const d = new DataView(mem(), sim.event_at(fleet, i), 24), [t, node, type, a, b] = [0, 4, 8, 12, 16].map((o) => d.getInt32(o, true)), N = NAME[node];
    const s = type === 0 ? E.state(N, L.state[a], L.state[b]) : type === 1 ? E.link(N, NAME[a], L.linkState[b]) : type === 2 ? E.rec(N, NAME[a], b) : type === 3 ? E.fail(N, NAME[a]) : type === 4 ? E.batt(N, a)
      : type === 5 && b > 1 ? E.retry(N, b) : type === 8 ? E.chatFail(N) : type === 9 ? E.cmd(N, a, b) : type === 11 ? E.cmdFail : type === 13 ? E.duty(N) : type === 14 ? E.fix(N) : null;
    if (s) addLog(t / 1000, s);
  }
  eventSeen = n;
}
const clock = (t) => { const s = Math.floor(t), h = Math.floor(s / 3600), p = (v) => String(v).padStart(2, "0"); return (h ? h + ":" : "") + p(Math.floor(s / 60) % 60) + ":" + p(s % 60); };
function addLog(t, s) { log.push([t, s]); if (log.length > 80) log.shift(); logDirty = true; }
let logDirty = true;

function chatFrom(from, text) {
  const bytes = new TextEncoder().encode(text).slice(0, 200);
  new Uint8Array(mem(), sim.text_buffer(), 200).set(bytes);
  sim.chat(from, bytes.length, fleet);
  refresh();
}

/* ---------- site ---------- */
function reset() {
  sim.reset(map, seed);
  sim.weather(...wx); sim.radio_setup(antenna, txPower); sim.traffic(traffic * 1000);
  hist = []; marks = []; trails = [[], [], []]; log = []; eventSeen = 0; carry = 0; dead = []; heat = null; shown = []; logDirty = true; popup(0);
  truckHere = false; placedAt = -999; nextAuto = 100; wake = 0;
  refresh(); rebuild();
}
function freeRun() { reset(); advance(70000); } // skips the minute in which the vehicles are set up
function rebuild() {
  const s = new Float32Array(mem(), sim.site(), 6);
  site = { halfW: s[0], halfH: s[1], hills: s[5] > 0 }; const n = s[2];
  obstacles = Array.from({ length: n }, (_, i) => { const o = new Float32Array(mem(), sim.obstacle(i), 8); return { x: o[0], y: o[1], hx: o[2], hy: o[3], h: o[4], rot: o[5], kind: o[6] }; });
  Scene.build(site, obstacles, (x, y) => site.hills ? sim.height(x, y) : 0, paintGround);
  startHeat();
}
function paintGround(g) {
  const { halfW: w, halfH: h } = site, base = ["#b9b7ae", "#8ea06f", "#b3b27f"][map];
  g.fillStyle = base; g.fillRect(-w, -h, 2 * w, 2 * h);
  for (let i = 0; i < 900; i++) { // soil variation
    const r = (n) => { const x = Math.sin((i + 1) * n) * 43758.5; return x - Math.floor(x); };
    g.fillStyle = r(3.1) > .5 ? "#ffffff0d" : "#0000000c"; g.beginPath(); g.ellipse((r(12.9) * 2 - 1) * w, (r(78.2) * 2 - 1) * h, 12 + r(4.4) * 60, 8 + r(9.1) * 30, r(2.2) * 3, 0, 7); g.fill();
  }
  if (map === 0) { // streets between the blocks
    g.fillStyle = "#85868a";
    for (let x = -7.5; x <= 7.5; x++) g.fillRect(x * 88 - 6, -h, 12, 2 * h);
    for (let y = -4; y <= 4; y++) g.fillRect(-w, y * 88 - 6, 2 * w, 12);
    g.strokeStyle = "#e8e6dc"; g.lineWidth = .5; g.setLineDash([5, 6]); g.beginPath();
    for (let x = -7.5; x <= 7.5; x++) { g.moveTo(x * 88, -h); g.lineTo(x * 88, h); } for (let y = -4; y <= 4; y++) { g.moveTo(-w, y * 88); g.lineTo(w, y * 88); }
    g.stroke(); g.setLineDash([]);
  }
  g.fillStyle = "#00000038"; // shadows, light from the south-west
  for (const o of obstacles) {
    if (o.kind === 2) { g.save(); g.translate(o.x + 3, o.y + 3); g.rotate(o.rot); g.fillStyle = "#1e301a55"; g.fillRect(-o.hx, -o.hy, 2 * o.hx, 2 * o.hy); g.restore(); g.fillStyle = "#00000038"; continue; }
    const c = Math.cos(o.rot), s = Math.sin(o.rot), P = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([a, b]) => [o.x + a * o.hx * c - b * o.hy * s, o.y + a * o.hx * s + b * o.hy * c]), k = Math.min(o.h, 26) * .68;
    g.beginPath();
    P.forEach((p, i) => { const q = P[(i + 1) % 4]; g.moveTo(...p); g.lineTo(...q); g.lineTo(q[0] + k, q[1] + k * .9); g.lineTo(p[0] + k, p[1] + k * .9); g.closePath(); });
    P.forEach((p, i) => i ? g.lineTo(p[0] + k, p[1] + k * .9) : g.moveTo(p[0] + k, p[1] + k * .9)); g.closePath();
    g.fill("nonzero");
  }
  if ($("heat").checked && heat?.done) { g.imageSmoothingEnabled = true; g.globalAlpha = .62; g.drawImage(heat.canvas, -w, -h, 2 * w, 2 * h); g.globalAlpha = 1; }
  g.strokeStyle = "#ffffff30"; g.lineWidth = .7; g.beginPath(); // 100 m grid
  for (let x = Math.ceil(-w / 100) * 100; x <= w; x += 100) { g.moveTo(x, -h); g.lineTo(x, h); } for (let y = Math.ceil(-h / 100) * 100; y <= h; y += 100) { g.moveTo(-w, y); g.lineTo(w, y); }
  g.stroke();
}
function startHeat() { if (!$("heat").checked) { heat = null; return; } const nx = 180, ny = Math.round(nx * site.halfH / site.halfW), old = heat?.canvas; heat = { nx, ny, row: 0, data: new ImageData(nx, ny), canvas: old || el("canvas", { width: nx, height: ny }), done: !!old, fresh: false }; }
function heatWork() {
  if (!heat || heat.fresh) return;
  const { nx, ny, data } = heat, dx = 2 * site.halfW / nx;
  for (let k = 0; k < 9 && heat.row < ny; k++, heat.row++) {
    const y = -site.halfH + (heat.row + .5) * dx, r = new Float32Array(mem(), sim.heat_row(fleet, -site.halfW + dx / 2, dx, y, nx), nx);
    for (let i = 0; i < nx; i++) { const m = r[i], c = m >= 7 ? [0, 150, 40] : m >= 5 ? [150, 180, 20] : m >= 0 ? [242, 166, 0] : [217, 45, 46]; data.data.set([...c, 255], (heat.row * nx + i) * 4); }
  }
  if (heat.row >= ny) { heat.canvas.width = nx; heat.canvas.height = ny; heat.canvas.getContext("2d").putImageData(data, 0, 0); heat.done = heat.fresh = true; Scene.ground(paintGround); }
}
// Parks a truck next to RV2. A truck does not cut every link, so other places are tried until one does.
function parkTruck() {
  const f = F[fleet], first = f.l[0].margin >= f.l[1].margin ? 1 : 3, at = () => { const o = new Float32Array(mem(), sim.obstacle(new Float32Array(mem(), sim.site(), 6)[2] - 1), 8); return [o[0], o[1]]; };
  const cut = (toward, gap) => { if (sim.truck(fleet, toward, gap) < 0) return 99; refresh(); return F[fleet].l[toward === 1 ? 0 : 1].margin; };
  let best = [99, first, 9], spot = false, weak = false;
  for (const gap of [9, 14, 7, 20]) {
    for (const toward of [first, 4 - first]) {
      const m = cut(toward, gap); if (m === 99) continue;
      if (m < 2) { spot = true; break; }
      sim.remove_at(...at()); if (m < best[0]) best = [m, toward, gap];
    }
    if (spot) break;
  }
  if (!spot) { if (best[0] === 99) { refresh(); return; } weak = cut(best[1], best[2]) >= 5; }
  marks.push([f.t, L.ev.truck]); addLog(f.t, L.ev.truck); if (weak) addLog(f.t, L.ev.truckWeak);
  truckHere = true; refresh(); rebuild(); setView(1);
}
// Without the demo: one truck parks by itself while all three RV2 still stand at the same place, so the comparison is fair.
function autoEvent() {
  if (tour >= 0) return;
  if (wake && F[0].t >= wake) { if (F[fleet].v[2].state === 4) { sim.command(2, 2, 0, 0); wakeEnd = F[0].t + 60; } wake = F[0].t < wakeEnd ? F[0].t + 10 : 0; } // the stop command may still be on its way
  if (auto && !truckHere && F[0].t >= nextAuto && F[fleet].v[2].on) parkTruck();
}
function setWeather(i) { wxIndex = i; wx = [...WX[i]]; applyWeather(); marks.push([F[0].t, L.wx[i]]); addLog(F[0].t, L.ev.wx(L.wx[i])); buildControls(); }
let heatTimer;
function applyWeather() { sim.weather(...wx); refresh(); clearTimeout(heatTimer); heatTimer = setTimeout(startHeat, 250); drawEffects(); }

/* ---------- camera and pointer ---------- */
function setView(i) {
  view = i; const g = Scene.goal, wide = Math.max(1, 1.55 / (innerWidth / innerHeight));
  if (i === 1) Object.assign(g, { dist: 95, pitch: .72, yaw: -Math.PI / 2 }); else Object.assign(g, { x: clean ? 0 : site.halfW * .07, y: i === 2 ? -site.halfH * .1 : -site.halfH * .28, dist: site.halfW * 2.4 * wide * (clean ? .86 : 1), pitch: i === 2 ? 1.5 : .8, yaw: -Math.PI / 2 });
  drawSegs();
}
const over = $("over");
const carAt = (x, y) => { let best = 0, d = 30; for (let i = 1; i < 4; i++) { const v = shown[i] || F[fleet].v[i], p = Scene.project(v.x, v.y, Scene.height(v.x, v.y) + Scene.carSize() * .5); if (p) { const q = Math.hypot(p[0] - x, p[1] - y); if (q < d) { d = q; best = i; } } } return best; };
// The nearest place without a building; a vehicle dropped on a roof would otherwise stay where it was.
function freeSpot(x, y) {
  for (let r = 0; r <= 60; r += 1.5) for (let k = 0; k < (r ? 16 : 1); k++) { const q = [x + r * Math.cos(k * Math.PI / 8), y + r * Math.sin(k * Math.PI / 8)]; if (Math.abs(q[0]) < site.halfW && Math.abs(q[1]) < site.halfH && !sim.blocked(...q)) return q; }
  return null;
}
over.addEventListener("pointerdown", (e) => {
  over.setPointerCapture(e.pointerId);
  const id = tool < 0 && !gotoFor && e.button === 0 ? carAt(e.offsetX, e.offsetY) : 0;
  drag = { id, x: e.offsetX, y: e.offsetY, moved: 0, pan: e.button !== 0 || e.shiftKey };
});
over.addEventListener("pointermove", (e) => {
  mouse = [e.offsetX, e.offsetY]; hover = Scene.pick(...mouse);
  if (!drag) return;
  const dx = e.offsetX - drag.x, dy = e.offsetY - drag.y, g = Scene.goal; drag.x = e.offsetX; drag.y = e.offsetY; drag.moved += Math.abs(dx) + Math.abs(dy);
  if (drag.moved < 5) return;
  over.classList.add("drag");
  if (drag.id) return;
  if (drag.pan) { const k = g.dist / innerHeight * .9; g.x += (dx * Math.sin(g.yaw) + dy * Math.cos(g.yaw)) * k; g.y += (-dx * Math.cos(g.yaw) + dy * Math.sin(g.yaw)) * k; if (view === 1) { view = -1; drawSegs(); } }
  else { g.yaw -= dx * .005; g.pitch = Math.min(1.52, Math.max(.12, g.pitch + dy * .004)); }
});
over.addEventListener("pointerup", (e) => {
  over.classList.remove("drag");
  const d = drag, p = Scene.pick(e.offsetX, e.offsetY); drag = null;
  if (!d || !p) return;
  if (d.id && d.moved >= 5) { const q = freeSpot(...p); if (q) { sim.place(d.id, ...q); placedAt = F[0].t; trails = [[], [], []]; addLog(F[0].t, L.ev.placed(NAME[d.id])); refresh(); startHeat(); if (d.id === 2) setView(1); } return; }
  if (d.moved >= 5) return;
  if (gotoFor) { sim.command(gotoFor, 3, ...p); gotoFor = 0; over.classList.remove("tool"); drawHint(); return; }
  if (tool >= 0) {
    if (tool === 5) sim.remove_at(...p); else if (!F[fleet].v.some((v) => v && Math.hypot(v.x - p[0], v.y - p[1]) < 3)) sim.add(tool, ...p, toolRot);
    refresh(); rebuild(); return;
  }
  popup(d.id);
});
over.addEventListener("pointercancel", () => { drag = null; });
over.addEventListener("contextmenu", (e) => e.preventDefault());
over.addEventListener("wheel", (e) => { e.preventDefault(); Scene.goal.dist = Math.min(4500, Math.max(14, Scene.goal.dist * Math.exp(e.deltaY * .0012))); }, { passive: false });
over.addEventListener("dblclick", (e) => { const p = Scene.pick(e.offsetX, e.offsetY); if (p) { Object.assign(Scene.goal, { x: p[0], y: p[1], dist: Math.min(Scene.goal.dist, 220) }); view = -1; popup(0); drawSegs(); } });
addEventListener("keydown", (e) => {
  if (e.target.matches("input:not([type=checkbox]):not([type=range])") || e.ctrlKey || e.metaKey || e.altKey) return;
  const k = e.key.toLowerCase();
  if (k === " ") { e.preventDefault(); if (e.target.matches("button, summary")) e.target.blur(); paused = !paused; drawSegs(); } else if (k >= "1" && k <= "3") setView(+k - 1); else if (k === "h") toggleClean(); else if (k === "t") parkTruck();
  else if (k === "r") toolRot += Math.PI / 8; else if (k === "escape") { tool = -1; gotoFor = 0; over.classList.remove("tool"); popup(0); $("results").hidden = true; buildControls(); }
  else if (tour >= 0 && (k === "arrowright" || k === "pagedown")) { if (tour < L.steps.length - 1) goTour(tour + 1); } else if (tour > 0 && (k === "arrowleft" || k === "pageup")) goTour(tour - 1);
});

function popup(id) {
  popupFor = id; const p = $("popup"); p.hidden = !id; if (!id) return;
  const v = F[fleet].v[id], b = (t, f) => el("button", { textContent: t, onclick: () => { f(); refresh(); popup(id); } });
  p.replaceChildren(el("div", { className: "row" }, el("b", { textContent: NAME[id] }), el("button", { textContent: "✕", title: L.close, onclick: () => popup(0) })),
    slider(L.battery, 0, 100, 1, Math.round(v.soc * 100), (x) => `${x}%`, (x) => sim.charge(id, x / 100)),
    el("div", { className: "grid2" }, b(L.stop, () => sim.command(id, 1, 0, 0)), b(L.resume, () => sim.command(id, 2, 0, 0)), b(v.on ? L.powerOff : L.powerOn, () => { if (!v.on && v.soc <= 0) sim.charge(id, 1); sim.power(id, v.on ? 0 : 1); }),
      el("button", { textContent: L.goto, onclick: () => { gotoFor = id; popup(0); over.classList.add("tool"); drawHint(); } })));
}

/* ---------- controls ---------- */
function slider(name, min, max, step, value, fmt, on) {
  const out = el("output", { textContent: fmt(+(+value).toFixed(2)) }), i = el("input", { type: "range", min, max, step, value, ariaLabel: name });
  i.oninput = () => { out.textContent = fmt(+i.value); on(+i.value); };
  return el("div", { className: "slider" }, el("span", { textContent: name }), out, i);
}
const seg = (id, names, active, on) => $(id).replaceChildren(...names.map((n, i) => { const b = el("button", { textContent: n, className: i === active ? "on" : "", onclick: () => on(i) }); b.setAttribute("aria-pressed", i === active); return b; }));
const SPEEDS = [1, 5, 20, 100];
function drawSegs() {
  seg("speeds", [paused ? L.play : L.pause, ...SPEEDS.map((s) => "×" + s)], paused ? 0 : SPEEDS.indexOf(speed) + 1, (i) => { if (i === 0) paused = !paused; else { speed = SPEEDS[i - 1]; paused = false; } drawSegs(); });
  seg("views", L.views, view, setView);
}
function drawHint() { $("toolHint").textContent = gotoFor ? L.gotoHint : tool >= 0 ? L.toolHint : L.moveHint; }
function drawEffects() {
  const e = [...new Float32Array(mem(), sim.weather_effects(), 8)], v = [`${e[0].toFixed(4)} dB/km`, `${e[1].toFixed(1)} dB`, `×${e[2].toFixed(2)}`, `${e[3].toFixed(1)} dB`, `%${Math.round(e[4] * 100)}`, `×${e[5].toFixed(2)}`, `%${Math.round(e[6] * 100)}`, `${e[7].toFixed(0)} s`].map((s) => lang === "en" ? s.replace(/^%(\d+)/, "$1%") : s);
  $("fx").replaceChildren(...L.fx.flatMap((n, i) => [el("dt", { textContent: n }), el("dd", { textContent: v[i] })]));
}
function buildControls() {
  seg("maps", L.maps, map, (i) => { map = i; seed = DEMO_SEED[i]; freeRun(); setView(0); buildControls(); });
  seg("wx", L.wx, wxIndex, setWeather);
  const s = (i, n, a, b, st, u) => slider(n, a, b, st, wx[i], (x) => `${x} ${u}`, (x) => { wx[i] = x; if (i === 1 || i === 2) wx[4] = Math.min(.3, x / 100); wxIndex = -1; $("wx").querySelector(".on")?.classList.remove("on"); applyWeather(); });
  $("sliders").replaceChildren(s(0, L.temp, -20, 45, 1, "°C"), s(1, L.rain, 0, 80, 1, "mm/h"), s(2, L.snow, 0, 6, .5, "mm/h"), s(3, L.wind, 0, 25, 1, "m/s"));
  seg("tools", L.tools, tool, (i) => { tool = tool === i ? -1 : i; gotoFor = 0; over.classList.toggle("tool", tool >= 0); buildControls(); });
  const radio = () => { sim.radio_setup(antenna, txPower); refresh(); clearTimeout(heatTimer); heatTimer = setTimeout(startHeat, 250); };
  $("radio").replaceChildren(slider(L.antenna, .1, 2, .05, antenna, (x) => `${x.toFixed(2)} m`, (x) => { antenna = x; radio(); }), slider(L.power, -9, 22, 1, txPower, (x) => `${x} dBm`, (x) => { txPower = x; radio(); }));
  seg("strategies", L.strat, fleet, setFleet);
  $("strategies").querySelectorAll("button").forEach((b, i) => b.prepend(Object.assign(el("i", { className: "sw" }), { style: `background:${COLORS[i]}` })));
  $("strategyHint").textContent = L.stratHint[fleet];
  $("heatLegend").replaceChildren(...L.heatL.map((n, i) => el("span", {}, Object.assign(el("i"), { style: `background:${LINK_COLOR[i + 1]}` }), n)));
  $("traffic").replaceChildren(slider(L.traffic, 0, 120, 10, traffic, (x) => x ? L.every(x) : L.off, (x) => { traffic = x; sim.traffic(x * 1000); }));
  drawHint(); drawEffects(); drawSegs();
}
function setFleet(i) { fleet = i; eventSeen = 0; log = marks.map((m) => [...m]); readEvents(); log.sort((a, b) => a[0] - b[0]); shown = []; buildControls(); startHeat(); }
function toggleClean() { clean = !clean; document.body.classList.toggle("clean", clean); $("hide").textContent = clean ? L.show : L.hide; if (view >= 0) setView(view); }
function setLang(l) {
  lang = l; L = T[l]; document.documentElement.lang = l; document.title = L.title;
  document.querySelectorAll("[data-i]").forEach((e) => { e.textContent = L[e.dataset.i]; }); document.querySelectorAll("[data-t]").forEach((e) => { e.title = L[e.dataset.t]; });
  if (clean) $("hide").textContent = L.show;
  $("lang").textContent = l === "tr" ? "English" : "Türkçe"; $("strategies").title = "";
  buildControls(); setFleet(fleet); if (tour >= 0) drawCard(); drawResults(); popup(0);
}

/* ---------- panels ---------- */
const pct = (v) => lang === "tr" ? `%${v}` : `${v}%`;
const cache = {};
function html(id, s) { if (cache[id] !== s) { cache[id] = s; $(id).innerHTML = s; } }
let openLink = -1;
function drawPanels() {
  const f = F[fleet];
  $("clock").textContent = clock(f.t);
  html("links", [0, 1].map((i) => {
    const l = f.l[i], a = NAME[i + 1], b = NAME[i + 2], m = Math.max(0, Math.min(30, l.margin)), c = LINK_COLOR[l.state], known = l.state === 1 || l.state === 2;
    let why = "";
    if (openLink === i) { const g = [...new Float32Array(mem(), sim.link_budget(fleet, i + 1, i + 2), 11)], v = [g[1], g[3], g[4], g[2], g[5], -g[6], g[7]]; why = `<dl><dt>${Math.round(g[0])} m, ${l.los ? L.los : L.nlos}</dt><dd>${txPower} dBm</dd>${L.budget.map((n, k) => `<dt>${n}</dt><dd>${v[k] > 0.05 ? "−" : v[k] < -.05 ? "+" : ""}${Math.abs(v[k]).toFixed(1)} dB</dd>`).join("")}<dt>RSSI</dt><dd>${g[8].toFixed(0)} dBm</dd></dl>`; }
    return `<div class="link" style="--c:${c}"><div class="row"><b>${a} – ${b}</b><span class="state">${L.linkState[l.state]}</span></div><div class="meter"><i style="width:${m / .3}%"></i><b style="left:${5 / .3}%"></b></div><div class="row small num"><span>SNR ${known ? l.fsnr.toFixed(1) : "–"} dB, RSSI ${known ? l.frssi.toFixed(0) : "–"} dBm</span><button class="small" data-link="${i}">${openLink === i ? "▴" : L.why}</button></div>${why}</div>`;
  }).join("") + `<div class="row small link"><span>${L.direct}</span><span class="num">${L.margin} ${f.l[2].margin.toFixed(0)} dB</span></div>`);
  html("cars", [1, 2, 3].map((i) => { const v = f.v[i]; return `<div class="car" data-car="${i}"><b>${NAME[i]}</b><span>${v.on ? L.state[v.state] : L.offl}${v.on && v.pause > 0 ? `<br><span class="small">${L.retry(clock(v.pause))}</span>` : i === 2 && v.on && v.state === 1 ? `<br><span class="small">${fleet === 0 ? L.fixedStays : f.t - placedAt < 45 ? L.measuring : f.l[0].state === 1 && f.l[1].state === 1 ? L.idle : L.checking}</span>` : ""}</span><span class="num small"><i class="cell"><i style="width:${v.soc * 100}%;background:${v.soc > .19 ? LINK_COLOR[1] : v.soc > .06 ? LINK_COLOR[2] : LINK_COLOR[3]}"></i></i>${battery(v)}<br>${v.volts.toFixed(1)} V · ${L.duty} ${pct((v.duty / 36).toFixed(1))}</span></div>`; }).join(""));
  html("compare", `<table><thead><tr>${L.cols.map((c) => `<th>${c}</th>`).join("")}</tr></thead><tbody>${F.map((q, k) => { const m = weakest(q); return `<tr data-fleet="${k}" class="${k === fleet ? "sel" : ""}"><td><i class="sw" style="background:${COLORS[k]}"></i>${L.stratLong[k]}</td><td>${Number.isNaN(m) ? "–" : m.toFixed(1) + " dB"}</td><td>${q.ok}/${q.done}</td><td>${pct(Math.round(q.degraded * 100))}</td><td>${q.v[2].odo.toFixed(0)} m</td><td>${battery(q.v[2])}</td></tr>`; }).join("")}<tr><td>${L.noRelay}</td><td>${f.l[2].margin.toFixed(1)} dB</td><td>${f.direct}/${f.sent}</td><td></td><td></td><td></td></tr></tbody></table>`);
  if (logDirty) { logDirty = false; $("log").replaceChildren(...log.slice().reverse().map(([t, s]) => el("li", {}, el("time", { textContent: clock(t) }), s))); }
  drawChat();
}
function drawChat() {
  const n = sim.msg_count(fleet), out = { 1: [], 3: [] };
  for (let i = Math.max(0, n - 40); i < n; i++) {
    const p = sim.msg_at(fleet, i), d = new DataView(mem(), p, 12), src = d.getUint8(6), st = d.getUint8(7), lat = d.getFloat32(8, true), raw = new Uint8Array(mem(), p + 12, 201);
    let text = raw[0] === 1 ? L.auto[raw[1] - 48] : new TextDecoder().decode(raw.subarray(0, raw.indexOf(0)));
    text = text.replace(/[&<>]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;" }[c]));
    const s = st === 1 ? L.sending : st === 2 ? `✓ ${L.delivered}, ${lat.toFixed(1)} ${L.sec}` : `✕ ${lat >= 0 ? L.arrivedNoAck : L.failed}`;
    out[src].push(`<div class="msg mine${st === 3 ? " failed" : ""}">${text}<span>${s}</span></div>`);
    if (lat >= 0) out[4 - src].push(`<div class="msg">${text}<span>EV${src}</span></div>`);
  }
  for (const k of [1, 3]) { const s = out[k].join(""), id = "msgs" + k; if (cache[id] !== s) { html(id, s); $(id).scrollTop = 1e6; } }
}
$("links").onclick = (e) => { const i = e.target.dataset.link; if (i !== undefined) { openLink = openLink === +i ? -1 : +i; drawPanels(); } };
$("cars").onclick = (e) => { const c = e.target.closest("[data-car]"); if (c) popup(+c.dataset.car); };
$("compare").onclick = (e) => { const r = e.target.closest("[data-fleet]"); if (r) setFleet(+r.dataset.fleet); };
document.querySelectorAll("form").forEach((f) => { f.onsubmit = (e) => { e.preventDefault(); const i = f.querySelector("input"); if (i.value.trim()) chatFrom(+f.dataset.from, i.value.trim()); i.value = ""; }; });

/* ---------- timeline chart ---------- */
let chartHover = null;
$("chart").onpointermove = (e) => { chartHover = e.offsetX; }; $("chart").onpointerleave = () => { chartHover = null; $("tip").hidden = true; };
function drawChart() {
  const c = $("chart"), dpr = devicePixelRatio || 1, w = c.clientWidth, h = c.clientHeight; if (!w) return;
  if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); }
  const g = c.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, w, h); g.font = "11px system-ui, sans-serif";
  const t1 = Math.max(300, F[0].t), t0 = Math.max(0, t1 - 1500), lo = -10, hi = 30, x0 = 26, y0 = 6, y1 = h - 17, X = (t) => x0 + (t - t0) / (t1 - t0) * (w - x0 - 6), Y = (v) => y1 - (Math.max(lo, Math.min(hi, v)) - lo) / (hi - lo) * (y1 - y0);
  g.fillStyle = "#f2a60024"; g.fillRect(x0, Y(5), w - x0 - 6, Y(0) - Y(5)); g.fillStyle = "#d92d2e1c"; g.fillRect(x0, Y(0), w - x0 - 6, y1 - Y(0));
  g.fillStyle = "#5c5c5c"; g.strokeStyle = "#dcdcd6"; g.lineWidth = 1; g.textAlign = "right"; g.textBaseline = "middle";
  for (const v of [0, 5, 15, 25]) { g.fillText(v, x0 - 5, Y(v)); g.beginPath(); g.moveTo(x0, Y(v)); g.lineTo(w - 6, Y(v)); g.stroke(); }
  g.textAlign = "left"; g.fillText(L.linkState[2], x0 + 4, Y(2.5)); g.fillText(L.linkState[3], x0 + 4, Y(-5));
  g.textAlign = "center"; g.textBaseline = "alphabetic";
  const dt = [60, 120, 300, 600].find((q) => q / (t1 - t0) * (w - x0) > 46) || 900; for (let t = Math.ceil(t0 / dt) * dt; t <= t1; t += dt) if (X(t) < w - 16) g.fillText(clock(t), X(t), h - 4);
  g.strokeStyle = "#5c5c5c"; g.setLineDash([3, 3]);
  let lastX = -99; for (const [t, s] of marks) if (t >= t0) { const x = X(t); g.beginPath(); g.moveTo(x, y0); g.lineTo(x, y1); g.stroke(); if (x - lastX > 60) { g.textAlign = x > w - 90 ? "right" : "left"; g.fillText(s, x + (x > w - 90 ? -4 : 4), y0 + 9); lastX = x; } }
  g.setLineDash([]); g.lineWidth = 2; g.lineJoin = "round";
  const from = hist.findIndex((p) => p[0] >= t0);
  for (const k of [0, 1, 2].sort((a, b) => (a === fleet) - (b === fleet))) { g.strokeStyle = COLORS[k]; g.beginPath(); let pen = false; for (let i = Math.max(0, from); i < hist.length; i++) { const v = hist[i][k + 1]; if (Number.isNaN(v)) { pen = false; continue; } pen ? g.lineTo(X(hist[i][0]), Y(v)) : g.moveTo(X(hist[i][0]), Y(v)); pen = true; } g.stroke(); }
  if (chartHover !== null && hist.length && chartHover >= x0) {
    const t = t0 + (chartHover - x0) / (w - x0 - 6) * (t1 - t0), p = hist.reduce((a, b) => Math.abs(b[0] - t) < Math.abs(a[0] - t) ? b : a), x = X(p[0]);
    g.strokeStyle = "#191919"; g.lineWidth = 1; g.beginPath(); g.moveTo(x, y0); g.lineTo(x, y1); g.stroke();
    const tip = $("tip"); tip.hidden = false; tip.innerHTML = `<b>${clock(p[0])}</b><br>` + [0, 1, 2].map((k) => `<i class="sw" style="background:${COLORS[k]}"></i>${L.stratLong[k]}: <b>${Number.isNaN(p[k + 1]) ? "–" : p[k + 1].toFixed(1) + " dB"}</b>`).join("<br>");
    tip.style.left = Math.min(x + 22, w - tip.offsetWidth) + "px"; tip.style.top = "26px";
  }
}

/* ---------- overlay: links, packets, labels, weather ---------- */
const og = over.getContext("2d");
let drops = Array.from({ length: 700 }, () => [Math.random(), Math.random(), .5 + Math.random() * .5]);
const still = matchMedia("(prefers-reduced-motion: reduce)").matches;
function label(text, x, y, color, sub) {
  og.font = "600 13px system-ui, sans-serif"; const w = Math.max(og.measureText(text).width, sub ? (og.font = "12px system-ui, sans-serif", og.measureText(sub).width) : 0) + 14, h = sub ? 34 : 20;
  og.fillStyle = "#ffffffee"; og.strokeStyle = color; og.lineWidth = 2; og.beginPath(); og.roundRect(x - w / 2, y - h, w, h, 5); og.fill(); og.stroke();
  og.textAlign = "center"; og.textBaseline = "middle"; og.fillStyle = "#191919"; og.font = "600 13px system-ui, sans-serif"; og.fillText(text, x, y - h + 10.5); if (sub) { og.font = "12px system-ui, sans-serif"; og.fillText(sub, x, y - 9.5); }
}
function drawOverlay(dt) {
  const dpr = Math.min(devicePixelRatio || 1, 2), [W, H] = Scene.size(), f = F[fleet], now = f.t * 1000;
  if (over.width !== Math.round(W * dpr) || over.height !== Math.round(H * dpr)) { over.width = Math.round(W * dpr); over.height = Math.round(H * dpr); }
  og.setTransform(dpr, 0, 0, dpr, 0, 0); og.clearRect(0, 0, W, H);
  const top = (i, up = 1.45) => { const v = shown[i]; return [v.x, v.y, Scene.height(v.x, v.y) + Scene.carSize() * up]; };
  const line = (pts) => { og.beginPath(); let pen = false; for (const p of pts) { const q = Scene.project(...p); if (!q) { pen = false; continue; } pen ? og.lineTo(q[0], q[1]) : og.moveTo(q[0], q[1]); pen = true; } og.stroke(); };
  const arc = (a, b, t) => { const lift = Math.hypot(a[0] - b[0], a[1] - b[1]) * .055 * 4 * t * (1 - t); return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t + lift]; };

  trails.forEach((p, k) => { if (p.length < 2 || (k !== fleet && !$("ghosts").checked)) return; og.strokeStyle = COLORS[k]; og.lineWidth = k === fleet ? 3 : 2; og.globalAlpha = k === fleet ? .9 : .6; line(p.map(([x, y]) => [x, y, Scene.height(x, y) + .1])); });
  og.globalAlpha = 1;
  for (let i = 0; i < 2; i++) { // links
    if (!f.v[i + 1].on || !f.v[i + 2].on) continue;
    const a = top(i + 1), b = top(i + 2), l = f.l[i], pts = Array.from({ length: 25 }, (_, k) => arc(a, b, k / 24));
    og.setLineDash(l.los ? [] : [9, 7]); og.strokeStyle = "#ffffffb0"; og.lineWidth = 7; line(pts); og.strokeStyle = LINK_COLOR[l.state]; og.lineWidth = 4; line(pts); og.setLineDash([]);
    const m = Scene.project(...arc(a, b, .5)); if (m && view !== 1) label(`SNR ${l.snr.toFixed(0)} dB`, m[0], m[1] - 8, LINK_COLOR[l.state], L.linkState[l.state]);
  }
  if (!f.v[2].on) { og.strokeStyle = LINK_COLOR[3]; og.lineWidth = 3; og.setLineDash([4, 9]); const a = top(1), b = top(3); line(Array.from({ length: 25 }, (_, k) => arc(a, b, k / 24))); og.setLineDash([]); }

  for (let i = Math.max(0, sim.air_count(fleet) - 12), n = sim.air_count(fleet); i < n; i++) { // packets on the air
    const p = sim.air_at(fleet, i), d = new DataView(mem(), p, 64), I = (o) => d.getInt32(o, true), t0 = I(0), t1 = I(4), src = I(8), type = I(12); if (now > t1 + 350 * Math.min(speed, 8) || now < t0) continue;
    const u = Math.min(1, (now - t0) / (t1 - t0)), v = shown[src]; og.strokeStyle = TYPE_COLOR[type]; og.lineWidth = 2.5;
    for (let r = 0; r < 3; r++) { const q = (u * 2.2 + r / 3) % 1, R = Scene.cam.dist * .16 * q; og.globalAlpha = (1 - q) * .55 * (now > t1 ? .3 : 1); og.beginPath(); for (let k = 0; k <= 40; k++) { const a = k / 40 * 6.2832, x = v.x + R * Math.cos(a), y = v.y + R * Math.sin(a), s = Scene.project(x, y, Scene.height(x, y) + .5); if (s) k ? og.lineTo(s[0], s[1]) : og.moveTo(s[0], s[1]); } og.stroke(); }
    og.globalAlpha = 1;
    for (let r = 1; r < 4; r++) {
      if (r === src || Math.abs(r - src) > 1 && f.v[2].on || !f.v[r].on && now > t1) continue;
      const a = top(src), b = top(r), s = Scene.project(...arc(a, b, u)), res = I(32 + 4 * r); if (!s) continue;
      const bad = now >= t1 && res !== 1, w = type === 3 ? 12 : 48;
      og.fillStyle = bad ? "#d92d2e" : TYPE_COLOR[type]; og.beginPath(); if (type === 3) og.arc(s[0], s[1], 5, 0, 7); else og.roundRect(s[0] - w / 2, s[1] - 9, w, 18, 5); og.fill(); og.strokeStyle = "#fff"; og.lineWidth = 1.5; og.stroke();
      if (type !== 3 || bad) { og.fillStyle = "#fff"; og.font = "600 11px system-ui, sans-serif"; og.textAlign = "center"; og.textBaseline = "middle"; og.fillText(bad ? "✕" : TYPE[type], s[0], s[1] + .5); }
    }
  }
  if ($("ghosts").checked) F.forEach((q, k) => { if (k === fleet) return; const v = q.v[2], s = Scene.project(v.x, v.y, Scene.height(v.x, v.y)); if (!s || Math.hypot(v.x - f.v[2].x, v.y - f.v[2].y) < Scene.cam.dist * .012) return; og.fillStyle = COLORS[k]; og.strokeStyle = "#fff"; og.lineWidth = 2; og.beginPath(); og.arc(s[0], s[1], 6, 0, 7); og.fill(); og.stroke(); if (view === 1) label(L.strat[k], s[0] + (k === (fleet + 1) % 3 ? -48 : 48), s[1] + 10, COLORS[k]); });
  for (let i = 1; i < 4; i++) { const s = Scene.project(...top(i, 1.9)); if (s) label(NAME[i], s[0], s[1], i === 2 ? COLORS[fleet] : "#191919", f.v[i].on ? L.state[f.v[i].state] : L.offl); }
  if (drag?.id && drag.moved >= 5 && hover) { const s = Scene.project(hover[0], hover[1], Scene.height(...hover)); og.strokeStyle = sim.blocked(...hover) ? "#d92d2e" : "#191919"; og.lineWidth = 3; og.beginPath(); og.ellipse(s[0], s[1], 20, 11, 0, 0, 7); og.stroke(); label(NAME[drag.id], s[0], s[1] - 16, "#191919"); }
  else if (tool >= 0 && tool < 5 && hover) { const [hx, hy] = [[16, 10], [9, 7], [22, 18], [6, 1.3], [14, .4]][tool], c = Math.cos(toolRot), s = Math.sin(toolRot); og.strokeStyle = "#191919"; og.lineWidth = 2.5; line([[-1, -1], [1, -1], [1, 1], [-1, 1], [-1, -1]].map(([a, b]) => { const x = hover[0] + a * hx * c - b * hy * s, y = hover[1] + a * hx * s + b * hy * c; return [x, y, Scene.height(x, y)]; })); }
  // rain and snow
  const slant = Math.min(.5, vis.wind * .028), run = paused || still ? 0 : dt;
  if (vis.rain > .3) { const n = Math.min(700, vis.rain * 16 + 60); og.strokeStyle = "#dfe9f2"; og.lineWidth = 1.2; og.globalAlpha = .55; og.beginPath(); for (let i = 0; i < n; i++) { const d = drops[i]; d[1] += run * 1.9 * d[2]; d[0] += run * 1.9 * slant * d[2]; if (d[1] > 1) { d[1] -= 1; d[0] = Math.random() * 1.3 - .3; } const x = d[0] * W, y = d[1] * H, l = 17 * d[2]; og.moveTo(x, y); og.lineTo(x + slant * l * W / H, y + l); } og.stroke(); og.globalAlpha = 1; }
  if (vis.snow > .1) { const n = Math.min(500, vis.snow * 130); og.fillStyle = "#fff"; for (let i = 0; i < n; i++) { const d = drops[i]; d[1] += run * .13 * d[2]; d[0] += run * (.1 * slant + .02 * Math.sin(d[1] * 20 + i)); if (d[1] > 1) { d[1] -= 1; d[0] = Math.random() * 1.2 - .1; } og.beginPath(); og.arc(d[0] * W, d[1] * H, 2.6 * d[2], 0, 7); og.fill(); } }
}

/* ---------- guided demo ---------- */
function stage(o) { // every step starts from a defined situation, so "back" works too
  clearTimeout(tourTimer); $("results").hidden = true; tool = -1; gotoFor = 0; over.classList.remove("tool");
  map = 0; seed = DEMO_SEED[0]; wx = [...WX[0]]; wxIndex = 0; traffic = 0; antenna = .5; txPower = 22; $("heat").checked = !!o.heat; $("heatLegend").hidden = !o.heat; fleet = 2; paused = false; speed = o.speed; document.querySelector("#left details").open = false;
  reset(); buildControls(); setView(o.view);
}
const TOUR = [
  () => { stage({ view: 0, speed: 5 }); sim.power(2, 0); advance(2000); chatFrom(1, L.auto[0]); },
  () => { stage({ view: 0, speed: 1 }); advance(62000); chatFrom(1, L.auto[0]); tourTimer = setTimeout(() => chatFrom(3, L.auto[1]), 7000); },
  () => { stage({ view: 2, speed: 5, heat: true }); advance(62000); },
  () => { stage({ view: 1, speed: 20 }); advance(120000); sim.traffic((traffic = 40) * 1000); buildControls(); parkTruck(); },
  () => { stage({ view: 1, speed: 20 }); advance(120000); sim.traffic((traffic = 40) * 1000); buildControls(); parkTruck(); advance(600000); },
  () => { stage({ view: 0, speed: 20 }); sim.traffic((traffic = 40) * 1000); advance(120000); setWeather(3); $("fx").parentElement.open = true; },
  () => { stage({ view: 0, speed: 1 }); advance(90000); sim.command(2, 1, 0, 0); tourTimer = setTimeout(() => chatFrom(1, L.auto[5]), 5000); },
  () => { stage({ view: 0, speed: 20 }); sim.traffic((traffic = 40) * 1000); buildControls(); advance(90000); sim.charge(2, .0012); },
  () => { stage({ view: 0, speed: 5 }); $("results").hidden = false; },
];
function goTour(i) { tour = i; TOUR[i](); refresh(); drawCard(); }
function endTour() { // some steps leave RV2 off, stopped or empty; the free mode needs it working
  tour = -1; clearTimeout(tourTimer); $("card").hidden = true;
  const v = F[fleet].v[2];
  if (v.soc < .2) sim.charge(2, 1);
  if (!v.on) sim.power(2, 1); else { wake = F[0].t + 4; wakeEnd = wake + 60; }
  if (!traffic) sim.traffic((traffic = 40) * 1000);
  speed = 20; nextAuto = F[0].t + (v.on ? 60 : 120); buildControls(); refresh();
}
function drawCard() {
  const c = $("card"), n = L.steps.length, last = tour === n - 1; c.hidden = last;
  $("results").querySelector(".tourEnd")?.remove();
  if (last) return;
  c.replaceChildren(el("h2", { textContent: L.steps[tour][0] }), el("p", { textContent: L.steps[tour][1] }),
    el("div", { className: "row" }, el("button", { textContent: L.end, onclick: endTour }), el("span", { className: "small", textContent: L.step(tour + 1, n) }),
      el("span", {}, el("button", { textContent: L.back, disabled: tour === 0, onclick: () => goTour(tour - 1) }), " ", el("button", { textContent: L.next, className: "primary", onclick: () => goTour(tour + 1) }))));
}

/* ---------- results of the batch experiments ---------- */
const DATA = JSON.parse($("resultData").textContent), KEYS = ["fixed", "documented", "adaptive"], MAPS = ["city", "forest", "field"];
function drawResults() {
  const bars = (key) => MAPS.map((m, i) => `<h4>${L.maps[i]}</h4>` + KEYS.map((s, k) => { const r = DATA[key(m)][s], a = Math.max(0, r.pdr - r.pdr_ci), b = Math.min(100, r.pdr + r.pdr_ci); return `<div class="bar" title="${L.stratLong[k]}: ${r.pdr} ± ${r.pdr_ci}"><span>${L.strat[k]}</span><span class="track"><i style="width:${r.pdr}%;background:${COLORS[k]}"></i><u style="left:${a}%;width:${b - a}%"></u><b style="left:90%"></b></span><b class="num">${pct(r.pdr.toFixed(1))}</b></div>`; }).join("")).join("");
  const wxNames = ["clear", "hot", "rain", "storm", "snow", "fog"];
  $("results").innerHTML = `<button class="close">✕ ${L.close}</button><h2>${L.resTitle}</h2><p>${L.resIntro(DATA.A_city.runs)}</p><ul>${L.findings(DATA).map((s) => `<li>${s}</li>`).join("")}</ul>
    <p class="hint">${L.resNote}</p><div class="cols"><div><h3>${L.resA}</h3>${bars((m) => "A_" + m)}</div><div><h3>${L.resB}</h3>${bars((m) => `W_${m}_clear`)}</div></div>
    <h3>${L.resBatt}</h3><table class="narrow"><thead><tr><th></th>${L.strat.map((s) => `<th>${s}</th>`).join("")}</tr></thead><tbody>${[...MAPS, "motor3"].map((m, i) => `<tr><td>${i < 3 ? L.maps[i] : L.motor3}</td>${DATA.BATTERY[m].map((h) => `<td>${Math.round(h)} ${L.hour}</td>`).join("")}</tr>`).join("")}</tbody></table><p class="hint">${L.battNote(DATA.BATTERY)}</p>
    <h3>${L.resWx}</h3><table><thead><tr><th></th>${L.wx.map((w) => `<th>${w}</th>`).join("")}</tr></thead><tbody>${MAPS.map((m, i) => KEYS.map((s, k) => `<tr><td><i class="sw" style="background:${COLORS[k]}"></i>${L.maps[i]}, ${L.strat[k].toLocaleLowerCase(lang)}</td>${wxNames.map((w) => `<td>${DATA[`W_${m}_${w}`][s].pdr.toFixed(1)}</td>`).join("")}</tr>`).join("")).join("")}</tbody></table><p class="hint">${L.limits}</p>`;
  $("results").querySelector(".close").onclick = () => { $("results").hidden = true; if (tour >= 0) endTour(); };
}

/* ---------- main loop ---------- */
let last = 0, slow = 0;
const SKY = [[.72, .82, .9], [.45, .5, .55]];
function frame(t) {
  const dt = Math.min(.1, (t - last) / 1000 || 0); last = t;
  if (!paused && $("results").hidden) advance(dt * 1000 * speed);
  const f = F[fleet], k = speed > 5 ? 1 : 1 - Math.exp(-dt * 9);
  for (let i = 1; i < 4; i++) { const v = f.v[i], s = shown[i]; if (!s || Math.hypot(v.x - s.x, v.y - s.y) > 30) shown[i] = { ...v }; else { s.x += (v.x - s.x) * k; s.y += (v.y - s.y) * k; s.heading += Math.atan2(Math.sin(v.heading - s.heading), Math.cos(v.heading - s.heading)) * k; } }
  if (view === 1) { Scene.goal.x = shown[2].x; Scene.goal.y = shown[2].y - (tour >= 0 ? Scene.goal.dist * .13 : 0); }
  const e = 1 - Math.exp(-dt * 1.5), to = { rain: wx[1], snow: wx[2], wind: wx[3], fog: wx[4], dark: Math.min(.55, wx[1] / 60 + wx[2] / 12 + wx[4] * .2) };
  for (const q in to) vis[q] += (to[q] - vis[q]) * e;
  Object.assign(Scene.look, { wet: Math.min(1, vis.rain / 10), snow: Math.min(1, vis.snow / 2.5) * ($("heat").checked ? .2 : 1), fog: vis.fog, dark: vis.dark });
  const sky = SKY[0].map((a, i) => { const c = a + (SKY[1][i] - a) * vis.dark; return c + (.86 - c) * Math.min(1, vis.fog + vis.snow * .15); });
  heatWork();
  Scene.draw($("gl"), [1, 2, 3].map((i) => ({ ...shown[i], color: i === 2 ? RGB[fleet] : [.93, .93, .9] })), sky, dt);
  drawOverlay(dt);
  if (popupFor) { const v = shown[popupFor], s = Scene.project(v.x, v.y, Scene.height(v.x, v.y)); if (s) { $("popup").style.left = Math.max(270, Math.min(innerWidth - 570, s[0] + 24)) + "px"; $("popup").style.top = Math.max(70, Math.min(innerHeight - 400, s[1] - 40)) + "px"; } }
  if ((slow += dt) > .15) { slow = 0; if (!clean) { drawPanels(); drawChart(); } else $("clock").textContent = clock(f.t); }
  requestAnimationFrame(frame);
}

async function start() {
  try {
    if (!Scene.init($("gl"))) throw Error("WebGL2 is not available in this browser. / Bu tarayıcıda WebGL2 yok.");
    const raw = Uint8Array.from(atob($("wasm").textContent), (c) => c.charCodeAt(0));
    const env = { sinf: Math.sin, cosf: Math.cos, atan2f: Math.atan2, expf: Math.exp, logf: Math.log, log10f: Math.log10, powf: Math.pow };
    sim = (await WebAssembly.instantiate(raw, { env })).instance.exports;
  } catch (e) { $("fatal").hidden = false; $("fatal").textContent = String(e.message || e); return; }
  traffic = 40; freeRun(); setView(0); Object.assign(Scene.cam, Scene.goal);
  $("newMap").onclick = () => { seed = 1 + Math.floor(Math.random() * 99999); freeRun(); setView(0); };
  $("truck").onclick = parkTruck; $("auto").onchange = () => { auto = $("auto").checked; }; $("hide").onclick = toggleClean;
  $("heat").onchange = () => { $("heatLegend").hidden = !$("heat").checked; startHeat(); if (!heat) Scene.ground(paintGround); };
  $("tour").onclick = () => goTour(0); $("showResults").onclick = () => { $("results").hidden = !$("results").hidden; };
  $("lang").onclick = () => setLang(lang === "tr" ? "en" : "tr");
  $("heatLegend").hidden = true;
  setLang(new URLSearchParams(location.search).get("lang") === "en" ? "en" : "tr");
  requestAnimationFrame(frame);
}
start();
