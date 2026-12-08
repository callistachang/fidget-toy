// Knob tuner page. Talks JSON to server.py over /ws.
"use strict";

const ACCENT = "#33ff66";
const GRID = "#123";
const DIM = "#1a7a33";
const TAU = 2 * Math.PI;
const DEG = 180 / Math.PI;
const TRAIL = 30;

let params = null;  // what we want (server's copy)
let spec = [];
let presets = {};
let echo = null;    // params the knob says it is using
let live = null;    // latest telemetry
let loopHz = null;
let status = null;
const trail = [];
let xTicks = [];    // x-axis tick positions, set in draw()

// ---------------------------------------------------------------- maths
// Line-for-line port of calculateVoltage() in knob_wifi.ino.

function clamp(x, lo, hi) { return Math.min(Math.max(x, lo), hi); }

function shapeVoltage(x, spacing, p) {
  if (p.shape === 1) return -p.k * (spacing / TAU) * Math.sin(TAU * x / spacing);
  if (p.shape === 2) { const edge = spacing / 6; return -p.k * clamp(x, -edge, edge); }
  return -p.k * x;
}

function torqueAt(state, angle, velocity, p) {
  if (!isFinite(angle) || !isFinite(velocity)) return 0;
  const spacing = TAU / p.n;
  let voltage;
  if (p.mode === 2) {
    voltage = -p.d * velocity;
  } else if (p.mode === 1) {
    const offset = angle - state.center;
    const displacement = offset - clamp(offset, -p.dead, p.dead);
    voltage = -p.k * displacement - p.d * velocity;
  } else {
    let offset = angle - state.detent * spacing;
    const threshold = p.snap * spacing;
    const distance = Math.abs(offset);
    if (distance > threshold) {
      const steps = Math.ceil((distance - threshold) / spacing);
      state.detent += offset > 0 ? steps : -steps;
    }
    const stops = p.lo <= p.hi;
    if (stops) state.detent = clamp(state.detent, p.lo, p.hi);
    offset = angle - state.detent * spacing;
    const displacement = offset - clamp(offset, -p.dead, p.dead);
    const pastWall = stops && ((state.detent === p.hi && offset > 0) || (state.detent === p.lo && offset < 0));
    if (pastWall) {
      voltage = -p.kwall * displacement - p.d * velocity;
    } else if (p.mode === 3 && Math.abs(velocity) > p.vstart) {
      voltage = p.assist * velocity - Math.sign(velocity) * p.fric;
    } else {
      voltage = shapeVoltage(displacement, spacing, p) - p.d * velocity;
    }
  }
  return clamp(voltage, -p.vmax, p.vmax);
}

// Which full turn an absolute angle is in, and where in that turn (0..360 deg).
// 0..360 within the turn; never prints "360.0" or "-0.0".
function phaseText(deg, digits = 1) {
  const d = ((deg % 360) + 360) % 360;
  const text = d.toFixed(digits);
  return Number(text) === 360 || Number(text) === 0 ? (0).toFixed(digits) : text;
}

// The x-axis is fixed: 0..360 deg, one full turn, 0 = where the shaft sat at
// calibration (tick 0 on the LCD). The square moves across it and wraps to
// the other side when the knob passes 0.
// The turn is sticky: it only changes 3 deg past an edge, so a knob resting
// on click 0 doesn't flicker between the left and right edges.
let shownTurn = 0;
function updateShownTurn(angle) {
  const margin = 3 / DEG;
  const start = shownTurn * TAU;
  if (angle < start - margin || angle > start + TAU + margin) shownTurn = Math.floor(angle / TAU);
  return shownTurn;
}

// The torque, standing still, at each angle of the shown turn (the turn only
// matters for end stops and the spring centre).
function curve(p, detent, turn) {
  const spacing = TAU / p.n;
  const points = [];
  const N = 1440;
  for (let i = 0; i <= N; i++) {
    const phase = (TAU * i) / N;
    const a = turn * TAU + phase;
    // standing still at a: the nearest click holds
    const state = { detent: Math.round(a / spacing) };
    points.push({ x: phase * DEG, y: torqueAt(state, a, 0, p) });
  }
  return points;
}

// ---------------------------------------------------------------- plot

Chart.defaults.font.family = "ui-monospace, Menlo, monospace";
Chart.defaults.color = DIM;
const chart = new Chart(document.getElementById("plot"), {
  type: "scatter",
  data: {
    datasets: [
      { data: [], showLine: true, borderColor: ACCENT, borderWidth: 2, pointRadius: 0 },
      { data: [], pointRadius: 3, pointStyle: "rect", pointBackgroundColor: [], borderWidth: 0, clip: 8 },
      { data: [], pointRadius: 7, pointStyle: "rect", backgroundColor: "#fff", borderWidth: 0, clip: 8 },
    ],
  },
  options: {
    animation: false,
    maintainAspectRatio: false,
    parsing: false,
    normalized: true,
    events: [],
    plugins: { legend: { display: false }, tooltip: { enabled: false } },
    scales: {
      x: { type: "linear", min: 0, max: 360, grid: { color: GRID }, border: { color: DIM }, afterBuildTicks: (axis) => { axis.ticks = xTicks.map((value) => ({ value })); },
        ticks: { callback: (v) => String(Math.round(v * 10) / 10) }, title: { display: true, text: "knob angle within one turn (deg)" } },
      y: { afterBuildTicks: (axis) => { axis.ticks = axis.ticks.filter((t) => Math.abs(t.value * 2 - Math.round(t.value * 2)) < 1e-6); }, grid: { color: (c) => (c.tick.value === 0 ? DIM : GRID) }, border: { color: DIM }, title: { display: true, text: "pull (V)" } },
    },
  },
});

let drawPending = false;

let curveKey = "";

// Spring mode isn't periodic, so it gets its own fixed axis: -180..180 deg
// from the spring centre. The square is pinned to the edge if you go further.
function springCurve(p, center) {
  const points = [];
  const N = 1440;
  for (let i = 0; i <= N; i++) {
    const x = -Math.PI + (TAU * i) / N;
    points.push({ x: x * DEG, y: torqueAt({ center }, center + x, 0, p) });
  }
  return points;
}

function draw() {
  drawPending = false;
  if (!params) return;
  const p = params;
  const detent = live ? live.detent : 0;
  const spring = p.mode === 1;
  const center = live ? live.center : 0;
  const turn = live ? updateShownTurn(live.angle) : 0;
  // only redraw the line when it can have changed
  const key = JSON.stringify(p) + "/" + (spring ? "spring" : turn);
  if (key !== curveKey) {
    curveKey = key;
    chart.data.datasets[0].data = spring ? springCurve(p, center) : curve(p, detent, turn);
    const vmax = Math.max(p.vmax, 0.05) * 1.15;
    chart.options.scales.y.min = -vmax;
    chart.options.scales.y.max = vmax;
    const x = chart.options.scales.x;
    xTicks = [];
    if (spring) {
      x.min = -180; x.max = 180;
      x.title.text = "angle from spring centre (deg)";
      for (let v = -180; v <= 180; v += 45) xTicks.push(v);
    } else {
      x.min = 0; x.max = 360;
      x.title.text = "knob angle within one turn (deg)";
      // a tick on every click when they fit, else every 45 deg
      const step = p.n <= 24 ? 360 / p.n : 45;
      for (let k = 0; k * step <= 360 + 1e-6; k++) xTicks.push(k * step);
    }
  }
  const toPoint = spring
    ? (t) => ({ x: clamp((t.angle - t.center) * DEG, -180, 180), y: t.voltage })
    : (t) => ({ x: (t.angle - turn * TAU) * DEG, y: t.voltage });
  const tr = chart.data.datasets[1];
  tr.data = trail.map(toPoint);
  tr.pointBackgroundColor = trail.map((_, i) => `rgba(255,255,255,${(0.5 * (i + 1)) / trail.length})`);
  chart.data.datasets[2].data = live ? [toPoint(live)] : [];
  chart.update("none");
}

function scheduleDraw() {
  if (!drawPending) { drawPending = true; requestAnimationFrame(draw); }
}

// ---------------------------------------------------------------- socket

let ws;
function connect() {
  ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws`);
  ws.onmessage = (e) => onMessage(JSON.parse(e.data));
  ws.onclose = () => { status = null; renderStatus(); setTimeout(connect, 1000); };
}
function send(msg) { if (ws && ws.readyState === 1) ws.send(JSON.stringify(msg)); }

function onMessage(m) {
  if (m.type === "state") {
    params = m.params; spec = m.spec; presets = m.presets;
    renderControls();
    scheduleDraw();
  } else if (m.type === "status") {
    status = m; renderStatus();
  } else if (m.type === "line") {
    onLine(m.line);
  }
}

function onLine(line) {
  const parts = line.split(/\s+/);
  if (parts[0] === "T") {
    const [, ms, angle, velocity, voltage, detent, enabled, center] = parts;
    live = { ms: +ms, angle: +angle, velocity: +velocity, voltage: +voltage, detent: +detent, enabled: enabled === "1",
             // older firmware centred the spring on the nearest click and didn't report it
             center: center === undefined ? (+detent * TAU) / params.n : +center };
    trail.push(live);
    if (trail.length > TRAIL) trail.shift();
    renderMotor();
    renderReadout();
    scheduleDraw();
  } else if (parts[0] === "P") {
    echo = Object.fromEntries(parts.slice(1).map((kv) => kv.split("=")).map(([k, v]) => [k, +v]));
    renderStatus();
  } else if (parts[0] === "S") {
    const hz = parts.find((s) => s.startsWith("hz="));
    if (hz) loopHz = +hz.slice(3);
  }
}

// ---------------------------------------------------------------- status

// toFixed without "-0.00"
function fixed(x, digits) { const t = x.toFixed(digits); return Number(t) === 0 ? (0).toFixed(digits) : t; }

function renderReadout() {
  const t = live;
  document.getElementById("readout").textContent =
    `click ${t.detent}   ${phaseText(t.angle * DEG)}°   ` +
    `${fixed(t.velocity / TAU, 2)} turns/s   pull ${fixed(t.voltage, 2)} V`;
}

function mismatches() {
  if (!echo || !params) return [];
  return Object.keys(params).filter((k) => !(k in echo) || Math.abs(echo[k] - params[k]) > 1e-4 * Math.max(1, Math.abs(params[k])));
}

// Debug switch, local server only: hand the knob to knob.rcdis.co and back.
function renderHandoff() {
  const b = document.getElementById("handoff");
  b.hidden = !status || status.link !== "udp";
  if (b.hidden) return;
  b.textContent = status.released ? "USING knob.rcdis.co (take back)" : "USING LOCAL (hand to knob.rcdis.co)";
  b.classList.toggle("on", !status.released);
}
document.getElementById("handoff").onclick = () => send({ type: "release", on: !status.released });

// One plain line; the details are in the tooltip.
function renderStatus() {
  renderHandoff();
  const el = document.getElementById("status");
  if (!status) {
    el.className = "bad"; el.textContent = "○ server offline, reconnecting..."; el.title = ""; return;
  }
  if (!status.knob) {
    el.className = "";
    el.textContent = `○ looking for the knob (${status.host})...`;
    el.title = status.sending_to ? `sending to ${status.sending_to}` : `${status.host} does not resolve`;
    return;
  }
  el.className = "ok";
  el.textContent = mismatches().length ? "● knob connected, syncing..." : "● knob connected";
  el.title = `${status.knob} · ${status.pps} packets/s` + (loopHz ? ` · motor loop ${loopHz} Hz` : "");
}

// ---------------------------------------------------------------- controls
// Everything is shown in units you can feel: degrees, %, turns/s, ms.
// mul converts the firmware value to what is shown; log makes the low end of a
// slider roomy (0 at the far left, then log from `log` up to max).

const MODES = [
  { label: "Clicks", hint: "detents: the knob clicks from step to step" },
  { label: "Spring", hint: "one centre; it always pulls back to where you switched it on" },
  { label: "Free", hint: "no clicks, only damping" },
  { label: "Flywheel", hint: "clicks when slow; flick it and it coasts" },
];
const SHAPES = [
  { label: "Linear", hint: "pull grows steadily with distance" },
  { label: "Rounded", hint: "soft, sine-shaped clicks" },
  { label: "Notched", hint: "a sharp notch, then a flat hold" },
];

const CONTROLS = {
  n:      { label: "Clicks per turn", hint: "how many clicks in one full turn", digits: 0 },
  k:      { label: "Strength", hint: "how hard each click pulls back", digits: 1 },
  d:      { label: "Damping", hint: "resists fast turning and stops wobble", digits: 3, log: 0.001 },
  kwall:  { label: "Wall strength", hint: "how hard the end stops push back", digits: 1 },
  assist: { label: "Spin assist", hint: "pushes along with a flick. Too much and it spins by itself: stop the motor", digits: 3, log: 0.001 },
  fric:   { label: "Coast drag", hint: "steady drag that brings a spin to a stop", digits: 2 },
  vstart: { label: "Coast above", unit: "turns/s", mul: 1 / TAU, hint: "spin faster than this and it coasts instead of clicking", digits: 2 },
  snap:   { label: "Snap point", unit: "%", mul: 100, hint: "how far towards the next click before it jumps over (50% = halfway)", digits: 0 },
  dead:   { label: "Deadband", unit: "°", mul: DEG, hint: "slack around each click where nothing pulls", digits: 1 },
  vmax:   { label: "Max pull", unit: "%", mul: 100 / 1.4, hint: "caps every force; lower is gentler", digits: 0 },
  tf:     { label: "Speed smoothing", unit: "ms", mul: 1000, hint: "higher = smoother damping but laggier", digits: 0 },
};
const MAIN = ["n", "k", "d"];
const FLYWHEEL = ["assist", "fric", "vstart"];
const FINE = ["snap", "dead", "vmax", "tf"];

function specOf(key) { return spec.find((s) => s.key === key); }
function applies(key) { const s = specOf(key); return s && s.modes.includes(params.mode); }

// slider position <-> firmware value
function toSlider(c, s, v) {
  if (!c.log) return v;
  if (v <= 0) return 0;
  return 0.02 + 0.98 * Math.log(v / c.log) / Math.log(s.max / c.log);
}
function fromSlider(c, s, x) {
  if (!c.log) return x;
  return x < 0.02 ? 0 : c.log * Math.pow(s.max / c.log, (x - 0.02) / 0.98);
}
function shown(c, v) { return (v * (c.mul || 1)).toFixed(c.digits); }

let pending = {};
let flushTimer = null;
function setParam(key, value) {
  params[key] = value;
  pending[key] = value;
  if (!flushTimer) flushTimer = setTimeout(() => { send({ type: "params", params: pending }); pending = {}; flushTimer = null; }, 30);
  scheduleDraw();
}
function setParams(values) { for (const [k, v] of Object.entries(values)) setParam(k, v); renderControls(); }

function h(tag, attrs = {}, ...children) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === "class") e.className = v;
    else if (k.startsWith("on")) e[k] = v;
    else e.setAttribute(k, v);
  }
  e.append(...children.filter((c) => c !== null && c !== undefined));
  return e;
}

function section(title, ...children) { return h("div", { class: "section" }, title ? h("div", { class: "title" }, title) : null, ...children); }

function segmented(items, active, onPick, fill = true) {
  return h("div", { class: fill ? "seg fill" : "seg" },
    ...items.map((it, i) => h("button", { class: active(i) ? "on" : "", title: it.hint || "", onclick: () => onPick(i) }, it.label)));
}

function slider(key) {
  const c = CONTROLS[key], s = specOf(key);
  const range = h("input", { type: "range", min: c.log ? 0 : s.min, max: c.log ? 1 : s.max, step: c.log ? "any" : s.step, "data-key": key, "data-role": "slider" });
  const box = h("input", { type: "number", step: "any", "data-key": key, "data-role": "box" });
  range.value = toSlider(c, s, params[key]);
  box.value = shown(c, params[key]);
  range.oninput = () => {
    let v = fromSlider(c, s, +range.value);
    if (c.log && v > 0) v = Number(v.toPrecision(2));
    v = clamp(v, s.min, s.max);
    box.value = shown(c, v);
    setParam(key, v);
  };
  box.onchange = () => {
    const v = clamp(+box.value / (c.mul || 1), s.min, s.max);
    if (!isFinite(v)) return;
    box.value = shown(c, v);
    range.value = toSlider(c, s, v);
    setParam(key, v);
  };
  return h("div", { class: "ctl" },
    h("div", { class: "top" }, h("label", { title: c.hint }, c.label), box, h("span", { class: "unit" }, c.unit || "")),
    range);
}

function stepper(key, min, max) {
  const box = h("input", { type: "number", step: 1, "data-key": key, "data-role": "box" });
  box.value = params[key];
  const set = (v) => {
    v = clamp(Math.round(v), min, max);
    box.value = v;
    // keep lo <= hi so the stops stay on
    if (key === "lo" && v > params.hi) setParam("hi", v);
    if (key === "hi" && v < params.lo) setParam("lo", v);
    setParam(key, v);
    renderControls();
  };
  box.onchange = () => set(+box.value);
  return [h("button", { onclick: () => set(params[key] - 1), title: "one click less" }, "−"), box,
          h("button", { onclick: () => set(params[key] + 1), title: "one click more" }, "+")];
}

function matchesPreset(p) { return Object.keys(p).every((k) => Math.abs(p[k] - params[k]) < 1e-6); }

function renderControls() {
  const panel = document.getElementById("panel");
  const focused = document.activeElement;
  // While you drag or type, only refresh values so nothing jumps under the cursor.
  if (panel.dataset.layout === layoutKey()) {
    for (const input of panel.querySelectorAll("[data-key]")) {
      if (input === focused) continue;
      const key = input.dataset.key, c = CONTROLS[key];
      if (input.dataset.role === "slider") input.value = toSlider(c, specOf(key), params[key]);
      else input.value = c ? shown(c, params[key]) : params[key];
    }
    for (const b of panel.querySelectorAll(".presets button")) b.classList.toggle("on", matchesPreset(presets[b.textContent]));
    return;
  }
  panel.dataset.layout = layoutKey();
  const p = params;
  const clicky = p.mode === 0 || p.mode === 3;
  const stops = p.lo <= p.hi;
  const pick = (key) => (i) => { setParam(key, i); renderControls(); };

  const sections = [
    section("Feel",
      segmented(MODES, (i) => i === p.mode, pick("mode")),
      h("div", { class: "seg presets", style: "margin-top:8px" },
        ...Object.keys(presets).map((name) => h("button", {
          class: matchesPreset(presets[name]) ? "on" : "", title: "load this preset",
          onclick: () => send({ type: "preset", name }),
        }, name)))),
    section(null, ...MAIN.filter(applies).map(slider),
      clicky ? h("div", { class: "ctl" }, h("div", { class: "top" }, h("label", { title: "shape of each click" }, "Click shape")),
        segmented(SHAPES, (i) => i === p.shape, pick("shape"))) : null),
    clicky ? section("End stops",
      segmented([{ label: "Off", hint: "turn forever" }, { label: "On", hint: "walls at the first and last click" }],
        (i) => i === (stops ? 1 : 0),
        (i) => setParams(i ? { lo: 0, hi: 10 } : { lo: 1, hi: 0 })),
      stops ? h("div", { class: "stops" }, "from click", ...stepper("lo", -999, 999), "to", ...stepper("hi", -999, 999)) : null,
      stops ? slider("kwall") : null) : null,
    p.mode === 3 ? section("Coasting", ...FLYWHEEL.map(slider)) : null,
    section("Fine tuning", ...FINE.filter(applies).map(slider)),
  ];
  panel.replaceChildren(...sections.filter(Boolean));
}

function layoutKey() { return `${params.mode}/${params.lo <= params.hi}/${spec.length}/${Object.keys(presets).join()}/${params.shape}`; }

// ---------------------------------------------------------------- motor
// One button. Its look always comes from what the knob reports, never from
// what we asked for; "pending" only covers the moment in between.
let motorPending = null; // { want: true|false, until: ms }

function knobAlive() { return status && status.knob && live; }

function renderMotor() {
  const b = document.getElementById("motor");
  if (motorPending && (Date.now() > motorPending.until || (live && live.enabled === motorPending.want))) motorPending = null;
  let cls, title, action;
  if (!knobAlive()) {
    [cls, title, action] = ["unknown", "NO KNOB", "waiting..."];
  } else if (motorPending) {
    [cls, title, action] = [motorPending.want ? "off" : "on", motorPending.want ? "STARTING..." : "STOPPING...", "waiting for the knob"];
  } else if (live.enabled) {
    [cls, title, action] = ["on", "● MOTOR ON", "press to stop · <kbd>space</kbd>"];
  } else {
    [cls, title, action] = ["off", "○ MOTOR OFF", "press to start"];
  }
  b.className = cls;
  b.disabled = cls === "unknown";
  b.innerHTML = `<b>${title}</b><small>${action}</small>`;
}

function setMotor(want) {
  send({ type: want ? "enable" : "stop" });
  motorPending = { want, until: Date.now() + 1500 };
  renderMotor();
}
function stop() { setMotor(false); }

document.getElementById("motor").onclick = () => {
  if (knobAlive()) setMotor(!live.enabled);
};
setInterval(renderMotor, 500); // catch the knob going quiet
// Space always stops; swallow it so it can't also press a focused button.
document.addEventListener("keydown", (e) => {
  if (e.code === "Space") { e.preventDefault(); stop(); }
});
document.addEventListener("keyup", (e) => { if (e.code === "Space") e.preventDefault(); });

connect();
