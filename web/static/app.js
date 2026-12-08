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
let feel = null;    // the feel (preset) picked on the page
let echo = null;    // params the knob says it is using
let live = null;    // latest telemetry
let loopHz = null;
let status = null;
const trail = [];
let xTicks = [];    // x-axis tick positions, set in draw()

// ---------------------------------------------------------------- maths
// Line-for-line port of calculateVoltage() in knob_wifi.ino.

function clamp(x, lo, hi) { return Math.min(Math.max(x, lo), hi); }

function roundedWave(t, round) {
  const s = Math.sin(t);
  if (round < 0) {
    const a = Math.abs(t);
    const triangle = Math.sign(t) * (a <= Math.PI / 2 ? a : Math.PI - a);
    return (1 + round) * s - round * triangle;
  }
  const g = 2.5 * round;
  if (g < 1e-3) return s;
  return Math.tanh(g * s) / Math.tanh(g);
}

function shapeVoltage(x, spacing, p) {
  if (p.shape === 1) {
    const amplitude = Math.min(p.k * spacing / TAU, p.vmax);  // never clipped flat
    return -amplitude * roundedWave(TAU * x / spacing, p.round ?? 0);
  }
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
    // (Flywheel coasting depends on the flick's history, not on angle, so it
    // isn't part of this standing-still curve; see updateCoast() in the firmware.)
    if (pastWall) {
      voltage = -p.kwall * displacement - p.d * velocity;
    } else {
      // Rounded clicks skip the deadband so the wave stays one smooth sine.
      voltage = shapeVoltage(p.shape === 1 ? offset : displacement, spacing, p) - p.d * velocity;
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
    params = m.params; spec = m.spec; presets = m.presets; feel = m.feel;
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

// Each number is right-aligned in a fixed width (the font is monospace), so a
// minus sign or an extra digit never shifts the text after it.
function renderReadout() {
  const t = live;
  const pad = (text, width) => String(text).padStart(width);
  document.getElementById("readout").textContent =
    `click ${pad(t.detent, 4)}   ${pad(phaseText(t.angle * DEG), 5)}°   ` +
    `${pad(fixed(t.velocity / TAU, 2), 6)} turns/s   pull ${pad(fixed(t.voltage, 2), 5)} V`;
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
// Demo layout: pick a feel, then at most 2-3 settings, and only ones that
// visibly change the plot. Picking a feel resets everything else to it.

const FEELS = {
  "Freewheel":      { settings: [] },
  "Clicks":         { settings: ["n", "k", "shape"] },
  "Waves":          { settings: ["n", "k"] },
  "Boing":          { settings: ["k", "vmax"] },
  "Fidget Spinner": { settings: ["n", "k"], note: "Try and spin, like a fidget spinner!" },
  "Chiptune":       { settings: ["tone", "tvol", "tlen"], note: "You probably won't be able to hear it, it's very soft." },
  "Haptics":        { settings: [], pulses: true },
};

const SHAPES = [
  { label: "Linear", hint: "pull grows steadily with distance" },
  { label: "Rounded", hint: "soft, sine-shaped clicks" },
  { label: "Notched", hint: "a sharp notch, then a flat hold" },
];

// mul converts the firmware value to what is shown.
const CONTROLS = {
  n:    { label: "Clicks per turn", hint: "how many clicks in one full turn", digits: 0 },
  k:    { label: "Strength", hint: "how hard it pulls back", digits: 1 },
  round: { label: "Roundness", unit: "%", mul: 100, hint: "-100 pointy, 0 pure sine, +100 flat-topped", digits: 0 },
  tone: { label: "Pitch", unit: "Hz", hint: "note of the first click; the rest climb do re mi fa sol la ti do", digits: 0 },
  tvol: { label: "Volume", unit: "%", mul: 100 / 2.5, hint: "how loud each note buzzes", digits: 0 },
  tlen: { label: "Note length", unit: "ms", hint: "how long each note rings", digits: 0 },
  vmax: { label: "Max pull", unit: "%", mul: 100 / 1.4, hint: "caps the force; lower is gentler", digits: 0 },
};

// WebHaptics patterns (https://haptics.lochie.me/); the firmware plays them on
// "H 1|2|3|4" and the page only ever triggers them from these buttons.
// pulses: [start ms, duration ms, intensity 0..1], buzzed at 100 Hz.
const PULSES = [
  { n: 1, label: "Success", hint: "a soft tick, then a firm one", pulses: [[0, 30, 0.5], [90, 40, 1]] },
  { n: 2, label: "Nudge", hint: "a long push, then a light tap", pulses: [[0, 80, 0.8], [160, 50, 0.3]] },
  { n: 3, label: "Error", hint: "four quick taps", pulses: [[0, 40, 0.7], [80, 40, 0.7], [160, 40, 0.9], [240, 50, 0.6]] },
  { n: 4, label: "Buzz", hint: "one long, full-strength buzz", pulses: [[0, 1000, 1]] },
];

function specOf(key) { return spec.find((s) => s.key === key); }
function shown(c, v) { return (v * (c.mul || 1)).toFixed(c.digits); }

let pending = {};
let flushTimer = null;
function setParam(key, value) {
  params[key] = value;
  pending[key] = value;
  if (!flushTimer) flushTimer = setTimeout(() => { send({ type: "params", params: pending }); pending = {}; flushTimer = null; }, 30);
  scheduleDraw();
}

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

// ---------------------------------------------------------------- pulse wave
// In Haptics the angle plot says nothing, so the big plot shows the pattern
// instead: pull (V) over time. Idle, it shows the last pattern dimmed; press
// one and a playhead sweeps across in real time as the knob plays it.

const PULSE_VOLTS = 2.5; // the firmware's PULSE_VOLTAGE_LIMIT: 100% Pulse strength
const waveCanvas = document.getElementById("wave");
let shownPattern = PULSES[0];
let waveStart = null; // performance.now() when the shown pattern started playing

function patternEnd(pattern) { return Math.max(...pattern.pulses.map(([start, dur]) => start + dur)); }

// pull of the pattern at t ms, -1..1 (before Pulse strength)
function waveAt(pattern, t) {
  const pulse = pattern.pulses.find(([start, dur]) => t >= start && t < start + dur);
  return pulse ? pulse[2] * Math.sin((TAU * (t - pulse[0])) / 10) : 0;
}

function playPulse(pattern) {
  send({ type: "pulse", n: pattern.n });
  shownPattern = pattern;
  waveStart = performance.now();
  requestAnimationFrame(drawWave);
}

function niceStep(span, ticks) {
  const raw = span / ticks, mag = 10 ** Math.floor(Math.log10(raw));
  return [1, 2, 5, 10].map((m) => m * mag).find((s) => s >= raw);
}

function drawWave(now = performance.now()) {
  if (feel !== "Haptics") return;
  const dpr = window.devicePixelRatio || 1;
  const w = waveCanvas.clientWidth, ht = waveCanvas.clientHeight;
  if (!w || !ht) return;
  if (waveCanvas.width !== Math.round(w * dpr) || waveCanvas.height !== Math.round(ht * dpr)) {
    waveCanvas.width = Math.round(w * dpr); waveCanvas.height = Math.round(ht * dpr);
  }
  const g = waveCanvas.getContext("2d");
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, ht);
  g.font = "11px ui-monospace, Menlo, monospace";

  const pattern = shownPattern, end = patternEnd(pattern);
  const t = waveStart === null ? -1 : now - waveStart;
  const L = 58, R = w - 12, T = 34, B = ht - 40;           // plot area
  const x = (ms) => L + ((R - L) * ms) / end;
  const y = (v) => (T + B) / 2 - ((B - T) / 2) * (v / (PULSE_VOLTS * 1.05));

  // grid, axes and labels, styled like the angle plot
  g.fillStyle = DIM; g.strokeStyle = GRID; g.lineWidth = 1;
  g.textAlign = "right"; g.textBaseline = "middle";
  for (const v of [-PULSE_VOLTS, 0, PULSE_VOLTS]) {
    g.strokeStyle = v === 0 ? DIM : GRID;
    g.beginPath(); g.moveTo(L, y(v) + 0.5); g.lineTo(R, y(v) + 0.5); g.stroke();
    g.fillText(v === 0 ? "0" : v.toFixed(1), L - 8, y(v));
  }
  g.textAlign = "center"; g.textBaseline = "top";
  const step = niceStep(end, 8);
  for (let ms = 0; ms <= end + 1e-6; ms += step) {
    g.strokeStyle = GRID;
    g.beginPath(); g.moveTo(x(ms) + 0.5, T); g.lineTo(x(ms) + 0.5, B); g.stroke();
    g.fillText(String(ms), x(ms), B + 6);
  }
  g.fillText("time after you press it (ms)", (L + R) / 2, B + 22);
  g.save(); g.translate(16, (T + B) / 2); g.rotate(-Math.PI / 2); g.fillText("pull (V)", 0, -6); g.restore();
  g.textAlign = "left"; g.fillStyle = ACCENT;
  g.fillText(`${pattern.label.toLowerCase()} · ${end} ms`, L + 6, 10);

  // the wave as one continuous line (4 samples per pixel), dim, then the part
  // already played drawn again on top in bright
  const amp = PULSE_VOLTS * (params ? params.fxgain : 1);
  const trace = () => {
    g.beginPath();
    for (let px = L; px <= R; px += 0.25) {
      const v = waveAt(pattern, ((px - L) / (R - L)) * end) * amp;
      px === L ? g.moveTo(px, y(v)) : g.lineTo(px, y(v));
    }
    g.stroke();
  };
  g.lineWidth = 1.5;
  g.strokeStyle = DIM;
  trace();
  if (t >= 0) {
    g.save();
    g.beginPath(); g.rect(L, 0, Math.max(0, x(Math.min(t, end)) - L), ht); g.clip();
    g.strokeStyle = ACCENT;
    trace();
    g.restore();
  }
  if (t >= 0 && t <= end) { g.fillStyle = "#fff"; g.fillRect(Math.min(R - 2, x(t)), T, 2, B - T); }

  if (t >= 0 && t < end + 300) requestAnimationFrame(drawWave);
  else if (t >= end + 300 && waveStart !== null) { waveStart = null; drawWave(); } // back to dim
}
new ResizeObserver(() => drawWave()).observe(waveCanvas);

// Haptics swaps the angle plot for the wave.
function showPlotFor(name) {
  document.querySelector(".plot").classList.toggle("haptics", name === "Haptics");
  drawWave();
}

function segmented(items, active, onPick, cls = "seg fill") {
  return h("div", { class: cls },
    ...items.map((it, i) => h("button", { class: active(i) ? "on" : "", title: it.hint || "", onclick: () => onPick(i) }, it.label)));
}

function slider(key) {
  const c = CONTROLS[key], s = specOf(key);
  const range = h("input", { type: "range", min: s.min, max: s.max, step: s.step, "data-key": key, "data-role": "slider" });
  const box = h("input", { type: "number", step: "any", "data-key": key, "data-role": "box" });
  range.value = params[key];
  box.value = shown(c, params[key]);
  range.oninput = () => { const v = clamp(+range.value, s.min, s.max); box.value = shown(c, v); setParam(key, v); };
  box.onchange = () => {
    const v = clamp(+box.value / (c.mul || 1), s.min, s.max);
    if (!isFinite(v)) return;
    box.value = shown(c, v); range.value = v; setParam(key, v);
  };
  return h("div", { class: "ctl" },
    h("div", { class: "top" }, h("label", { title: c.hint }, c.label), box, h("span", { class: "unit" }, c.unit || "")),
    range);
}

function setting(key) {
  if (key !== "shape") return slider(key);
  const picker = h("div", { class: "ctl" }, h("div", { class: "top" }, h("label", { title: "shape of each click" }, "Click shape")),
    segmented(SHAPES, (i) => i === params.shape, (i) => { setParam("shape", i); renderControls(); }));
  // Rounded clicks get a Roundness slider right under the picker.
  return params.shape === 1 ? h("div", {}, picker, slider("round")) : picker;
}

function pickFeel(name) {
  feel = name;
  send({ type: "preset", name });
  renderControls();
}

function renderControls() {
  const panel = document.getElementById("panel");
  const focused = document.activeElement;
  // While you drag or type, only refresh values so nothing jumps under the cursor.
  if (panel.dataset.layout === layoutKey()) {
    for (const input of panel.querySelectorAll("[data-key]")) {
      if (input === focused) continue;
      const key = input.dataset.key;
      input.value = input.dataset.role === "slider" ? params[key] : shown(CONTROLS[key], params[key]);
    }
    return;
  }
  panel.dataset.layout = layoutKey();
  const info = FEELS[feel];
  showPlotFor(feel);
  panel.replaceChildren(...[
    h("div", { class: "feels" }, ...Object.keys(presets).map((name) =>
      h("button", { class: name === feel ? "on" : "", onclick: () => pickFeel(name) }, name))),
    info && info.note ? h("p", { class: "note" }, info.note) : null,
    info && info.pulses ? h("div", { class: "seg fill pulses" }, ...PULSES.map((pattern) =>
      h("button", { title: pattern.hint, onclick: () => playPulse(pattern) }, `▶ ${pattern.label}`))) : null,
    ...(info ? info.settings.map(setting) : []),
  ].filter(Boolean));
}

function layoutKey() { return `${feel}/${params.shape}/${Object.keys(presets).join()}/${spec.length}`; }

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
