// Knob tuner page. Talks JSON to server.py over /ws.
"use strict";

const ACCENT = "#33ff66";
const GRID = "#123";
const DIM = "#1a7a33";
const TAU = 2 * Math.PI;
const DEG = 180 / Math.PI;
const MODES = ["DETENTS", "SPRING", "FREE", "FLYWHEEL"];
const SHAPES = ["LINEAR", "SINE", "NOTCH"];
const SLIDER_RANGE = { lo: [-20, 40], hi: [-20, 40] }; // number box takes the full range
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
      y: { grid: { color: (c) => (c.tick.value === 0 ? DIM : GRID) }, border: { color: DIM }, title: { display: true, text: "torque (V)" } },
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
    `angle ${phaseText(t.angle * DEG).padStart(5)} deg  turn ${Math.floor(t.angle / TAU)}  click ${t.detent}  ` +
    `speed ${fixed(t.velocity, 1).padStart(6)} rad/s  torque ${fixed(t.voltage, 2).padStart(5)} V`;
}

function mismatches() {
  if (!echo || !params) return [];
  return Object.keys(params).filter((k) => !(k in echo) || Math.abs(echo[k] - params[k]) > 1e-4 * Math.max(1, Math.abs(params[k])));
}

function renderStatus() {
  const el = document.getElementById("status");
  if (!status) { el.className = ""; el.textContent = "server disconnected"; return; }
  if (!status.knob) {
    el.className = "";
    el.textContent = `server ok - waiting for ${status.host}` + (status.sending_to ? ` (${status.sending_to})` : " (not resolved)");
    return;
  }
  const off = mismatches();
  el.className = "ok";
  el.innerHTML = "";
  el.append(`knob ${status.knob} - ${status.pps} pkt/s` + (loopHz ? ` - FOC ${loopHz} Hz` : "") + " - ");
  const sync = document.createElement("span");
  sync.textContent = off.length ? `syncing ${off.join(",")}` : "synced";
  if (off.length) sync.className = "bad";
  el.append(sync);
}

// ---------------------------------------------------------------- controls

let pending = {};
let flushTimer = null;
function setParam(key, value) {
  params[key] = value;
  pending[key] = value;
  if (!flushTimer) flushTimer = setTimeout(() => { send({ type: "params", params: pending }); pending = {}; flushTimer = null; }, 30);
  scheduleDraw();
}

function buttonRow(container, labels, active, onClick) {
  container.innerHTML = "";
  labels.forEach((label, i) => {
    const b = document.createElement("button");
    b.textContent = label;
    b.classList.toggle("on", active(i, label));
    b.onclick = () => onClick(i, label);
    container.append(b, " ");
  });
}

function renderControls() {
  const p = params;
  const stops = p.lo <= p.hi;
  buttonRow(document.getElementById("modes"), MODES, (i) => i === p.mode, (i) => { setParam("mode", i); renderControls(); });
  buttonRow(document.getElementById("shapes"), SHAPES, (i) => i === p.shape, (i) => { setParam("shape", i); renderControls(); });
  buttonRow(document.getElementById("presets"), Object.keys(presets), () => false, (_, name) => send({ type: "preset", name }));
  document.getElementById("shaperow").hidden = !(p.mode === 0 || p.mode === 3);
  document.getElementById("stoprow").hidden = !(p.mode === 0 || p.mode === 3);
  const stopsBtn = document.getElementById("stops");
  stopsBtn.textContent = stops ? `ON ${p.lo}..${p.hi}` : "OFF";
  stopsBtn.classList.toggle("on", stops);
  stopsBtn.onclick = () => {
    if (stops) { setParam("lo", 1); setParam("hi", 0); }
    else { setParam("lo", 0); setParam("hi", 10); }
    renderControls();
  };

  const grid = document.getElementById("params");
  const focused = document.activeElement;
  // Don't rebuild under the user's cursor: just refresh values.
  if (grid.dataset.layout === layoutKey()) {
    for (const s of spec) {
      for (const input of grid.querySelectorAll(`[data-key="${s.key}"]`)) {
        if (input !== focused) input.value = p[s.key];
      }
    }
    return;
  }
  grid.dataset.layout = layoutKey();
  grid.innerHTML = "";
  for (const s of spec) {
    if (s.key === "shape" || !s.modes.includes(p.mode)) continue;
    if (["lo", "hi", "kwall"].includes(s.key) && !stops) continue;
    const [smin, smax] = SLIDER_RANGE[s.key] || [s.min, s.max];
    const key = el("span", "key", s.key);
    const slider = Object.assign(document.createElement("input"), { type: "range", min: smin, max: smax, step: s.step, value: p[s.key] });
    const number = Object.assign(document.createElement("input"), { type: "number", min: s.min, max: s.max, step: s.step, value: p[s.key] });
    slider.dataset.key = number.dataset.key = s.key;
    const update = (src, other) => () => {
      const v = clamp(+src.value, s.min, s.max);
      if (!isFinite(v)) return;
      other.value = v;
      setParam(s.key, v);
      if (s.key === "lo" || s.key === "hi") document.getElementById("stops").textContent = `ON ${params.lo}..${params.hi}`;
    };
    slider.oninput = update(slider, number);
    number.onchange = update(number, slider);
    grid.append(key, slider, number, el("span", "unit", s.unit), el("span", "hint", s.hint));
  }
}

function layoutKey() { return `${params.mode}/${params.lo <= params.hi}/${spec.length}`; }

function el(tag, cls, text) {
  const e = document.createElement(tag);
  e.className = cls;
  e.textContent = text;
  return e;
}

// One motor button. Its look always comes from what the knob reports, never
// from what we asked for; "pending" only covers the moment in between.
let motorPending = null; // { want: true|false, until: ms }

function knobAlive() { return status && status.knob && live; }

function renderMotor() {
  const b = document.getElementById("motor");
  if (motorPending && (Date.now() > motorPending.until || (live && live.enabled === motorPending.want))) motorPending = null;
  let cls, title, hint;
  if (!knobAlive()) {
    [cls, title, hint] = ["unknown", "NO KNOB", "waiting for telemetry"];
  } else if (motorPending) {
    [cls, title, hint] = [motorPending.want ? "off" : "on", motorPending.want ? "TURNING ON..." : "STOPPING...", "waiting for the knob"];
  } else if (live.enabled) {
    [cls, title, hint] = ["on", "\u25CF MOTOR ON", "click or space = stop"];
  } else {
    [cls, title, hint] = ["off", "\u25CB MOTOR OFF", "click = turn on"];
  }
  b.className = cls;
  b.disabled = cls === "unknown";
  b.innerHTML = `<b>${title}</b><small>${hint}</small>`;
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
