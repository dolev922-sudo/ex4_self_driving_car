// racelab Live page: telemetry over WebSocket, actions over HTTP, joystick over WebSocket.
// Simple view (default, phone): video, E-STOP, Start/Stop, big wheel/speed/laps.
// Advanced view: controller, perception, sim reset, full telemetry, live chart.
const $ = (id) => document.getElementById(id);
let ws = null;
let status = {};
let joy = { steering: 0, throttle: 0, active: false };
const hist = [];                 // [t, steering, throttle, confidence] last 30 s

function msg(text, bad = false) {
  $("msg").textContent = text;
  $("msg").classList.toggle("bad", bad);
}

async function post(path, body = {}) {
  const r = await fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
  if (!r.ok) {
    const e = await r.json().catch(() => ({ detail: r.statusText }));
    msg(e.detail || r.statusText, true);
  } else {
    msg("");
  }
  return r;
}

function connect() {
  ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws`);
  ws.onopen = () => { $("conn").textContent = "connected"; $("conn").classList.remove("bad"); };
  ws.onclose = () => { $("conn").textContent = "disconnected"; $("conn").classList.add("bad"); setTimeout(connect, 1000); };
  ws.onmessage = (ev) => { status = JSON.parse(ev.data); record(); render(); };
}

const fmt = (v, unit = "", digits = 1) => (v === null || v === undefined ? "–" : `${Number(v).toFixed(digits)}${unit}`);

function setUiMode(adv) {
  document.body.classList.toggle("advanced", adv);
  document.body.classList.toggle("simple", !adv);
  $("ui-mode").textContent = adv ? "Simple" : "Advanced";
  localStorage.setItem("racelab.ui", adv ? "advanced" : "simple");
}

function record() {
  const s = status;
  if (s.t === undefined) return;
  hist.push([s.t, s.steering ?? 0, s.throttle ?? 0, s.valid ? s.confidence ?? 0 : 0]);
  while (hist.length && hist[hist.length - 1][0] - hist[0][0] > 30) hist.shift();
}

function drawChart() {
  const c = $("chart");
  if (!document.body.classList.contains("advanced") || !hist.length) return;
  const w = (c.width = c.clientWidth * devicePixelRatio), h = (c.height = 120 * devicePixelRatio);
  const g = c.getContext("2d");
  g.clearRect(0, 0, w, h);
  g.strokeStyle = "#2c333d"; g.beginPath(); g.moveTo(0, h / 2); g.lineTo(w, h / 2); g.stroke();
  const t1 = hist[hist.length - 1][0], t0 = t1 - 30;
  const series = [[1, "#3d7eff", (v) => h / 2 - v * h * 0.45], [2, "#1f9d55", (v) => h - v * h * 0.9 - 2],
                  [3, "#e0a030", (v) => h - v * h * 0.9 - 2]];
  for (const [i, col, y] of series) {
    g.strokeStyle = col; g.lineWidth = 1.5 * devicePixelRatio; g.beginPath();
    hist.forEach((p, k) => { const x = ((p[0] - t0) / 30) * w; k ? g.lineTo(x, y(p[i])) : g.moveTo(x, y(p[i])); });
    g.stroke();
  }
  g.fillStyle = "#8a94a3"; g.font = `${11 * devicePixelRatio}px system-ui`;
  g.fillText("steering", 6, 14 * devicePixelRatio);
  g.fillStyle = "#1f9d55"; g.fillText("throttle", 70 * devicePixelRatio, 14 * devicePixelRatio);
  g.fillStyle = "#e0a030"; g.fillText("confidence", 130 * devicePixelRatio, 14 * devicePixelRatio);
}

const TRACK_STATE = { learning: "learning", known: "known", lost: "finding place" };
const driveLabel = (name) => (name[0].toUpperCase() + name.slice(1)).replace("_", " ");

function render() {
  const s = status;
  $("state").textContent = s.state || "…";
  $("state").className = `pill state ${s.state || ""}`;
  $("plant").textContent = s.plant === "car" ? "REAL CAR" : "SIMULATOR";
  $("plant").classList.toggle("car", s.plant === "car");
  const fault = s.state === "FAULT" || s.state === "ESTOP";
  $("fault").hidden = !fault;
  $("fault").textContent = fault ? `${s.state}: ${s.fault_reason || "operator"} — press Acknowledge, then Start` : "";
  $("arm").disabled = s.state !== "DISARMED";
  $("disarm").disabled = s.state !== "ARMED";
  $("ack").disabled = !fault;
  $("ack").classList.toggle("hidden-simple", !fault);
  $("controller").disabled = s.state === "ARMED";
  $("perception").disabled = s.state === "ARMED";
  $("mode-auto").classList.toggle("active", s.mode === "auto");
  $("mode-manual").classList.toggle("active", s.mode === "manual");
  for (const b of $("drive-modes").children) {
    b.classList.toggle("active", b.dataset.name === (s.drive_mode || "normal"));
    b.disabled = s.state === "ARMED";
  }
  const map = s.state === "ARMED" ? TRACK_STATE[s.track_state] : null;
  $("track-state").hidden = !map;
  $("track-state").textContent = map ? `Track: ${map}` : "";
  $("joy-wrap").classList.toggle("on", s.mode === "manual");
  document.body.classList.toggle("manual", s.mode === "manual");
  if (s.controller && $("controller").value !== s.controller) $("controller").value = s.controller;
  if (s.perception && $("perception").value !== s.perception) $("perception").value = s.perception;
  document.querySelectorAll(".sim-only").forEach((el) => el.classList.toggle("hidden", s.plant !== "sim"));
  $("rec").hidden = !s.recording;
  $("b-wheel").textContent = fmt(s.wheel_pct, " %", 0);
  $("b-speed").textContent = fmt(s.speed_pct, " %", 0);
  $("b-laps").textContent = s.laps ?? "–";
  $("b-lap").textContent = s.lap_times && s.lap_times.length ? `${s.lap_times[s.lap_times.length - 1].toFixed(2)} s` : "–";
  $("t-cmd").textContent = `${fmt(s.steering, "", 2)} / ${fmt(s.throttle, "", 2)}`;
  $("t-conf").textContent = s.valid === false ? `${fmt(s.confidence, "", 2)} (invalid)` : fmt(s.confidence, "", 2);
  $("t-width").textContent = s.road_width_cm == null ? (s.road_width_src || "–") : `${s.road_width_cm.toFixed(1)} (${s.road_width_src})`;
  $("t-age").textContent = fmt(s.frame_age_ms, " ms", 0);
  $("t-ms").textContent = `${fmt(s.perception_ms, "", 1)} / ${fmt(s.control_ms, " ms", 1)}`;
  $("t-hz").textContent = fmt(s.loop_hz, " Hz");
  $("t-times").textContent = s.lap_times && s.lap_times.length ? s.lap_times.map((x) => x.toFixed(2)).join(", ") + " s" : "–";
  $("t-road").textContent = s.on_road === undefined ? "–" : s.on_road ? "on road" : "OFF ROAD";
  $("t-max").textContent = fmt(s.max_throttle, "", 2);
  const lr = s.last_race;
  $("t-race").innerHTML = lr ? `<a href="/dashboard#race=${encodeURIComponent(lr.id)}">${lr.laps ?? 0} laps</a>` : "–";
}

function fillSelect(sel, values, label = (v) => v) {
  sel.innerHTML = "";
  for (const v of values) {
    const o = document.createElement("option");
    o.value = v; o.textContent = label(v);
    sel.appendChild(o);
  }
}

async function init() {
  setUiMode(localStorage.getItem("racelab.ui") === "advanced");
  const s = await (await fetch("/api/status")).json();
  fillSelect($("controller"), s.controllers, (c) => c.replace("_", " "));
  fillSelect($("perception"), s.perception_modes);
  $("perception").closest("label").hidden = s.perception_modes.length < 2;   // nothing to choose
  const modes = s.drive_modes || [];
  $("drive-modes").hidden = modes.length < 2;
  $("drive-modes").replaceChildren(...(modes.length < 2 ? [] : modes).map((name) => {
    const b = document.createElement("button");
    b.dataset.name = name;
    b.dataset.testid = `drive-${name}`;
    b.textContent = driveLabel(name);
    b.onclick = () => post("/api/drive_mode", { name });
    return b;
  }));
  status = s; render();
  connect();
  setInterval(drawChart, 200);
}

$("ui-mode").onclick = () => setUiMode(!document.body.classList.contains("advanced"));
$("estop").onclick = () => {
  if (ws && ws.readyState === 1) ws.send(JSON.stringify({ type: "estop" }));
  post("/api/estop");
};
$("arm").onclick = () => {
  if (status.plant === "car" && !confirm("REAL CAR: is the area clear and the car supervised?")) return;
  post("/api/arm", { confirm: status.plant === "car" });
};
$("disarm").onclick = () => post("/api/disarm");
$("ack").onclick = () => post("/api/ack");
$("controller").onchange = (e) => post("/api/controller", { name: e.target.value });
$("perception").onchange = async (e) => {
  msg("loading perception …");
  const r = await post("/api/perception", { mode: e.target.value });
  if (r.ok) msg(`perception: ${e.target.value}`);
};
$("mode-auto").onclick = () => post("/api/mode", { mode: "auto" });
$("mode-manual").onclick = () => post("/api/mode", { mode: "manual" });
$("reset").onclick = () => post("/api/reset", { new_track: false, random_style: $("randstyle").checked });
$("newtrack").onclick = () => post("/api/reset", { new_track: true, random_style: $("randstyle").checked });

// ---- joystick: pad (pointer/touch) + keyboard; sent at 20 Hz while manual, zero on release (dead-man)
const pad = $("joy"), knob = $("knob");
function setJoy(steering, throttle, active) {
  joy = { steering: Math.max(-1, Math.min(1, steering)), throttle: Math.max(0, Math.min(1, throttle)), active };
  knob.style.left = `${50 + 50 * joy.steering}%`;
  knob.style.top = `${100 - 100 * joy.throttle}%`;
}
function fromPointer(ev) {
  const r = pad.getBoundingClientRect();
  setJoy(((ev.clientX - r.left) / r.width) * 2 - 1, 1 - (ev.clientY - r.top) / r.height, true);
}
pad.addEventListener("pointerdown", (ev) => {
  fromPointer(ev);
  try { pad.setPointerCapture(ev.pointerId); } catch { /* synthetic / already released pointer */ }
});
pad.addEventListener("pointermove", (ev) => { if (joy.active) fromPointer(ev); });
const release = () => setJoy(0, 0, false);
pad.addEventListener("pointerup", release);
pad.addEventListener("pointercancel", release);
pad.addEventListener("lostpointercapture", release);

const keys = new Set();
window.addEventListener("keydown", (ev) => {
  if (ev.target.tagName === "SELECT" || ev.target.tagName === "INPUT") return;
  if (ev.code === "Space") { ev.preventDefault(); $("estop").click(); return; }
  keys.add(ev.key.toLowerCase());
});
window.addEventListener("keyup", (ev) => keys.delete(ev.key.toLowerCase()));
window.addEventListener("blur", () => { keys.clear(); release(); });
document.addEventListener("visibilitychange", () => { if (document.hidden) { keys.clear(); release(); } });

setInterval(() => {
  if (status.mode !== "manual" || !ws || ws.readyState !== 1) return;
  let s = joy.steering, t = joy.throttle;
  if (keys.size) {
    s = (keys.has("d") ? 1 : 0) - (keys.has("a") ? 1 : 0);
    t = keys.has("w") ? 0.6 : 0;
  }
  ws.send(JSON.stringify({ type: "joystick", steering: s, throttle: t }));
}, 50);

init();
