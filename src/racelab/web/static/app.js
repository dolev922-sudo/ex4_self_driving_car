// racelab Live page: telemetry over WebSocket, actions over HTTP, joystick over WebSocket.
const $ = (id) => document.getElementById(id);
let ws = null;
let status = {};
let joy = { steering: 0, throttle: 0, active: false };

async function post(path, body = {}) {
  const r = await fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
  if (!r.ok) {
    const e = await r.json().catch(() => ({ detail: r.statusText }));
    alert(e.detail || r.statusText);
  }
  return r;
}

function connect() {
  ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws`);
  ws.onopen = () => { $("conn").textContent = "connected"; };
  ws.onclose = () => { $("conn").textContent = "disconnected"; setTimeout(connect, 1000); };
  ws.onmessage = (ev) => { status = JSON.parse(ev.data); render(); };
}

function fmt(v, unit = "", digits = 1) { return v === null || v === undefined ? "–" : `${Number(v).toFixed(digits)}${unit}`; }

function render() {
  const s = status;
  $("state").textContent = s.state || "…";
  $("state").className = `pill state ${s.state || ""}`;
  $("plant").textContent = s.plant === "car" ? "REAL CAR" : "SIMULATOR";
  const fault = (s.state === "FAULT" || s.state === "ESTOP");
  $("fault").hidden = !fault;
  $("fault").textContent = fault ? `${s.state}: ${s.fault_reason || "operator"} — press Acknowledge, then Start` : "";
  $("arm").disabled = s.state !== "DISARMED";
  $("disarm").disabled = s.state !== "ARMED";
  $("ack").disabled = !fault;
  $("controller").disabled = s.state === "ARMED";
  $("mode-auto").classList.toggle("active", s.mode === "auto");
  $("mode-manual").classList.toggle("active", s.mode === "manual");
  $("joy-wrap").classList.toggle("on", s.mode === "manual");
  if (s.controller && $("controller").value !== s.controller) $("controller").value = s.controller;
  document.querySelectorAll(".sim-only").forEach((el) => el.classList.toggle("hidden", s.plant !== "sim"));
  $("t-wheel").textContent = fmt(s.wheel_pct, " %");
  $("t-speed").textContent = fmt(s.speed_pct, " %");
  $("t-conf").textContent = s.valid === false ? `${fmt(s.confidence, "", 2)} (invalid)` : fmt(s.confidence, "", 2);
  $("t-age").textContent = fmt(s.frame_age_ms, " ms", 0);
  $("t-ms").textContent = `${fmt(s.perception_ms, "", 1)} / ${fmt(s.control_ms, " ms", 1)}`;
  $("t-hz").textContent = fmt(s.loop_hz, " Hz");
  $("t-laps").textContent = s.laps ?? "–";
  $("t-times").textContent = s.lap_times && s.lap_times.length ? s.lap_times.map((x) => x.toFixed(2)).join(", ") + " s" : "–";
  $("t-road").textContent = s.on_road === undefined ? "–" : (s.on_road ? "on road" : "OFF ROAD");
}

async function init() {
  const s = await (await fetch("/api/status")).json();
  for (const c of s.controllers) {
    const o = document.createElement("option");
    o.value = c; o.textContent = c.replace("_", " ");
    $("controller").appendChild(o);
  }
  status = s; render();
  connect();
}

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
$("mode-auto").onclick = () => post("/api/mode", { mode: "auto" });
$("mode-manual").onclick = () => post("/api/mode", { mode: "manual" });
$("reset").onclick = () => post("/api/reset", { new_track: false, random_style: $("randstyle").checked });
$("newtrack").onclick = () => post("/api/reset", { new_track: true, random_style: $("randstyle").checked });

// ---- joystick: pad (pointer) + keyboard; sent at 20 Hz while active, zero on release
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
pad.addEventListener("pointerdown", (ev) => { pad.setPointerCapture(ev.pointerId); fromPointer(ev); });
pad.addEventListener("pointermove", (ev) => { if (joy.active) fromPointer(ev); });
const release = () => setJoy(0, 0, false);
pad.addEventListener("pointerup", release);
pad.addEventListener("pointercancel", release);

const keys = new Set();
window.addEventListener("keydown", (ev) => {
  if (ev.code === "Space") { ev.preventDefault(); $("estop").click(); return; }
  keys.add(ev.key.toLowerCase());
});
window.addEventListener("keyup", (ev) => keys.delete(ev.key.toLowerCase()));
window.addEventListener("blur", () => { keys.clear(); release(); });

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
