// Draw & Drive (extension E1): draw or click, see whether the car can follow, fix, preview.
// The server answers in metres (x right, y up). With a drive session on the server (--draw) the
// page also shows the live overhead video and offers Go; planning alone never moves anything.
import { DS, extend, matchLevels, smoothLine } from "/static/ink.js?v=3";

const $ = (id) => document.getElementById(id);
const cv = $("cv"), ctx = cv.getContext("2d");
const COLORS = ["#4ade80", "#f5b73d", "#ff7b7b"], LEVELS = ["green", "yellow", "red"];
const INK = "#dbe3ee";                      // a drawn line that is not checked yet
const TIP_M = 0.05;                         // the line this close to the pen still changes shape: not coloured
const FADE_MS = 160;
const HINTS = {
  draw: "Start at the car and draw where it should go.",
  target: "Click the point the car should reach.",
  move: "Drag the car to move it. Drag the round handle to turn it.",
};
const TITLES = { green: "The car can drive this", yellow: "Possible, but at the limit", red: "The car cannot drive this" };
const HANDLE_M = 0.13;                      // distance of the turning handle from the rear axle

let meta = null, area = [1.5, 0.8], vCap = 0.12;
let start = { x: 0.12, y: 0.4, yaw: 0 };
let tool = "draw";
let input = null;                           // {kind: "stroke", points} | {kind: "target", x, y}
let plan = null;                            // last server answer
let original = null;                        // the drawing's own plan while a fix is offered
let stroke = null;                          // {samples, pen} while the pen is down
let ink = null;                             // {pts, level}: the drawn line, shown until its plan has faded in
let live = null;                            // last answer while drawing
let fadeT0 = 0;                             // when the plan of the drawing arrived
let drag = null;                            // {kind: "move", dx, dy} | {kind: "turn"}
let mark = null;                            // [from, to] arc length of the highlighted problem
let anim = null;                            // {t0, drive}
let busy = false;
let drive = null;                           // newest status of the drive session; null = planning only
let trail = [];                             // where the car really went
let past = null;                            // path of the last drive, drawn faintly
let outcome = null;                         // result of the last drive, until something new is drawn
let holdPose = 0;                           // the car was just moved here: ignore older poses until then
let gen = 0;                                // answers of an older generation are ignored
const history = [];
let view = { s: 100, ox: 0, oy: 0, w: 0, h: 0 };

// ---------------------------------------------------------------- server
async function api(what, body) {
  const r = await fetch(`/api/draw/${what}`, {
    method: "POST", headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ start, area, v_cap: vCap, ...body }),
  });
  const d = await r.json().catch(() => ({}));
  if (!r.ok) {
    const err = new Error(typeof d.detail === "string" ? d.detail : r.statusText);
    err.status = r.status;
    throw err;
  }
  return d;
}
function msg(text = "", bad = false) { $("msg").textContent = text; $("msg").classList.toggle("bad", bad); }

/** Quick check, then the simulated drives; a newer input makes both answers irrelevant. */
async function evaluate(keepInk = false) {
  const g = ++gen;
  stopAnim(); mark = null; original = null; plan = null; busy = true;
  if (!keepInk) ink = null;
  msg(); render();
  if (!input) { busy = false; render(); return; }
  try {
    const first = await api(input.kind, input.kind === "stroke" ? { points: input.points } : { x: input.x, y: input.y });
    if (g !== gen) return;
    plan = first; fadeT0 = performance.now(); render();
    if (plan.verdict !== "red") {
      const full = await api("simulate", { path: plan.path });
      if (g !== gen) return;
      plan = full;
    }
  } catch (e) {
    if (g !== gen) return;
    msg(e.message, true);
  }
  busy = false; render();
}

let liveBusy = false;
/** While drawing: colour the line so far. One request at a time; the newest line goes next. */
async function liveCheck() {
  if (liveBusy || !stroke || !ink || ink.pts.length < 8) return;
  const g = gen, pts = ink.pts;
  liveBusy = true;
  try {
    const p = await api("stroke", { points: pts });
    if (stroke && g === gen) {
      live = p;
      // the samples behind the tip no longer move, so their colours stay valid as the line grows
      ink.level = matchLevels(pts, p.path, p.level).slice(0, Math.max(0, pts.length - Math.round(TIP_M / DS)));
      render();
    }
  } catch { /* too short yet, or replaced: the final check reports problems */ }
  setTimeout(() => { liveBusy = false; if (stroke && ink && ink.pts !== pts) liveCheck(); }, 30);
}

// ---------------------------------------------------------------- history
const locked = () => !!drive && drive.state === "ARMED";
const snapshot = () => JSON.stringify({ input, start });
function remember() { history.push(snapshot()); if (history.length > 50) history.shift(); }
function undo() {
  if (!history.length) return;
  ({ input, start } = JSON.parse(history.pop()));
  evaluate();
}
function clearAll() { remember(); input = null; evaluate(); }

// ---------------------------------------------------------------- geometry and drawing
const toPx = (x, y) => [view.ox + x * view.s, view.oy - y * view.s];
const toW = (px, py) => [(px - view.ox) / view.s, (view.oy - py) / view.s];
const clampW = ([x, y]) => [Math.max(0, Math.min(area[0], x)), Math.max(0, Math.min(area[1], y))];

function layout() {
  const pad = 0.05, w = cv.clientWidth;
  const maxH = Math.max(220, window.innerHeight - (window.innerWidth > 860 ? 190 : 330));
  const s = Math.min(w / (area[0] + 2 * pad), maxH / (area[1] + 2 * pad));
  const h = Math.round(s * (area[1] + 2 * pad));
  const d = window.devicePixelRatio || 1;
  cv.style.height = `${h}px`;
  cv.width = Math.round(w * d); cv.height = Math.round(h * d);
  ctx.setTransform(d, 0, 0, d, 0, 0);
  view = { s, w, h, ox: (w - area[0] * s) / 2, oy: h - pad * s };
  const im = $("video").style, edge = 1;     // the canvas has a 1 px border
  im.left = `${view.ox - pad * s + edge}px`; im.top = `${edge}px`; im.width = `${s * (area[0] + 2 * pad)}px`; im.height = `${h}px`;
  paint();
}
function line(pts) {
  ctx.beginPath();
  pts.forEach((p, i) => { const [x, y] = toPx(p[0], p[1]); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
  ctx.stroke();
}
function drawFloor() {
  const [x0, y1] = toPx(0, 0), [x1, y0] = toPx(area[0], area[1]);
  ctx.clearRect(0, 0, view.w, view.h);
  ctx.lineWidth = 1;
  if (!drive) { ctx.fillStyle = "#222933"; ctx.fillRect(x0, y0, x1 - x0, y1 - y0); }
  ctx.strokeStyle = drive ? "transparent" : "rgba(255,255,255,.045)";
  for (let x = 0.2; x < area[0] - 0.01; x += 0.2) line([[x, 0], [x, area[1]]]);
  for (let y = 0.2; y < area[1] - 0.01; y += 0.2) line([[0, y], [area[0], y]]);
  ctx.strokeStyle = drive ? "rgba(255,255,255,.6)" : "rgba(255,255,255,.28)"; ctx.strokeRect(x0, y0, x1 - x0, y1 - y0);
  // scale: one floor square
  const ink = drive ? "rgba(15,19,24,.75)" : "rgba(255,255,255,.55)";      // on the video the floor is light
  ctx.fillStyle = ink; ctx.font = '12px "Segoe UI", system-ui, sans-serif';
  ctx.strokeStyle = ink; ctx.lineWidth = 2;
  const m = 10, len = 0.2 * view.s;
  ctx.beginPath(); ctx.moveTo(x1 - m - len, y1 - m); ctx.lineTo(x1 - m, y1 - m); ctx.stroke();
  ctx.textAlign = "center"; ctx.fillText("20 cm", x1 - m - len / 2, y1 - m - 7); ctx.textAlign = "start";
}
function drawPlan(p) {
  ctx.lineJoin = ctx.lineCap = "round";
  if (!locked()) { ctx.lineWidth = meta.car.width * view.s; ctx.strokeStyle = drive ? "rgba(15,19,24,.45)" : "rgba(255,255,255,.06)"; line(p.path); }
  // one stroke per run of equal colour; red is dashed, so colour is not the only sign
  for (let i = 0; i < p.path.length - 1;) {
    let j = i + 1;
    while (j < p.path.length - 1 && p.level[j] === p.level[i]) j++;
    const lv = p.level[i];
    ctx.lineCap = lv === 2 ? "butt" : "round";
    ctx.setLineDash(lv === 2 ? [9, 5] : []);
    ctx.lineWidth = 4; ctx.strokeStyle = COLORS[lv];
    line(p.path.slice(i, j + 1));
    i = j;
  }
  ctx.setLineDash([]);
  const [ex, ey] = toPx(...p.path[p.path.length - 1]);
  ctx.beginPath(); ctx.arc(ex, ey, 6, 0, 2 * Math.PI); ctx.fillStyle = "#0f1318"; ctx.fill();
  ctx.lineWidth = 3; ctx.strokeStyle = COLORS[p.level[p.level.length - 1]]; ctx.stroke();
}
function pathPart(p, [a, b]) {
  const out = [];
  let s = 0;
  p.path.forEach((q, i) => {
    if (i) s += Math.hypot(q[0] - p.path[i - 1][0], q[1] - p.path[i - 1][1]);
    if (s >= a - 0.012 && s <= b + 0.012) out.push(q);
  });
  return out;
}
function drawCar(pose, ghost = false) {
  const c = meta.car, [x, y] = toPx(pose.x, pose.y), s = view.s;
  ctx.save(); ctx.translate(x, y); ctx.rotate(-pose.yaw); ctx.globalAlpha = ghost ? 0.35 : 1;
  const L = c.length * s, W = c.width * s, back = -c.rear_overhang * s;
  ctx.fillStyle = "#e8ecf2"; ctx.beginPath(); ctx.roundRect(back, -W / 2, L, W, W * 0.24); ctx.fill();
  ctx.fillStyle = "#2563eb"; ctx.beginPath(); ctx.roundRect(back + L * 0.52, -W * 0.36, L * 0.2, W * 0.72, W * 0.1); ctx.fill();
  ctx.restore();
}
/** On the video the car itself is visible: only show that it is tracked, and where. */
function drawTracked(pose) {
  const c = meta.car, [x, y] = toPx(pose.x, pose.y), s = view.s, g = 5;
  ctx.save(); ctx.translate(x, y); ctx.rotate(-pose.yaw);
  ctx.strokeStyle = "#2563eb"; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.roundRect(-c.rear_overhang * s - g, -c.width * s / 2 - g, c.length * s + 2 * g, c.width * s + 2 * g, 6); ctx.stroke();
  ctx.restore();
}
const handle = () => [start.x + HANDLE_M * Math.cos(start.yaw), start.y + HANDLE_M * Math.sin(start.yaw)];

/** The drawn line itself: one smooth line, coloured where it has been checked. */
function drawInk({ pts, level }) {
  ctx.lineJoin = ctx.lineCap = "round"; ctx.lineWidth = 4;
  for (let i = 0; i < pts.length - 1;) {
    const lv = level[i] ?? null;
    let j = i + 1;
    while (j < pts.length - 1 && (level[j] ?? null) === lv) j++;
    ctx.strokeStyle = lv === null ? INK : COLORS[lv];
    line(pts.slice(i, j + 1));
    i = j;
  }
}

let frame = 0;
/** Ask for a repaint: many pointer events and answers, at most one paint per screen frame. */
function draw() { if (!frame) frame = requestAnimationFrame(() => { frame = 0; paint(); }); }

function paint() {
  if (!meta) return;
  if (stroke && stroke.moved) {
    stroke.moved = false;
    ink.pts = smoothLine(stroke.samples, stroke.pen, stroke.sigma);
    liveCheck();
  }
  drawFloor();
  if (original) { ctx.setLineDash([3, 6]); ctx.lineWidth = 2; ctx.strokeStyle = "rgba(255,255,255,.5)"; line(original.path); ctx.setLineDash([]); }
  if (anim) {                                // the varied drives show how far the car may stray
    ctx.lineWidth = 1.5; ctx.strokeStyle = "rgba(110,162,255,.35)";
    for (const v of plan.drive.varied) line(v);
  }
  const k = plan && ink ? Math.min(1, (performance.now() - fadeT0) / FADE_MS) : 1;
  if (ink && (!plan || k < 1)) drawInk(ink);
  else if (!plan && input && input.kind === "stroke") drawInk({ pts: input.points, level: [] });
  if (plan) { ctx.globalAlpha = locked() ? 0.6 : k; drawPlan(plan); ctx.globalAlpha = 1; }
  if (k < 1) draw(); else if (plan) ink = null;
  if (plan && mark) {
    const part = pathPart(plan, mark);
    if (part.length) { ctx.lineCap = "round"; ctx.lineWidth = 16; ctx.strokeStyle = "rgba(255,255,255,.28)"; line(part.length > 1 ? part : [part[0], part[0]]); }
  }
  if (input && input.kind === "target" && !plan) {
    const [x, y] = toPx(input.x, input.y);
    ctx.beginPath(); ctx.arc(x, y, 7, 0, 2 * Math.PI); ctx.lineWidth = 2; ctx.strokeStyle = "#e8ecf2"; ctx.stroke();
  }
  if (tool === "move" && !anim) {
    const h = handle(), [hx, hy] = toPx(...h);
    ctx.lineWidth = 1.5; ctx.strokeStyle = "rgba(110,162,255,.8)"; line([[start.x, start.y], h]);
    ctx.beginPath(); ctx.arc(hx, hy, 8, 0, 2 * Math.PI); ctx.fillStyle = "#2563eb"; ctx.fill(); ctx.strokeStyle = "#fff"; ctx.stroke();
  }
  if (past && !plan) { ctx.setLineDash([3, 6]); ctx.lineWidth = 2; ctx.strokeStyle = "rgba(15,19,24,.6)"; line(past); ctx.setLineDash([]); }
  if (trail.length > 1) { ctx.lineJoin = ctx.lineCap = "round"; ctx.lineWidth = 3; ctx.strokeStyle = "#1d4ed8"; line(trail); }
  if (!drive) drawCar(start, !!anim);
  else if (drag) drawCar(start);
  else if (drive.tracking && drive.seen && !locked()) drawTracked({ x: drive.seen[0], y: drive.seen[1], yaw: start.yaw });
  if (anim) drawCar(anim.pose);
}

// ---------------------------------------------------------------- panel
/** Driving, stopped or arrived: the panel shows only that. False = show the plan as usual. */
function renderDrive() {
  const s = drive, on = s.state === "ARMED", latched = s.state === "FAULT" || s.state === "ESTOP";
  $("state").textContent = s.state; $("state").className = `pill state ${s.state}`;
  $("stop").disabled = !on;
  $("ack").hidden = !latched;
  for (const k of ["draw", "target", "move"]) $(`tool-${k}`).disabled = on;
  $("speed").disabled = on;
  cv.classList.toggle("locked", on);
  $("go-row").hidden = latched;
  $("go").disabled = !(plan && !busy && plan.verdict !== "red" && s.state === "DISARMED" && s.standing && !anim);
  const show = on || latched || (outcome && !input);
  $("play").hidden = show;
  if (!show) return false;
  $("verdict").classList.remove("drawing");
  $("reasons").replaceChildren(); $("fix").hidden = $("choice").hidden = true;
  $("undo").disabled = $("clear").disabled = true;
  if (on) {
    $("verdict").dataset.level = "none"; $("v-title").textContent = `Driving, ${Math.round(100 * (s.progress ?? 0))} %`;
    $("v-sub").textContent = "";
    $("facts").hidden = !plan;
  } else if (latched) {
    $("verdict").dataset.level = "red"; $("v-title").textContent = s.state === "ESTOP" ? "Emergency stop" : "Stopped";
    $("v-sub").textContent = s.state === "ESTOP" ? "The car stays stopped until you acknowledge." : `${cap(s.fault_reason)}.`;
    $("facts").hidden = true;
  } else {
    const o = outcome;
    $("verdict").dataset.level = o.finished ? "green" : "none";
    $("v-title").textContent = o.finished ? "Arrived" : { FAULT: "Stopped for safety", ESTOP: "Emergency stop" }[o.end_state] ?? "Stopped by you";
    $("v-sub").textContent = o.end_state === "FAULT" ? `${cap(o.fault_reason)}. Draw the next path.` : `${o.time_s} s, at most ${(o.max_offset_mm / 10).toFixed(1)} cm off the path`
      + (o.end_error_mm == null ? "." : `, ${(o.end_error_mm / 10).toFixed(1)} cm from the end point.`) + " Draw the next path.";
    $("facts").hidden = true;
  }
  draw();
  return true;
}
const cap = (t) => t ? t[0].toUpperCase() + t.slice(1) : "";

/** While the pen is down the panel stays calm: verdict and one reason, the rest after the check. */
function renderLive() {
  const worst = Math.max(-1, ...ink.level.map((l) => l ?? -1));
  $("verdict").classList.add("drawing");
  $("verdict").dataset.level = worst < 0 ? "none" : LEVELS[worst];
  $("v-title").textContent = worst < 0 ? "Drawing…" : TITLES[LEVELS[worst]];
  $("v-sub").textContent = worst > 0 ? live.checks.find((c) => !c.ok)?.message ?? "" : "";
  $("facts").hidden = !live;
  if (live) { $("f-length").textContent = `${live.length_m.toFixed(2)} m`; $("f-time").textContent = "–"; }
  $("reasons").replaceChildren();
  $("fix").hidden = $("choice").hidden = true;
  for (const id of ["play", "undo", "clear", "go"]) $(id).disabled = true;
  $("play").textContent = "Preview drive";
  draw();
}

function render() {
  if (stroke) { renderLive(); return; }
  if (drive && renderDrive()) return;
  $("verdict").classList.remove("drawing");
  const lv = plan ? plan.verdict : "none";
  const final = plan && !busy;
  $("verdict").dataset.level = busy && lv !== "red" ? "none" : lv;
  $("v-title").textContent = busy ? "Checking…" : plan ? TITLES[lv] : input ? "No path" : "Draw a path";
  const fail = plan ? plan.checks.filter((c) => !c.ok) : [];
  let sub = "";
  if (original) sub = `Fixed path, moved by up to ${(100 * plan.shift_m).toFixed(1)} cm. The original is dotted.`;
  else if (final && lv === "green") sub = plan.checks.find((c) => c.name === "simulated_drive")?.message || "";
  else if (!plan && !busy && !input) sub = "The colours show at once where the car can follow it.";
  $("v-sub").textContent = sub;
  $("facts").hidden = !plan;
  if (plan) {
    $("f-length").textContent = `${plan.length_m.toFixed(2)} m`;
    const r = plan.time_range_s;
    const lo = r && Math.round(r[0]), hi = r && Math.round(r[1]);
    $("f-time").textContent = lv === "red" ? "–" : r ? (lo === hi ? `${lo} s` : `${lo}–${hi} s`) : `~${Math.round(plan.time_s)} s`;
  }
  $("reasons").replaceChildren(...(busy && lv !== "red" ? [] : fail).map((c) => {
    const li = document.createElement("li"), b = document.createElement("button");
    li.className = c.severity; b.textContent = c.message;
    if (c.where.length === 2) { b.title = "Show on the path"; b.onclick = () => { mark = c.where; draw(); }; }
    li.append(b);
    return li;
  }));
  $("fix").hidden = !(final && lv !== "green" && !original);
  $("choice").hidden = !original;
  $("play").disabled = !(final && plan.drive);
  $("play").textContent = anim ? "Stop preview" : "Preview drive";
  $("undo").disabled = !history.length;
  $("clear").disabled = !input;
  draw();
}

// ---------------------------------------------------------------- preview animation (real time)
function stopAnim() { if (anim) cancelAnimationFrame(anim.id); anim = null; }
function play() {
  if (anim) { stopAnim(); render(); return; }
  const n = plan.drive.nominal, end = n[n.length - 1][0];
  anim = { t0: performance.now(), pose: start, i: 0, id: 0 };
  render();
  const step = (now) => {
    if (!anim) return;
    const t = (now - anim.t0) / 1000;
    while (anim.i < n.length - 2 && n[anim.i + 1][0] <= t) anim.i++;
    const a = n[anim.i], b = n[anim.i + 1], k = Math.max(0, Math.min(1, (t - a[0]) / Math.max(1e-6, b[0] - a[0])));
    anim.pose = { x: a[1] + k * (b[1] - a[1]), y: a[2] + k * (b[2] - a[2]), yaw: a[3] + k * (b[3] - a[3]) };
    paint();
    if (t < end + 0.8) anim.id = requestAnimationFrame(step); else { stopAnim(); render(); }
  };
  anim.id = requestAnimationFrame(step);
}

// ---------------------------------------------------------------- input
function setTool(t) {
  tool = t;
  for (const k of ["draw", "target", "move"]) {
    $(`tool-${k}`).classList.toggle("active", k === t);
    $(`tool-${k}`).setAttribute("aria-pressed", String(k === t));
  }
  cv.classList.toggle("move", t === "move");
  $("hint").textContent = HINTS[t];
  draw();
}
const evW = (e) => { const r = cv.getBoundingClientRect(); return toW(e.clientX - r.left - 1, e.clientY - r.top - 1); };
const near = (a, b, px) => Math.hypot(a[0] - b[0], a[1] - b[1]) * view.s <= px;

cv.addEventListener("pointerdown", (e) => {
  if (!meta || e.button !== 0 || locked()) return;
  if (drive && drive.state !== "DISARMED") { msg("Acknowledge the stop first.", true); return; }
  const w = evW(e);
  if (tool === "move") {
    const mid = [start.x + 0.02 * Math.cos(start.yaw), start.y + 0.02 * Math.sin(start.yaw)];
    if (near(w, handle(), 20)) drag = { kind: "turn" };
    else if (near(w, mid, Math.max(24, 0.05 * view.s))) drag = { kind: "move", dx: start.x - w[0], dy: start.y - w[1] };
    else return;
    remember(); stopAnim(); cv.classList.add("dragging");
  } else if (tool === "target") {
    remember(); forget();
    const [x, y] = clampW(w);
    input = { kind: "target", x, y };
    evaluate();
    return;
  } else {
    gen++; stopAnim(); busy = false; plan = null; original = null; mark = null; msg();
    const p = clampW(w);
    // steady the hand by about 2 cm of floor, a little more where a pixel covers more floor (phone)
    forget();
    stroke = { samples: [p], pen: p, moved: false, sigma: Math.min(0.03, Math.max(0.02, 6 / view.s)) };
    ink = { pts: [p], level: [] }; live = null;
  }
  try { cv.setPointerCapture(e.pointerId); } catch { /* synthetic pointer */ }
  render();
});
cv.addEventListener("pointermove", (e) => {
  if (stroke) {
    const all = e.getCoalescedEvents?.() ?? [];      // may be empty (synthetic events, some browsers)
    for (const c of all.length ? all : [e]) {
      const w = clampW(evW(c));
      if (stroke.samples.length < 2400) { extend(stroke.samples, w); stroke.pen = w; }
    }
    stroke.moved = true;
    draw();
  } else if (drag) {
    const w = evW(e);
    if (drag.kind === "turn") start = { ...start, yaw: Math.atan2(w[1] - start.y, w[0] - start.x) };
    else { const [x, y] = clampW([w[0] + drag.dx, w[1] + drag.dy]); start = { ...start, x, y }; }
    plan = null; original = null; draw();
  }
});
function finish() {
  if (stroke) {
    ink.pts = smoothLine(stroke.samples, stroke.pen, stroke.sigma);
    const short = stroke.samples.length < 0.03 / DS;
    stroke = null;
    if (short) { evaluate(); return; }             // a click, not a drawing: keep what was there
    remember();
    input = { kind: "stroke", points: ink.pts };
    evaluate(true);
  } else if (drag) {
    drag = null; cv.classList.remove("dragging");
    if (drive) { holdPose = performance.now() + 1200; post("/api/drive/place", start); }
    evaluate();
  }
}
cv.addEventListener("pointerup", finish);
cv.addEventListener("pointercancel", () => { stroke = null; drag = null; cv.classList.remove("dragging"); evaluate(); });

for (const k of ["draw", "target", "move"]) $(`tool-${k}`).onclick = () => setTool(k);
$("undo").onclick = undo;
$("clear").onclick = clearAll;
$("play").onclick = play;
$("fix").onclick = async () => {
  const g = ++gen, before = plan;
  stopAnim(); mark = null; busy = true; msg(); render();
  try {
    const f = await api("fix", { path: before.path });
    if (g !== gen) return;
    const full = await api("simulate", { path: f.path });
    if (g !== gen) return;
    original = before; plan = { ...full, shift_m: f.shift_m };
  } catch (e) { if (g !== gen) return; msg(e.message, true); }
  busy = false; render();
};
$("keep").onclick = () => { remember(); input = { kind: "stroke", points: plan.path }; original = null; render(); };
$("revert").onclick = () => { stopAnim(); plan = original; original = null; render(); };
document.addEventListener("keydown", (e) => {
  if (drive && e.code === "Space") { e.preventDefault(); estop(); return; }
  if (locked()) return;
  if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === "z" && e.target.tagName !== "INPUT") { e.preventDefault(); undo(); }
});
function settings() {
  const w = Number($("area-w").value), h = Number($("area-h").value);
  if (!(w >= 0.4 && w <= 5 && h >= 0.4 && h <= 5)) { msg("Area sides must be 0.4 to 5 m", true); return; }
  area = [w, h]; vCap = Number($("speed").value);
  start = { ...start, x: Math.min(start.x, w - 0.06), y: Math.min(start.y, h - 0.03) };
  layout(); evaluate();
}
for (const id of ["area-w", "area-h", "speed"]) $(id).addEventListener("change", settings);

// ---------------------------------------------------------------- drive session
let ws = null;
/** Something new is drawn: the last drive is history. */
function forget() { trail = []; past = null; outcome = null; }
async function post(path, body = {}) {
  try {
    const r = await fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
    if (r.ok) return true;
    const d = await r.json().catch(() => ({}));
    msg(cap(typeof d.detail === "string" ? d.detail : r.statusText), true);
  } catch { msg("No connection to the server.", true); }
  return false;
}
function estop() {
  if (ws && ws.readyState === 1) ws.send(JSON.stringify({ type: "estop" }));
  post("/api/estop");
}
function onStatus(s) {
  const old = drive;
  drive = s;
  if (s.pose && (s.state === "ARMED" || (outcome && !s.standing && s.tracking && !drag && performance.now() > holdPose))) {      // also while it rolls to a stop
    const q = trail[trail.length - 1];
    if (!q || Math.hypot(q[0] - s.pose[0], q[1] - s.pose[1]) > 0.004) { trail.push(s.pose); draw(); }
  }
  if (old && old.state === "ARMED" && s.state !== "ARMED") {       // the drive is over, one way or another
    outcome = s.last_drive; past = plan ? plan.path : null;
    input = null; plan = null; ink = null; original = null; history.length = 0;
  }
  if (s.state !== "ARMED" && s.standing && !drag && !stroke && performance.now() > holdPose) {
    const [x, y, yaw] = s.pose, turn = Math.abs(Math.atan2(Math.sin(yaw - start.yaw), Math.cos(yaw - start.yaw)));
    if (Math.hypot(x - start.x, y - start.y) > 0.006 || turn > 0.05) {
      start = { x, y, yaw };
      if (input) evaluate(true); else draw();
    }
  }
  const key = (v) => v && [v.state, v.tracking, v.standing, v.fault_reason, v.progress].join();
  if (key(old) !== key(s) || !old) render();
}
function connect() {
  ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws`);
  ws.onopen = () => { alive(); msg(); };
  ws.onmessage = (e) => onStatus(JSON.parse(e.data));
  ws.onclose = () => { msg("Connection lost. A driving car stops by itself.", true); setTimeout(connect, 1000); };
}
const alive = () => { if (ws && ws.readyState === 1) ws.send('{"type":"alive"}'); };
function startDriving(status) {
  drive = status;
  document.body.classList.add("has-session");
  $("note").textContent = status.plant === "sim" ? "Simulator" : "REAL CAR";
  $("note").classList.toggle("car", status.plant !== "sim");
  $("note").title = "";
  for (const id of ["state", "estop", "go-row", "video", "fpv-box", "lg-driven"]) $(id).hidden = false;
  $("fault-row").hidden = status.plant !== "sim";
  $("tool-move").hidden = status.plant !== "sim";
  $("area-row").hidden = true;                       // the marked rectangle on the floor
  document.querySelector('nav.nav a[href="/"]')?.remove();      // lane following is another server mode
  $("video").src = "/video.mjpg"; $("fpv").src = "/api/drive/fpv.mjpg";
  $("estop").onclick = estop;
  $("stop").onclick = () => post("/api/disarm");
  $("ack").onclick = () => { $("fault").value = "none"; if (status.plant === "sim") post("/api/drive/fault", { name: "none" }); post("/api/ack"); };
  $("fault").onchange = () => post("/api/drive/fault", { name: $("fault").value });
  $("go").onclick = async () => {
    const real = status.plant !== "sim";
    if (real && !confirm("REAL CAR: is the area clear and the car supervised?")) return;
    stopAnim(); mark = null; original = null; trail = []; msg();
    $("go").disabled = true;
    if (!(await post("/api/drive/go", { path: plan.path, v_cap: vCap, confirm: real }))) render();
  };
  connect();
  setInterval(alive, 500);
}

// ---------------------------------------------------------------- start
meta = await (await fetch("/api/draw/meta")).json();
area = meta.area; start = meta.start; vCap = meta.v_cap;
$("area-w").value = area[0]; $("area-h").value = area[1];
$("speed").replaceChildren(...meta.speeds.map((v) => new Option(`${v.toFixed(2)} m/s`, v, v === vCap, v === vCap)));
const cm = (v) => Math.round(100 * v);
$("limits").textContent = `Tightest turn at the slowest speed: left ${cm(meta.min_radius.left)} cm, right ${cm(meta.min_radius.right)} cm. `
  + "Provisional values, to be measured again on your floor.";
new ResizeObserver(layout).observe(cv.parentElement);
window.addEventListener("resize", layout);
setTool("draw"); layout();
const status = await (await fetch("/api/status")).json();
if (status.session === "draw") startDriving(status);
layout(); render();
