// Track Studio editor (M5). Plain JS, no build step.
"use strict";
const $ = (id) => document.getElementById(id);
const cv = $("cv"), ctx = cv.getContext("2d");

let spec = null;          // {name, width, control_points, style, source, notes}
let geo = null;           // server geometry for the current spec
let view = { s: 300, ox: 0, oy: 0 };   // px per metre, offset (px)
let drag = null;          // {kind:"point", i} | {kind:"pan", x, y, ox, oy}
let selected = 0;
const undoStack = [];
let buildSeq = 0, buildTimer = null, fpvTimer = null;

// ---------------------------------------------------------------- api
async function api(path, body, method) {
  const r = await fetch(path, {
    method: method || (body === undefined ? "GET" : "POST"),
    headers: body === undefined ? {} : { "Content-Type": "application/json" },
    body: body === undefined ? undefined : JSON.stringify(body),
  });
  const data = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(data.detail || r.statusText);
  return data;
}
function msg(text, isError) { $("msg").textContent = text || ""; $("msg").className = "small" + (isError ? " error" : ""); }

function vehicle() {
  const v = {};
  if ($("v-left").value !== "") v.steer_full_left_deg = Number($("v-left").value);
  if ($("v-right").value !== "") v.steer_full_right_deg = Number($("v-right").value);
  return v;
}
function currentSpec() {
  return { ...spec, name: $("name").value.trim() || "track", width: Number($("width").value) };
}

// ---------------------------------------------------------------- build / render
function scheduleBuild(fit) {
  clearTimeout(buildTimer);
  buildTimer = setTimeout(() => build(fit), 120);
}
async function build(fit) {
  const seq = ++buildSeq;
  try {
    const g = await api("/api/studio/build", { spec: currentSpec(), vehicle: vehicle() });
    if (seq !== buildSeq) return;          // a newer edit is on its way
    setGeometry(g, fit);
    msg("");
  } catch (e) { if (seq === buildSeq) msg(e.message, true); }
}
function setGeometry(g, fit) {
  geo = g;
  spec = { ...g.spec };
  $("name").value = spec.name;
  $("width").value = spec.width;
  if (fit) fitView();
  renderChecks();
  draw();
  scheduleFpv();
}
function fitView() {
  if (!geo) return;
  const [x0, y0, x1, y1] = geo.bounds, r = cv.getBoundingClientRect();
  const pad = 30, w = r.width - 2 * pad, h = r.height - 2 * pad;
  view.s = Math.min(w / (x1 - x0), h / (y1 - y0));
  view.ox = pad + (w - (x1 - x0) * view.s) / 2 - x0 * view.s;
  view.oy = pad + (h - (y1 - y0) * view.s) / 2 + y1 * view.s;
}
const toPx = (p) => [view.ox + p[0] * view.s, view.oy - p[1] * view.s];
const toW = (x, y) => [(x - view.ox) / view.s, (view.oy - y) / view.s];

function resize() {
  const r = cv.getBoundingClientRect(), d = window.devicePixelRatio || 1;
  cv.width = Math.round(r.width * d); cv.height = Math.round(r.height * d);
  ctx.setTransform(d, 0, 0, d, 0, 0);
  draw();
}
function path(pts, close) {
  ctx.beginPath();
  pts.forEach((p, i) => { const [x, y] = toPx(p); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
  if (close) ctx.closePath();
}
function color(rgb) { return `rgb(${rgb[0]},${rgb[1]},${rgb[2]})`; }

function draw() {
  const r = cv.getBoundingClientRect();
  ctx.clearRect(0, 0, r.width, r.height);
  if (!geo) return;
  const st = geo.spec.style || {};
  // road = the band between the two edges (even-odd fill of both loops)
  ctx.beginPath();
  geo.left.forEach((p, i) => { const [x, y] = toPx(p); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
  ctx.closePath();
  geo.right.forEach((p, i) => { const [x, y] = toPx(p); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
  ctx.closePath();
  ctx.fillStyle = color(st.road || [38, 44, 58]);
  ctx.fill("evenodd");
  ctx.lineWidth = 1.5; ctx.strokeStyle = color(st.edge_line || [235, 235, 235]);
  path(geo.left, true); ctx.stroke(); path(geo.right, true); ctx.stroke();
  ctx.setLineDash([6, 6]); ctx.strokeStyle = "rgba(255,255,255,.6)";
  path(geo.centre, true); ctx.stroke(); ctx.setLineDash([]);

  // problem spots of failing checks
  for (const c of geo.feasibility.checks) {
    if (c.ok) continue;
    for (const s of c.where || []) {
      const [x, y] = toPx(pointAt(s));
      ctx.beginPath(); ctx.arc(x, y, 14, 0, 2 * Math.PI);
      ctx.strokeStyle = c.severity === "error" ? "#d64545" : "#e0a030"; ctx.lineWidth = 3; ctx.stroke();
    }
  }
  // start line + direction arrow
  const c0 = geo.centre[0], c1 = geo.centre[Math.min(6, geo.centre.length - 1)];
  const [ax, ay] = toPx(c0), [bx, by] = toPx(c1);
  const ang = Math.atan2(by - ay, bx - ax);
  ctx.save(); ctx.translate(ax, ay); ctx.rotate(ang);
  ctx.fillStyle = "#1f9d55";
  ctx.beginPath(); ctx.moveTo(26, 0); ctx.lineTo(8, -9); ctx.lineTo(8, 9); ctx.closePath(); ctx.fill();
  ctx.fillRect(-3, -geo.spec.width * view.s / 2, 6, geo.spec.width * view.s);
  ctx.restore();
  // FPV position marker
  const [fx, fy] = toPx(pointAt(Number($("fpv-pos").value) * geo.length));
  ctx.beginPath(); ctx.arc(fx, fy, 6, 0, 2 * Math.PI); ctx.fillStyle = "#3d7eff"; ctx.fill();
  // control points
  spec.control_points.forEach((p, i) => {
    const [x, y] = toPx(p);
    ctx.beginPath(); ctx.arc(x, y, i === selected ? 7 : 5, 0, 2 * Math.PI);
    ctx.fillStyle = i === 0 ? "#1f9d55" : (i === selected ? "#3d7eff" : "#e8ebef");
    ctx.fill(); ctx.strokeStyle = "#111"; ctx.lineWidth = 1.5; ctx.stroke();
  });
}
function pointAt(s) {
  const ss = geo.s, n = ss.length;
  s = ((s % geo.length) + geo.length) % geo.length;
  let i = 0;
  while (i + 1 < n && ss[i + 1] <= s) i++;
  return geo.centre[i];
}

function renderChecks() {
  const f = geo.feasibility, ul = $("checks"), okList = $("checks-ok");
  ul.innerHTML = okList.innerHTML = "";
  for (const c of f.checks) {
    const li = document.createElement("li");
    li.className = c.ok ? "ok" : c.severity;
    li.textContent = `${c.ok ? "✔" : (c.severity === "error" ? "✖" : "!")} ${c.name}: ${c.message}`;
    if (!c.ok && c.where && c.where.length) {
      li.classList.add("clickable");
      li.title = "show on the FPV preview";
      li.onclick = () => { $("fpv-pos").value = c.where[0] / geo.length; draw(); scheduleFpv(); };
    }
    (c.ok ? okList : ul).appendChild(li);
  }
  $("passed-n").textContent = `${okList.children.length} checks passed`;
  const p = $("feas");
  p.textContent = f.ok ? (f.n_warnings ? `feasible · ${f.n_warnings} warning(s)` : "feasible") : `${f.n_errors} error(s)`;
  p.className = "pill " + (f.ok ? (f.n_warnings ? "warnp" : "ok") : "bad");
  $("geo").textContent = `length ${geo.length.toFixed(2)} m · ${spec.control_points.length} points · ${geo.ccw ? "CCW" : "CW"}`;
}

// ---------------------------------------------------------------- FPV preview
function scheduleFpv() { clearTimeout(fpvTimer); fpvTimer = setTimeout(fpv, 250); }
async function fpv() {
  if (!geo) return;
  const s = Number($("fpv-pos").value) * geo.length;
  $("fpv-s").textContent = s.toFixed(2);
  try {
    const r = await api("/api/studio/fpv", { spec: currentSpec(), s, d: 0 });
    $("fpv").src = "data:image/jpeg;base64," + r.jpg_b64;
  } catch (e) { msg(e.message, true); }
}

// ---------------------------------------------------------------- editing
function pushUndo() {
  undoStack.push(JSON.stringify(spec.control_points));
  if (undoStack.length > 100) undoStack.shift();
}
function undo() {
  if (!undoStack.length) return;
  spec.control_points = JSON.parse(undoStack.pop());
  selected = Math.min(selected, spec.control_points.length - 1);
  draw(); scheduleBuild(false);
}
function hitPoint(x, y) {
  let best = -1, bd = 12 * 12;
  spec.control_points.forEach((p, i) => {
    const [px, py] = toPx(p), d = (px - x) ** 2 + (py - y) ** 2;
    if (d < bd) { bd = d; best = i; }
  });
  return best;
}
function evPos(e) { const r = cv.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; }

cv.addEventListener("pointerdown", (e) => {
  if (!spec || e.button !== 0) return;
  const [x, y] = evPos(e), i = hitPoint(x, y);
  cv.setPointerCapture(e.pointerId);
  if (i >= 0) { pushUndo(); selected = i; drag = { kind: "point", i }; }
  else drag = { kind: "pan", x, y, ox: view.ox, oy: view.oy };
  draw();
});
cv.addEventListener("pointermove", (e) => {
  if (!drag) return;
  const [x, y] = evPos(e);
  if (drag.kind === "point") {
    spec.control_points[drag.i] = toW(x, y);
    draw(); scheduleBuild(false);
  } else {
    view.ox = drag.ox + x - drag.x; view.oy = drag.oy + y - drag.y; draw();
  }
});
cv.addEventListener("pointerup", () => { drag = null; });
cv.addEventListener("dblclick", (e) => {
  if (!spec) return;
  const [x, y] = evPos(e), w = toW(x, y), cp = spec.control_points, n = cp.length;
  // insert into the nearest control-polygon segment
  let best = 0, bd = Infinity;
  for (let i = 0; i < n; i++) {
    const a = cp[i], b = cp[(i + 1) % n], abx = b[0] - a[0], aby = b[1] - a[1];
    const t = Math.max(0, Math.min(1, ((w[0] - a[0]) * abx + (w[1] - a[1]) * aby) / (abx * abx + aby * aby || 1)));
    const d = (a[0] + t * abx - w[0]) ** 2 + (a[1] + t * aby - w[1]) ** 2;
    if (d < bd) { bd = d; best = i; }
  }
  pushUndo(); cp.splice(best + 1, 0, w); selected = best + 1;
  draw(); scheduleBuild(false);
});
cv.addEventListener("contextmenu", (e) => {
  e.preventDefault();
  if (!spec) return;
  const [x, y] = evPos(e), i = hitPoint(x, y);
  if (i < 0) return;
  if (spec.control_points.length <= 3) { msg("a track needs at least 3 points", true); return; }
  pushUndo(); spec.control_points.splice(i, 1); selected = Math.max(0, i - 1);
  draw(); scheduleBuild(false);
});
cv.addEventListener("wheel", (e) => {
  e.preventDefault();
  const [x, y] = evPos(e), f = Math.exp(-e.deltaY * 0.0015), w = toW(x, y);
  view.s *= f; view.ox = x - w[0] * view.s; view.oy = y + w[1] * view.s; draw();
}, { passive: false });
document.addEventListener("keydown", (e) => {
  if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === "z") { e.preventDefault(); undo(); }
});

$("width").addEventListener("change", () => scheduleBuild(false));
$("v-left").addEventListener("change", () => scheduleBuild(false));
$("v-right").addEventListener("change", () => scheduleBuild(false));
$("undo").onclick = undo;
$("reverse").onclick = () => {
  pushUndo();
  const cp = spec.control_points;
  spec.control_points = [cp[0], ...cp.slice(1).reverse()];
  scheduleBuild(false);
};
$("restart").onclick = () => {
  if (selected <= 0) return;
  pushUndo();
  const cp = spec.control_points;
  spec.control_points = cp.slice(selected).concat(cp.slice(0, selected));
  selected = 0; scheduleBuild(false);
};
$("difficulty").oninput = () => { $("diff-v").textContent = $("difficulty").value; };
$("fpv-pos").oninput = () => { draw(); scheduleFpv(); };

$("gen").onclick = async () => {
  msg("generating…");
  try {
    const g = await api("/api/studio/generate", {
      family: $("family").value, seed: Number($("seed").value), difficulty: Number($("difficulty").value),
      width: Number($("width").value), clockwise: $("cw").checked, random_style: $("rstyle").checked,
      vehicle: vehicle(),
    });
    undoStack.length = 0; selected = 0;
    setGeometry(g, true); msg(`generated ${g.spec.name}`);
  } catch (e) { msg(e.message, true); }
};

$("import").onclick = async () => {
  const f = $("file").files[0];
  if (!f) { msg("choose an image first", true); return; }
  msg("importing…");
  const b64 = await new Promise((res, rej) => {
    const rd = new FileReader(); rd.onload = () => res(rd.result); rd.onerror = rej; rd.readAsDataURL(f);
  });
  try {
    const g = await api("/api/studio/import", {
      image_b64: b64, road_width_m: $("imp-width").value || null, metres_per_px: $("imp-mpp").value || null,
      name: ($("name").value.trim() || "imported"),
    });
    $("imp-preview").src = "data:image/jpeg;base64," + g.import.preview_jpg_b64; $("imp-preview").hidden = false;
    undoStack.length = 0; selected = 0;
    setGeometry(g, true); msg(`imported (scale: ${g.import.scale_source})`);
  } catch (e) { msg(e.message, true); }
};

async function refreshList() {
  const list = await api("/api/studio/tracks"), ul = $("tracks");
  ul.innerHTML = "";
  for (const t of list) {
    const li = document.createElement("li");
    const name = document.createElement("span"); name.className = "grow";
    name.textContent = t.error ? `${t.name} (unreadable)` : `${t.name} · ${t.length} m`;
    const open = document.createElement("button"); open.textContent = "Open";
    open.onclick = async () => {
      try { const g = await api(`/api/studio/tracks/${encodeURIComponent(t.name)}`); undoStack.length = 0; selected = 0; setGeometry(g, true); msg(`opened ${t.name}`); }
      catch (e) { msg(e.message, true); }
    };
    const del = document.createElement("button"); del.textContent = "Delete";
    del.onclick = async () => {
      if (!confirm(`Delete track '${t.name}'? This cannot be undone.`)) return;
      try { await api(`/api/studio/tracks/${encodeURIComponent(t.name)}`, undefined, "DELETE"); refreshList(); }
      catch (e) { msg(e.message, true); }
    };
    li.append(name, open, del); ul.appendChild(li);
  }
}
$("save").onclick = async () => {
  const s = currentSpec();
  try {
    await api("/api/studio/tracks", { spec: s });
  } catch (e) {
    if (!/exists/.test(e.message)) { msg(e.message, true); return; }
    if (!confirm(`Track '${s.name}' exists. Overwrite?`)) return;
    try { await api("/api/studio/tracks", { spec: s, overwrite: true }); }
    catch (e2) { msg(e2.message, true); return; }
  }
  msg(`saved ${s.name}`); refreshList();
};
$("download").onclick = () => {
  const blob = new Blob([JSON.stringify({ schema_version: 2, ...currentSpec() }, null, 1)], { type: "application/json" });
  const a = document.createElement("a"); a.href = URL.createObjectURL(blob); a.download = `${currentSpec().name}.json`; a.click();
  URL.revokeObjectURL(a.href);
};

// ---------------------------------------------------------------- init
(async function init() {
  window.addEventListener("resize", resize);
  resize();
  const meta = await api("/api/studio/meta");
  for (const f of meta.families) { const o = document.createElement("option"); o.value = o.textContent = f; $("family").appendChild(o); }
  $("family").value = "fillet";
  $("v-left").placeholder = meta.vehicle_defaults.steer_full_left_deg;
  $("v-right").placeholder = meta.vehicle_defaults.steer_full_right_deg;
  await refreshList();
  const first = new URLSearchParams(location.search).get("track");
  try {
    const g = first ? await api(`/api/studio/tracks/${encodeURIComponent(first)}`)
                    : await api("/api/studio/generate", { family: "fillet", seed: 0, difficulty: 0.5 });
    setGeometry(g, true);
  } catch (e) { msg(e.message, true); }
})();
