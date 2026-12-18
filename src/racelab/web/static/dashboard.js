// racelab Dashboard: races, benchmarks, models, system (read-only views).
const $ = (id) => document.getElementById(id);
const esc = (s) => String(s ?? "").replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
const get = async (u) => { const r = await fetch(u); if (!r.ok) throw new Error(`${u}: ${r.status}`); return r.json(); };
const loaded = {};

function showTab(name) {
  for (const s of document.querySelectorAll(".tab")) s.hidden = s.id !== name;
  for (const b of document.querySelectorAll(".tabs button")) b.classList.toggle("active", b.dataset.tab === name);
  if (!loaded[name]) { loaded[name] = true; ({ races, bench, models, system })[name](); }
}
for (const b of document.querySelectorAll(".tabs button")) b.onclick = () => { location.hash = b.dataset.tab; showTab(b.dataset.tab); };

// ---------------------------------------------------------------- races
async function races() {
  const list = await get("/api/races");
  $("race-empty").hidden = list.length > 0;
  $("race-rows").innerHTML = list.map((r) => {
    const res = r.result || {};
    const best = res.lap_times && res.lap_times.length ? Math.min(...res.lap_times).toFixed(2) + " s" : "–";
    return `<tr class="clickable" data-id="${esc(r.id)}"><td>${esc(r.id)}</td><td>${esc(r.plant)}</td><td>${esc(r.controller)}</td>
      <td>${esc(r.perception)}</td><td>${esc(res.laps ?? "–")}</td><td>${best}</td><td>${esc(res.end_state ?? "…")}</td>
      <td>${esc(r.frames)}${r.dropped_frames ? ` <span class="tag warn">${r.dropped_frames} dropped</span>` : ""}</td></tr>`;
  }).join("");
  for (const tr of document.querySelectorAll("#race-rows tr")) tr.onclick = () => raceDetail(tr.dataset.id);
  const m = location.hash.match(/race=([\w-]+)/);
  if (m) raceDetail(m[1]);
}

async function raceDetail(id) {
  const d = await get(`/api/races/${encodeURIComponent(id)}`);
  const m = d.meta, res = m.result || {};
  $("race-detail").hidden = false;
  $("rd-title").textContent = id;
  $("rd-meta").innerHTML = `${esc(m.plant)} · ${esc(m.controller)} · perception ${esc(m.perception)} · git ${esc(m.git)} ·
    ${esc(m.start_wall)} → ${esc(m.end_wall ?? "…")} · laps ${esc(res.laps ?? "–")} ${res.lap_times && res.lap_times.length ? "(" + res.lap_times.join(", ") + " s)" : ""}
    · end ${esc(res.end_state ?? "…")} ${res.fault_reason ? "(" + esc(res.fault_reason) + ")" : ""}`;
  $("rd-files").innerHTML = d.files.map((f) => `<a href="/api/races/${encodeURIComponent(id)}/files/${f}" download>${f}</a>`).join(" · ");
  const v = $("rd-video");
  if (d.files.includes("overlay.mp4")) { v.hidden = false; v.src = `/api/races/${encodeURIComponent(id)}/files/overlay.mp4`; }
  else v.hidden = true;
  drawSeries($("rd-chart"), d.series);
  $("race-detail").scrollIntoView({ behavior: "smooth", block: "nearest" });
}

function drawSeries(c, s) {
  const w = (c.width = c.clientWidth * devicePixelRatio), h = (c.height = 160 * devicePixelRatio);
  const g = c.getContext("2d");
  g.clearRect(0, 0, w, h);
  const t = s.time || [];
  if (t.length < 2) return;
  const t0 = t[0], t1 = t[t.length - 1] || 1;
  const X = (x) => ((x - t0) / Math.max(1e-6, t1 - t0)) * w;
  const lines = [["wheel", "#3d7eff", (v) => h / 2 - (v / 100) * h * 0.45], ["speed", "#1f9d55", (v) => h - (v / 100) * h * 0.9 - 2],
                 ["confidence", "#e0a030", (v) => h - v * h * 0.9 - 2]];
  for (const [k, col, Y] of lines) {
    g.strokeStyle = col; g.lineWidth = 1.3 * devicePixelRatio; g.beginPath();
    let started = false;
    s[k].forEach((v, i) => { if (v === null) return; const x = X(t[i]), y = Y(v); started ? g.lineTo(x, y) : g.moveTo(x, y); started = true; });
    g.stroke();
  }
  g.font = `${11 * devicePixelRatio}px system-ui`;
  lines.forEach(([k, col], i) => { g.fillStyle = col; g.fillText(k, 6 + i * 80 * devicePixelRatio, 14 * devicePixelRatio); });
  g.fillStyle = "#8a94a3"; g.fillText(`${(t1 - t0).toFixed(1)} s`, w - 50 * devicePixelRatio, h - 6);
}

// ---------------------------------------------------------------- benchmarks
async function bench() {
  const list = await get("/api/benchmarks");
  $("bench-cards").innerHTML = list.map((b) => {
    const cols = b.table.length ? Object.keys(b.table[0]) : [];
    return `<div class="card" data-testid="bench-card"><h3>${esc(b.date || b.id)} <span class="tag">${esc(b.track || "")}</span></h3>
      <p class="small muted">${esc(b.suite || "")}</p>
      <table><thead><tr>${cols.map((c) => `<th>${esc(c)}</th>`).join("")}</tr></thead><tbody>
      ${b.table.map((r) => `<tr class="${r.controller === b.best ? "best" : ""}">${cols.map((c) => `<td>${esc(r[c])}</td>`).join("")}</tr>`).join("")}
      </tbody></table></div>`;
  }).join("") || "<p class='muted'>No benchmark runs yet (scripts/benchmark.py).</p>";
}

// ---------------------------------------------------------------- models
async function models() {
  const list = await get("/api/models");
  $("model-cards").innerHTML = list.map((m) => {
    let metric = "";
    if (m.kind === "road_unet") metric = `synthetic val IoU <b>${m.metric.val_iou_sim?.toFixed(3) ?? "–"}</b> · ${(m.metric.params / 1e6).toFixed(2)} M params`;
    else if (m.metric.student) metric = `PathEnv: student ${m.metric.student.speed_mps.toFixed(3)} m/s, ${(100 * m.metric.student.offroad_rate).toFixed(0)} % off-road
      vs expert (${esc(m.metric.expert_name)}) ${m.metric.expert.speed_mps.toFixed(3)} m/s`;
    return `<div class="card" data-testid="model-card"><h3>${esc(m.file)} <span class="tag">${esc(m.kind)}</span></h3>
      <p class="small">${metric}</p><p class="small muted">${esc(m.status)}</p>
      <p class="small muted">trained ${esc(m.date)} · ${m.wall_s ? Math.round(m.wall_s / 60) + " min" : ""} · git ${esc(m.git ?? "–")}</p></div>`;
  }).join("") || "<p class='muted'>No trained models on this laptop.</p>";
}

// ---------------------------------------------------------------- system
async function system() {
  const s = await get("/api/system");
  const rows = (obj) => Object.entries(obj).map(([k, v]) => `<tr><th>${esc(k)}</th><td>${esc(typeof v === "object" ? JSON.stringify(v) : v)}</td></tr>`).join("");
  $("sys-env").innerHTML = rows({ python: s.python, platform: s.platform, torch: s.torch ?? "not installed", cuda: s.cuda, gpu: s.gpu ?? "–" });
  const prof = {};
  for (const [name, p] of Object.entries(s.profiles)) for (const [k, v] of Object.entries(p || {})) prof[`${name}.${k}`] = v;
  $("sys-prof").innerHTML = rows(prof);
  $("sys-cfg").innerHTML = rows({ controllers: s.controllers.join(", "), tracks: s.tracks.join(", ") });
}

const start = (location.hash.replace("#", "").split("=")[0]) || "races";
showTab(["races", "bench", "models", "system"].includes(start) ? start : "races");
window.addEventListener("hashchange", () => {
  const t = location.hash.replace("#", "").split("=")[0];
  if (["races", "bench", "models", "system"].includes(t)) showTab(t);
});
