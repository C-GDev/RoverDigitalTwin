"use strict";

const $ = (id) => document.getElementById(id);
const STORE = { "rover-ip": "rt_rover_ip", "level": "rt_level", "drive-command": "rt_command", "drive-amount": "rt_amount" };
const MAP_REFRESH_MS = 2000;          // at most this often, and only when the map changed
const POSE_STALE_S = 1.0;             // the drive tool's own limit
const VIEW_REFRESH_MS = 200;          // the twin captures its view at 5 Hz by default
const VIEW_STALE_S = 2.0;
const VIEWS = { camera: "/api/camera", twin: "/api/twin/view" };

let rover = null;                     // /health's rover: footprint and units
let grid = null;                      // the last /map, drawn into an offscreen canvas
let mapVersion = null, mapFetchedAt = 0, mapLoading = false;
let status = null;
let motionWasRunning = false;         // to say how a scan or drive ended
let cameraTurns = Number(localStorage.getItem("rt_camera_turns")) || 0;   // quarter turns clockwise
let cameraPan = null;                 // the rover's camera pan motor: /api/camera/pan, or null
const PAN_REFRESH_MS = 1000;
const MISSION_STORE = "rt_mission";
let missionJobs = [];                 // the jobs in the mission box, drawn on the map
let missionPlan = null;               // the last /api/mission/plan
let missionPlanMtime = null;
let missionLog = [];                  // the last mission's lines, kept after a drive or scan
let liveRoute = null;                 // the route the driver is flying now: /api/route
let liveRouteMtime = null;

/* ---------- helpers ---------- */

async function api(path, options) {
  const response = await fetch(path, options);
  let body = null;
  try { body = await response.json(); } catch (_) { /* not JSON */ }
  if (!response.ok) throw new Error(body && body.error ? body.error : `HTTP ${response.status}`);
  return body;
}

const post = (path, payload) => api(path, {
  method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(payload || {}),
});

function toast(message, kind = "info", ms = 4000) {
  const el = document.createElement("div");
  el.className = `toast ${kind}`;
  el.textContent = message;
  $("toasts").appendChild(el);
  setTimeout(() => el.remove(), ms);
}

async function withButton(button, fn) {
  button.disabled = true;
  try { await fn(); } catch (err) { toast(err.message, "err"); } finally { button.disabled = false; }
}

const fmt = (v, digits = 2) => (typeof v === "number" && isFinite(v)) ? v.toFixed(digits) : "--";

function setLog(el, lines) {
  const text = (lines || []).join("\n");
  if (el.textContent === text) return;
  const atBottom = el.scrollTop + el.clientHeight >= el.scrollHeight - 6;
  el.textContent = text;
  if (atBottom) el.scrollTop = el.scrollHeight;
}

const armed = () => $("arm-toggle").checked;
const motionBody = (extra) => ({ arm: armed(), rover_ip: $("rover-ip").value.trim(), level: Number($("level").value), ...extra });

/* ---------- map ---------- */

// Drawn as seen from above with the start heading up: twin +x is up, +y is left.
function toPixel(x, y) {
  return [grid.ny - 1 - (y - grid.oy) / grid.cell, grid.nx - 1 - (x - grid.ox) / grid.cell];
}

function buildGrid(m) {
  // Only the part that has been seen, with a margin.
  let i0 = Infinity, i1 = -1, j0 = Infinity, j1 = -1;
  m.state.forEach((row, i) => row.forEach((state, j) => {
    if (state) { i0 = Math.min(i0, i); i1 = Math.max(i1, i); j0 = Math.min(j0, j); j1 = Math.max(j1, j); }
  }));
  if (i1 < 0) return null;
  const pad = 10;
  i0 = Math.max(0, i0 - pad); j0 = Math.max(0, j0 - pad);
  i1 = Math.min(m.shape[0] - 1, i1 + pad); j1 = Math.min(m.shape[1] - 1, j1 + pad);
  const nx = i1 - i0 + 1, ny = j1 - j0 + 1;
  const canvas = document.createElement("canvas");
  canvas.width = ny; canvas.height = nx;
  const ctx = canvas.getContext("2d");
  const image = ctx.createImageData(ny, nx);
  for (let i = 0; i < nx; i++) {
    for (let j = 0; j < ny; j++) {
      const k = ((nx - 1 - i) * ny + (ny - 1 - j)) * 4;
      const state = m.state[i0 + i][j0 + j], h = m.height_m[i0 + i][j0 + j];
      let c = [22, 26, 33];                                   // not seen
      if (m.obstacle[i0 + i][j0 + j]) c = [255, 93, 93];
      else if (state === 2) c = [92, 118, 168];
      else if (state === 1) { const v = Math.max(60, Math.min(210, 150 + h * 900)); c = [v, v, v]; }
      image.data.set([c[0], c[1], c[2], 255], k);
    }
  }
  ctx.putImageData(image, 0, 0);
  return { canvas, nx, ny, cell: m.cell_m, ox: m.origin_m[0] + i0 * m.cell_m, oy: m.origin_m[1] + j0 * m.cell_m };
}

async function refreshMap(version) {
  if (mapLoading || (version === mapVersion && grid)) return;
  if (Date.now() - mapFetchedAt < MAP_REFRESH_MS) return;
  mapLoading = true;
  try {
    const m = await api("/api/map");
    mapFetchedAt = Date.now();
    grid = m.shape[0] > 0 ? buildGrid(m) : null;          // null once the map is cleared
    mapVersion = version;
  } catch (_) { /* the twin is down or busy; the next poll tries again */ }
  finally { mapLoading = false; }
}

function drawMap(live) {
  const canvas = $("map");
  $("map-empty").style.display = grid ? "none" : "flex";
  if (!grid) return;
  const scale = Math.min(canvas.parentElement.clientWidth / grid.ny, 0.7 * window.innerHeight / grid.nx);
  canvas.width = Math.round(grid.ny * scale);
  canvas.height = Math.round(grid.nx * scale);
  const ctx = canvas.getContext("2d");
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(grid.canvas, 0, 0, canvas.width, canvas.height);
  const at = (x, y) => toPixel(x, y).map((p) => p * scale);
  const [sx, sy] = at(0, 0);                                  // where the map was anchored
  ctx.strokeStyle = "#f2b84b"; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.moveTo(sx - 6, sy); ctx.lineTo(sx + 6, sy); ctx.moveTo(sx, sy - 6); ctx.lineTo(sx, sy + 6); ctx.stroke();
  drawMission(ctx, at);
  if (!live || !rover) return;
  const [hl, hw] = rover.footprint_half_m;
  const yaw = live.yaw_deg * Math.PI / 180, c = Math.cos(yaw), s = Math.sin(yaw);
  const corner = (u, v) => at(live.x + c * u - s * v, live.y + s * u + c * v);
  ctx.strokeStyle = ctx.fillStyle = "#46d17a"; ctx.lineWidth = 2;
  ctx.beginPath();
  [[hl, hw], [hl, -hw], [-hl, -hw], [-hl, hw]].forEach(([u, v], n) => { const p = corner(u, v); n ? ctx.lineTo(...p) : ctx.moveTo(...p); });
  ctx.closePath(); ctx.stroke();
  const [cx, cy] = at(live.x, live.y), [fx, fy] = corner(hl + 0.15, 0);
  ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(fx, fy); ctx.stroke();
}

// The planned route's legs, dashed, and every job in the mission box, labelled.
function drawMission(ctx, at) {
  ctx.save();
  ctx.strokeStyle = "#f2b84b"; ctx.lineWidth = 2; ctx.setLineDash([6, 4]);
  for (const leg of (missionPlan && missionPlan.legs) || []) {
    const points = (leg.waypoints || []).map((p) => at(p.x, p.y));
    if (points.length < 2) continue;
    ctx.beginPath(); points.forEach((p, n) => n ? ctx.lineTo(...p) : ctx.moveTo(...p)); ctx.stroke();
  }
  ctx.setLineDash([]);
  if (liveRoute && (liveRoute.waypoints || []).length > 1) {   // what the driver is flying now, solid
    ctx.globalAlpha = liveRoute.active ? 1.0 : 0.45;
    ctx.strokeStyle = "#4dd8ff"; ctx.lineWidth = 3;
    const points = liveRoute.waypoints.map((p) => at(p.x, p.y));
    ctx.beginPath(); points.forEach((p, n) => n ? ctx.lineTo(...p) : ctx.moveTo(...p)); ctx.stroke();
    const [gx, gy] = at(liveRoute.goal[0], liveRoute.goal[1]);
    ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(gx, gy, 9, 0, 2 * Math.PI); ctx.stroke();
    ctx.globalAlpha = 1.0;
  }
  const done = new Set(((missionPlan && missionPlan.order) || []).map(String));
  ctx.font = "600 12px -apple-system, Segoe UI, sans-serif"; ctx.textBaseline = "middle";
  for (const job of missionJobs) {
    const [px, py] = at(job.x, job.y);
    ctx.fillStyle = !missionPlan || done.has(String(job.id)) ? "#f2b84b" : "#8b93a1";
    ctx.beginPath(); ctx.arc(px, py, 5, 0, 2 * Math.PI); ctx.fill();
    ctx.lineWidth = 3; ctx.strokeStyle = "#05070a"; ctx.strokeText(String(job.id), px + 8, py);
    ctx.fillText(String(job.id), px + 8, py);
  }
  ctx.restore();
}

/* ---------- live views ---------- */

function drawView(name, bitmap) {
  const canvas = $(`${name}-view`);
  const turns = name === "camera" ? cameraTurns : 0;
  const sideways = turns % 2 === 1;
  canvas.width = sideways ? bitmap.height : bitmap.width;
  canvas.height = sideways ? bitmap.width : bitmap.height;
  const ctx = canvas.getContext("2d");
  ctx.translate(canvas.width / 2, canvas.height / 2);
  ctx.rotate(turns * Math.PI / 2);
  ctx.drawImage(bitmap, -bitmap.width / 2, -bitmap.height / 2);
}

function showViewAge(name, age) {
  const el = $(`${name}-age`);
  el.textContent = age === null ? "" : `${fmt(age, 1)} s old`;
  el.classList.toggle("stale", age !== null && age > VIEW_STALE_S);
}

// One request at a time per view, while mapper and twin run and the page is visible.
async function refreshView(name) {
  const started = Date.now();
  let shown = false;
  try {
    if (document.hidden) return;
    if (status && (status.twin_job.running || status.observation)) {
      const response = await fetch(VIEWS[name], { cache: "no-store" });
      if (response.ok) {
        const age = Number(response.headers.get("X-Age-S"));
        const bitmap = await createImageBitmap(await response.blob());
        drawView(name, bitmap);
        bitmap.close();
        showViewAge(name, isFinite(age) ? age : null);
        shown = true;
      }
    }
    if (!shown) showViewAge(name, null);
    $(`${name}-empty`).style.display = shown ? "none" : "flex";
  } catch (_) { /* the mapper or twin is starting or gone; the next try shows it */ }
  finally {
    setTimeout(() => refreshView(name), Math.max(0, VIEW_REFRESH_MS - (Date.now() - started)));
  }
}

/* ---------- mission ---------- */

// The mission in the box, or null with the box marked when it is not one.
function readMission() {
  const box = $("mission-json");
  let mission = null;
  try {
    const parsed = JSON.parse(box.value);
    if (parsed && Array.isArray(parsed.jobs)) mission = parsed;
  } catch (_) { /* typed half-way */ }
  box.classList.toggle("invalid", box.value.trim() !== "" && !mission);
  missionJobs = mission ? mission.jobs.filter((j) => j && isFinite(j.x) && isFinite(j.y)) : [];
  return mission;
}

const escapeHtml = (text) => String(text).replace(/[&<>"']/g, (c) => `&#${c.charCodeAt(0)};`);

function renderPlan(plan) {
  const el = $("mission-plan");
  if (!plan) { el.innerHTML = `<p class="hint">No mission planned yet.</p>`; return; }
  if (!plan.approved) {
    el.innerHTML = `<div class="plan-head refused">Refused: ${escapeHtml(plan.reason || plan.failure_type || "")}</div>`;
    return;
  }
  const legs = (plan.legs || []).map((leg) => `<tr><td>${escapeHtml(leg.from)} &rarr; ${escapeHtml(leg.to)}</td>` +
    `<td>${fmt(leg.length_m)} m</td><td>~${fmt(leg.time_min, 1)} min</td><td>${(leg.plans || []).length}</td></tr>`).join("");
  const left = (plan.jobs || []).filter((j) => j.status !== "delivered").map((j) =>
    `${escapeHtml(j.id)} (${escapeHtml(j.unreachable || (j.reasons || []).join(", ") || j.status)})`);
  el.innerHTML = `<div class="plan-head">${escapeHtml(plan.reason)}</div>` +
    `<div class="stops">${(plan.route || []).map(escapeHtml).join(" &rarr; ")}</div>` +
    `<table><thead><tr><th>Leg</th><th>Length</th><th>Time</th><th>Plans</th></tr></thead><tbody>${legs}</tbody></table>` +
    (left.length ? `<div class="left-out">Not done: ${left.join("; ")}</div>` : "");
}

async function refreshRoute(mtime) {
  if (mtime === liveRouteMtime) return;
  liveRouteMtime = mtime;
  try { liveRoute = mtime === null ? null : await api("/api/route"); }
  catch (_) { liveRoute = null; }
  const el = $("mission-now");
  if (!liveRoute) { el.hidden = true; return; }
  el.hidden = false;
  el.classList.toggle("done", !liveRoute.active);
  const to = liveRoute.goal.map((v) => fmt(v)).join(", ");
  el.textContent = `${liveRoute.active ? "Driving" : "Last drive"} to (${to}), route ${liveRoute.routes || 0}: ${liveRoute.status || ""}`;
  if (status) drawMap(status.observation && status.observation.live_pose);
}

async function refreshPlan(mtime) {
  if (mtime === missionPlanMtime) return;
  missionPlanMtime = mtime;
  try { missionPlan = mtime === null ? null : await api("/api/mission/plan"); }
  catch (_) { missionPlan = null; }
  renderPlan(missionPlan);
}

// The answers a question takes, from how the mission tool words it.
function answersFor(prompt) {
  if (/\[y\/N\]/.test(prompt)) return [["Yes", "y", "primary"], ["No", "n", ""]];
  if (/type skip/.test(prompt)) return [["Done", "", "primary"], ["Skip job", "skip", ""]];
  return [["Done", "", "primary"]];
}

let shownPrompt = null;
function renderPrompt(prompt) {
  if (prompt === shownPrompt) return;
  shownPrompt = prompt;
  $("mission-prompt").hidden = !prompt;
  if (!prompt) return;
  $("mission-prompt-text").textContent = prompt;
  const row = $("mission-prompt-buttons");
  row.innerHTML = "";
  for (const [label, answer, cls] of answersFor(prompt)) {
    const button = document.createElement("button");
    button.textContent = label;
    if (cls) button.className = cls;
    button.addEventListener("click", () => withButton(button, async () => {
      await post("/api/mission/answer", { answer });
      renderPrompt(null);
    }));
    row.appendChild(button);
  }
}

/* ---------- status ---------- */

const pill = (label, cls = "") => `<span class="pill ${cls}"><span class="dot"></span>${label}</span>`;
const stat = (k, v) => `<div class="stat"><div class="k">${k}</div><div class="v">${v}</div></div>`;

function render(s) {
  const obs = s.observation, live = obs && obs.live_pose;
  const fresh = live && live.age_s <= POSE_STALE_S;
  $("header-status").innerHTML = [
    s.twin_job.running ? pill("twin running", "ok") : pill(obs ? "twin up" : "twin stopped", obs ? "ok" : ""),
    obs ? (obs.mapper_connected ? pill("mapper connected", "ok") : pill("no mapper", "warn")) : "",
    obs ? (fresh ? pill("live pose", "ok") : pill(live ? "pose stale" : "no pose yet", "warn")) : "",
    s.motion_job.running ? pill(armed() ? "rover moving" : "rehearsing", "ok") : "",
    s.motion_job.prompt ? pill("mission is asking you", "warn") : "",
    armed() ? pill("ARMED", "danger") : "",
  ].join("");
  $("stats-row").innerHTML = [
    stat("x (m)", live ? fmt(live.x) : "--"),
    stat("y (m)", live ? fmt(live.y) : "--"),
    stat("yaw (deg)", live ? fmt(live.yaw_deg, 1) : "--"),
    stat("pose age (s)", live ? fmt(live.age_s, 1) : "--"),
    stat("map rev", live ? live.rev : "--"),
    stat("tiles", obs ? obs.terrain_tiles : "--"),
    stat("camera pan (deg)", cameraPan ? fmt(cameraPan.angle_deg, 1) + (cameraPan.moving ? " &#8635;" : "") : "--"),
  ].join("");
  $("twin-start").disabled = s.twin_job.running;
  $("twin-stop").disabled = !s.twin_job.running;
  $("scan-start").disabled = $("drive-start").disabled = $("mission-start").disabled = s.motion_job.running || !obs;
  $("mission-start").textContent = armed() ? "Plan & fly mission" : "Plan mission";
  $("camera-forward").disabled = s.motion_job.running || !armed() || !cameraPan;
  $("map-clear").disabled = $("tracking-reset").disabled = s.motion_job.running || !(obs && obs.mapper_connected);
  setLog($("twin-log"), s.twin_job.log);
  setLog($("motion-log"), s.motion_job.log);
  if (s.motion_job.kind === "mission") missionLog = s.motion_job.log;
  setLog($("mission-log"), missionLog);
  renderPrompt(s.motion_job.kind === "mission" ? s.motion_job.prompt : null);
  refreshPlan(s.mission_plan_mtime);
  refreshRoute(s.route_mtime === undefined ? null : s.route_mtime);
  if (motionWasRunning && !s.motion_job.running) {
    const last = s.motion_job.log[s.motion_job.log.length - 1] || "finished";
    const failed = s.motion_job.returncode !== 0 || /stopped:|refused/.test(last);
    toast(last, failed ? "err" : "ok", failed ? 10000 : 4000);
  }
  motionWasRunning = s.motion_job.running;
  if (obs) refreshMap(live ? live.rev : obs.terrain_tiles);
  drawMap(live);
}

async function poll() {
  try {
    status = await api("/api/status");
    if (status.observation && !rover) rover = (await api("/api/health")).rover;
    if (!$("rover-ip").value && status.rover_ip) $("rover-ip").value = status.rover_ip;
    render(status);
  } catch (err) {
    $("header-status").innerHTML = pill(`dashboard unreachable: ${err.message}`, "warn");
  } finally {
    setTimeout(poll, 500);
  }
}

// The camera's pan angle, straight from the rover, while a rover IP is set.
async function pollPan() {
  const ip = $("rover-ip").value.trim();
  try {
    cameraPan = (ip && !document.hidden)
      ? await api(`/api/camera/pan?rover_ip=${encodeURIComponent(ip)}`) : null;
  } catch (_) { cameraPan = null; }     // no camera firmware, or the rover is off
  finally { setTimeout(pollPan, PAN_REFRESH_MS); }
}

/* ---------- actions ---------- */

function wire() {
  $("twin-start").addEventListener("click", (e) => withButton(e.target, async () => {
    await post("/api/twin/start"); toast("Starting mapper and twin", "ok");
  }));
  $("twin-stop").addEventListener("click", (e) => withButton(e.target, async () => {
    await post("/api/twin/stop"); toast("Stopping mapper and twin", "ok");
  }));
  $("scan-start").addEventListener("click", (e) => withButton(e.target, async () => {
    await post("/api/motion/start", motionBody({ kind: "scan" }));
    toast(armed() ? "360 scan: phone scanning, the camera turns once the map anchors"
                  : "360 scan: phone scanning; disarmed, the camera does not turn", "ok");
  }));
  $("drive-start").addEventListener("click", (e) => withButton(e.target, async () => {
    await post("/api/motion/start", motionBody({ kind: "drive", command: $("drive-command").value,
                                                 amount: Number($("drive-amount").value) }));
    toast(armed() ? "Driving: rehearsed first, stopped on the live pose" : "Rehearsing only", "ok");
  }));
  $("camera-forward").addEventListener("click", (e) => withButton(e.target, async () => {
    await post("/api/camera/forward", motionBody({})); toast("Camera turning back to forward", "ok");
  }));
  $("map-clear").addEventListener("click", (e) => withButton(e.target, async () => {
    await post("/api/map/clear"); grid = null; mapVersion = null;
    toast("Map cleared: it grows again as the phone looks around", "ok");
  }));
  $("tracking-reset").addEventListener("click", (e) => withButton(e.target, async () => {
    if (!confirm("Restart the phone's tracking? The map is cleared, and the rover becomes the start pose once it holds still.")) return;
    await post("/api/tracking/reset"); grid = null; mapVersion = null;
    toast("Tracking reset sent: hold the rover still until the live pose comes back", "ok", 8000);
  }));
  for (const id of ["motion-stop", "mission-stop"]) {
    $(id).addEventListener("click", (e) => withButton(e.target, async () => {
      await post("/api/motion/stop", { rover_ip: $("rover-ip").value.trim() }); toast("STOP sent", "ok");
    }));
  }
  $("mission-start").addEventListener("click", (e) => withButton(e.target, async () => {
    const mission = readMission();
    if (!mission) throw new Error("the mission box is not a mission: JSON with a \"jobs\" list");
    await post("/api/mission/start", motionBody({ mission }));
    toast(armed() ? "Mission: planning from the live pose; it asks before the rover moves"
                  : "Mission: planning and rehearsing only", "ok");
  }));
  $("mission-example").addEventListener("click", (e) => withButton(e.target, async () => {
    const box = $("mission-json");
    if (box.value.trim() && !confirm("Replace the mission in the box with the lab example?")) return;
    box.value = JSON.stringify(await api("/api/mission/example"), null, 1);
    localStorage.setItem(MISSION_STORE, box.value);
    readMission();
  }));
  $("mission-json").addEventListener("input", () => {
    try { localStorage.setItem(MISSION_STORE, $("mission-json").value); } catch (_) { /* full or blocked */ }
    readMission();
    if (status) drawMap(status.observation && status.observation.live_pose);
  });
  try { $("mission-json").value = localStorage.getItem(MISSION_STORE) || ""; } catch (_) { /* blocked */ }
  if (!$("mission-json").value.trim()) {             // first visit: start from the lab example
    api("/api/mission/example").then((m) => { $("mission-json").value = JSON.stringify(m, null, 1); readMission(); })
      .catch(() => { /* no example */ });
  }
  readMission();
  $("arm-toggle").addEventListener("change", () => {
    document.body.classList.toggle("armed", armed());
    $("arm-label").textContent = armed()
      ? "ARMED: scan and drive move the real rover"
      : "Rehearsal mode: nothing is sent to the rover";
    if (status) render(status);
  });
  for (const [id, key] of Object.entries(STORE)) {      // not the arm switch: every page load starts disarmed
    const saved = localStorage.getItem(key);
    if (saved !== null) $(id).value = saved;
    $(id).addEventListener("change", () => localStorage.setItem(key, $(id).value));
  }
  $("camera-rotate").addEventListener("click", () => {
    cameraTurns = (cameraTurns + 1) % 4;
    localStorage.setItem("rt_camera_turns", String(cameraTurns));
  });
  window.addEventListener("resize", () => status && drawMap(status.observation && status.observation.live_pose));
}

wire();
poll();
pollPan();
Object.keys(VIEWS).forEach(refreshView);
