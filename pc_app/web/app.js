"use strict";
const $ = (id) => document.getElementById(id);

const MIN = -1000, SPAN = 5000, CELL = 700, ROWS = 5;
let S = null;
let W = 760, H = 760;
let ogmImg = null, lastPng = "";
let lastFrames = 0, lastFrameT = 0, rate = 0;
let speeds = [];

const canvas = $("map");
const ctx = canvas.getContext("2d");
const curve = $("curve");
const cctx = curve.getContext("2d");

function X(x) { return (x - MIN) / SPAN * W; }
function Y(y) { return H - (y - MIN) / SPAN * H; }

function resize() {
  const r = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  W = Math.max(200, Math.round(r.width));
  H = W;
  canvas.width = Math.round(W * dpr);
  canvas.height = Math.round(H * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

  const cr = curve.getBoundingClientRect();
  const cw = Math.max(120, Math.round(cr.width));
  curve.width = Math.round(cw * dpr);
  curve.height = Math.round(96 * dpr);
  cctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  curve._w = cw;
  draw();
  drawCurve();
}

function layer(id) { return $(id).checked; }

function draw() {
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = "#fbfcff";
  ctx.fillRect(0, 0, W, H);

  // ---- OGM image (top row = north, the server flips it) -----------------
  if (layer("ly-ogm") && ogmImg) {
    ctx.drawImage(ogmImg, 0, 0, W, H);
  }

  // ---- grid, 700 mm cell boundaries -------------------------------------
  ctx.lineWidth = 1;
  ctx.strokeStyle = "#e6eaf2";
  for (let i = 0; i <= 5; i++) {
    const v = -350 + i * CELL;
    ctx.beginPath(); ctx.moveTo(X(v), 0); ctx.lineTo(X(v), H); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(0, Y(v)); ctx.lineTo(W, Y(v)); ctx.stroke();
  }
  // field boundary
  ctx.strokeStyle = "#cbd5e1";
  ctx.strokeRect(X(-350), Y(3150), 5 * CELL / SPAN * W, 5 * CELL / SPAN * H);

  // ---- cell numbers ------------------------------------------------------
  ctx.fillStyle = "#94a3b8";
  ctx.font = "600 11px 'Segoe UI', sans-serif";
  ctx.textAlign = "center"; ctx.textBaseline = "middle";
  for (let i = 0; i < 5; i++) {
    ctx.fillText(String(i + 1), X(i * CELL), Y(-470));
    ctx.fillText(String(5 - i), X(-480), Y(i * CELL));
  }

  // ---- start / goal ------------------------------------------------------
  if (S) {
    const gx = (S.goal.col - 1) * CELL, gy = (5 - S.goal.row) * CELL;
    ctx.beginPath(); ctx.arc(X(gx), Y(gy), 8, 0, Math.PI * 2);
    ctx.strokeStyle = "#dc2626"; ctx.lineWidth = 2.5; ctx.stroke();
    ctx.beginPath(); ctx.arc(X(gx), Y(gy), 2.5, 0, Math.PI * 2);
    ctx.fillStyle = "#dc2626"; ctx.fill();

    ctx.beginPath(); ctx.arc(X(0), Y(0), 5, 0, Math.PI * 2);
    ctx.strokeStyle = "#16a34a"; ctx.lineWidth = 2.5; ctx.stroke();
  }

  if (!S) { return; }

  // ---- planned leg (MCU) -------------------------------------------------
  if (layer("ly-plan") && S.plan && S.plan.length >= 1) {
    ctx.save();
    ctx.setLineDash([6, 5]);
    ctx.strokeStyle = "#2563eb"; ctx.lineWidth = 2;
    ctx.beginPath();
    S.plan.forEach((p, i) => { i ? ctx.lineTo(X(p[0]), Y(p[1])) : ctx.moveTo(X(p[0]), Y(p[1])); });
    ctx.stroke();
    ctx.restore();
    ctx.fillStyle = "#2563eb";
    S.plan.forEach((p) => ctx.fillRect(X(p[0]) - 2, Y(p[1]) - 2, 4, 4));
    const e = S.plan[S.plan.length - 1];
    ctx.fillStyle = "#1d4ed8"; ctx.font = "700 11px 'Segoe UI'";
    ctx.fillText("P", X(e[0]) + 9, Y(e[1]) - 9);
  }

  // ---- travelled trail ---------------------------------------------------
  if (layer("ly-trail") && S.trail && S.trail.length >= 2) {
    ctx.strokeStyle = "#0ea5e9"; ctx.lineWidth = 2.5; ctx.lineJoin = "round";
    ctx.beginPath();
    S.trail.forEach((p, i) => { i ? ctx.lineTo(X(p[0]), Y(p[1])) : ctx.moveTo(X(p[0]), Y(p[1])); });
    ctx.stroke();
  }

  // ---- scan points -------------------------------------------------------
  if (layer("ly-scan") && S.scan) {
    const h = S.pose.h * Math.PI / 180;
    ctx.fillStyle = "#f97316";
    for (let b = 0; b < S.scan.length; b++) {
      const d = S.scan[b];
      if (d <= 150 || d >= 4000) continue;
      const a = h - b * Math.PI / 180;
      ctx.fillRect(X(S.pose.x + d * Math.cos(a)) - 1, Y(S.pose.y + d * Math.sin(a)) - 1, 2, 2);
    }
  }

  // ---- robot -------------------------------------------------------------
  if (layer("ly-robot")) {
    ctx.save();
    ctx.translate(X(S.pose.x), Y(S.pose.y));
    ctx.rotate(-S.pose.h * Math.PI / 180);
    ctx.shadowColor = "rgba(220,38,38,.35)"; ctx.shadowBlur = 8;
    ctx.beginPath();
    ctx.moveTo(12, 0); ctx.lineTo(-8, -7.5); ctx.lineTo(-8, 7.5); ctx.closePath();
    ctx.fillStyle = "#dc2626"; ctx.fill();
    ctx.shadowBlur = 0;
    ctx.beginPath(); ctx.arc(0, 0, 2, 0, Math.PI * 2); ctx.fillStyle = "#fff"; ctx.fill();
    ctx.restore();
  }
}

function drawCurve() {
  const w = curve._w || 360, h = 96;
  cctx.clearRect(0, 0, w, h);
  cctx.fillStyle = "#fbfcff"; cctx.fillRect(0, 0, w, h);
  cctx.strokeStyle = "#eef2f8"; cctx.lineWidth = 1;
  for (let i = 1; i < 4; i++) {
    cctx.beginPath(); cctx.moveTo(0, h * i / 4); cctx.lineTo(w, h * i / 4); cctx.stroke();
  }
  if (speeds.length >= 2) {
    cctx.beginPath();
    const n = speeds.length;
    speeds.forEach((v, i) => {
      const x = i * (w - 1) / Math.max(1, n - 1);
      const y = h - 4 - Math.min(v, 250) / 250 * (h - 12);
      i ? cctx.lineTo(x, y) : cctx.moveTo(x, y);
    });
    cctx.strokeStyle = "#f97316"; cctx.lineWidth = 2; cctx.lineJoin = "round";
    cctx.stroke();
  }
  cctx.fillStyle = "#94a3b8"; cctx.font = "10px 'Segoe UI'";
  cctx.textAlign = "left"; cctx.textBaseline = "top";
  cctx.fillText("0", 2, 2);
  cctx.fillText("250", 2, 2 + (96 - 12) / 2);
}

function fmtTimer(ms) {
  const t = Math.max(0, ms) / 1000;
  const m = Math.floor(t / 60);
  const s = t - m * 60;
  return String(m).padStart(2, "0") + ":" + s.toFixed(1).padStart(4, "0");
}

function cellOf(x, y) {
  const c = Math.min(5, Math.max(1, Math.round(x / CELL) + 1));
  const r = Math.min(5, Math.max(1, 5 - Math.round(y / CELL)));
  return `(${c},${r})`;
}

function updateDom() {
  if (!S) return;
  const p = S.pose;
  $("mode").innerHTML = `<span class="dot"></span>${S.sim ? "仿真" : "实车"}`;
  $("mode").className = "pill " + (S.sim ? "warn" : "blue");
  $("conn").innerHTML = `<span class="dot"></span>${S.sim ? "无车 · 仿真帧" : "COM10 · " + S.link.frames + " 帧"}`;
  $("conn").className = "pill " + (S.link.frames > 0 ? "ok" : "bad");
  $("rate").textContent = rate ? `${rate.toFixed(0)} 帧/秒` : "— 帧/秒";

  $("px").textContent = p.x.toFixed(0) + " mm";
  $("py").textContent = p.y.toFixed(0) + " mm";
  $("ph").textContent = p.h.toFixed(1) + "°";
  $("pcell").textContent = cellOf(p.x, p.y);

  $("timer").textContent = fmtTimer(S.run_ms);
  const rp = $("runpill");
  if (S.run_state === "running") { rp.textContent = "运行中"; rp.className = "pill ok"; }
  else if (S.run_state === "done") { rp.textContent = "已停稳"; rp.className = "pill blue"; }
  else { rp.textContent = "待命"; rp.className = "pill"; }

  const hasAlign = S.link.frames > 0;
  const hasPlan = S.plan && S.plan.length > 0;
  const run = S.run_state;
  $("steps").querySelectorAll(".step").forEach((el) => {
    const k = el.dataset.s;
    el.classList.toggle("done",
      (k === "align" && hasAlign) || (k === "plan" && hasPlan) || (k === "stop" && run === "done"));
    el.classList.toggle("active",
      (k === "drive" && run === "running") || (k === "plan" && run === "idle" && hasAlign && !hasPlan));
  });
  $("goalcell").textContent = `${S.goal.col},${S.goal.row}`;
  $("legs").textContent = S.maze.legs;
  $("edges").textContent = S.maze.edges;
  $("planner").textContent = (S.maze.state || "").includes("*") ? "A* (探测)" : "flood_nav";

  $("loc-pose").textContent = `${p.x.toFixed(0)}, ${p.y.toFixed(0)} mm`;
  $("loc-h").textContent = `${p.h.toFixed(1)}° / ${p.imu.toFixed(1)}°`;
  $("loc-v").textContent = `${p.speed.toFixed(0)} mm/s`;
  $("loc-scan").textContent = `${S.link.data} 帧 · ${S.link.crc} CRC 错`;

  const m = S.mcu || {};
  $("mcu").textContent = [m["T10"], m["T50"], m["STK"], m["SAFE"]].filter(Boolean).join("\n") || "等待 COM8 1 Hz 块…";
  $("link").textContent =
    `MCU 帧 ${S.link.frames}\n数据帧 ${S.link.data}\n${S.link.bps} B/s · 丢 ${S.link.drops}\nCRC ${S.link.crc}\nOGM 已知 ${S.ogm.known}/10000 · 占据 ${S.ogm.occ}`;

  const ev = S.events || [];
  $("events").innerHTML = ev.length
    ? ev.slice(-5).reverse().map((e) => `<li title="${e}">${e}</li>`).join("")
    : "<li>—</li>";

  $("bench").checked = !!S.bench;
  document.querySelectorAll(".ctrl-grid .btn").forEach((b) => { b.disabled = !S.bench; });
  $("bypass").hidden = !S.bypass;
  $("btn-bypass").textContent = S.bypass ? "关闭碰撞旁路 (U)" : "碰撞旁路 U（UNSAFE）";
  $("btn-goal").disabled = !S.bench;
  const hint = $("benchhint");
  hint.textContent = S.bench
    ? "台架控制开启 · PC 会发 Z/M/S（正式跑请关闭）"
    : "台架控制关闭 · 只读遥测";
  hint.className = "hint" + (S.bench ? " on" : "");
}

function onSnapshot(data) {
  const now = performance.now();
  if (lastFrameT && data.link.frames >= lastFrames) {
    const dt = (now - lastFrameT) / 1000;
    if (dt > 0.2) {
      rate = (data.link.frames - lastFrames) / dt;
    }
  }
  lastFrames = data.link.frames;
  lastFrameT = now;
  S = data;
  speeds.push(S.pose.speed);
  if (speeds.length > 300) speeds.shift();

  if (S.ogm.png && S.ogm.png !== lastPng) {
    lastPng = S.ogm.png;
    const im = new Image();
    im.onload = () => { ogmImg = im; draw(); };
    im.src = S.ogm.png;
  }
  updateDom();
  draw();
  drawCurve();
}

// ---------------------------------------------------------------- controls
async function post(url, body) {
  const r = await fetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
  return r.ok;
}

$("bench").addEventListener("change", async (e) => {
  await post("/api/bench", { on: e.target.checked });
});

async function cmd(action) {
  const goal = [Number($("gc").value), Number($("gr").value)];
  const start = [Number($("sc").value), Number($("sr").value)];
  if (action !== "bypass" &&
      (goal.some((v) => !(v >= 1 && v <= 5)) || start.some((v) => !(v >= 1 && v <= 5)))) {
    alert("格号必须是 1..5");
    return;
  }
  const ok = await post("/api/cmd", { action, goal, start });
  if (!ok) $("benchhint").textContent = "命令被拒绝：先打开台架控制";
}

$("btn-start").addEventListener("click", () => cmd("start"));
$("btn-stop").addEventListener("click", () => cmd("stop"));
$("btn-return").addEventListener("click", () => cmd("return"));
$("btn-setstart").addEventListener("click", () => cmd("setstart"));
$("btn-goal").addEventListener("click", () => cmd("goal"));
$("btn-bypass").addEventListener("click", () => {
  if (!confirm("切换碰撞旁路？旁路时车不会为障碍停车，仅限台架/调试。")) return;
  cmd("bypass");
});

["ly-ogm", "ly-scan", "ly-trail", "ly-plan", "ly-robot"].forEach((id) =>
  $(id).addEventListener("change", draw));

window.addEventListener("resize", resize);

// ------------------------------------------------------------------- start
resize();
if (location.search.includes("static")) {
  // One-shot mode for documentation screenshots: no long-lived SSE connection.
  fetch("/api/state").then((r) => r.json()).then(onSnapshot).catch(() => {});
} else {
  const es = new EventSource("/events");
  es.onmessage = (e) => {
    try { onSnapshot(JSON.parse(e.data)); } catch (err) { console.error(err); }
  };
  es.onerror = () => {
    $("conn").className = "pill bad";
    $("conn").innerHTML = '<span class="dot"></span>连接断开，重试…';
  };
}
