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

    // Pending goal from the settings card (not sent yet): dashed orange ring.
    const t = readTask();
    if (!t.err && t.mode === "maze" && (t.goal[0] !== S.goal.col || t.goal[1] !== S.goal.row)) {
      const px = (t.goal[0] - 1) * CELL, py = (5 - t.goal[1]) * CELL;
      ctx.save();
      ctx.setLineDash([4, 3]);
      ctx.beginPath(); ctx.arc(X(px), Y(py), 10, 0, Math.PI * 2);
      ctx.strokeStyle = "#f59e0b"; ctx.lineWidth = 2; ctx.stroke();
      ctx.restore();
    }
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
  const ls = S.link_status;
  if (!S.sim && ls && ls !== "connected") {
    $("conn").innerHTML = `<span class="dot"></span>COM10 ${ls === "retrying" ? "蓝牙未连上，自动重连中…" : "连接中…"}`;
    $("conn").className = "pill bad";
  } else {
    $("conn").innerHTML = `<span class="dot"></span>${S.sim ? "无车 · 仿真帧" : "COM10 · " + S.link.frames + " 帧"}`;
    $("conn").className = "pill " + (S.link.frames > 0 ? "ok" : "bad");
  }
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
  {
    // The settings card is local until Start: show the pending goal next to
    // the one the car is actually working on, so an edit is visibly "not sent".
    const t = readTask();
    const pend = (!t.err && t.mode === "maze" &&
                  (t.goal[0] !== S.goal.col || t.goal[1] !== S.goal.row)) ? t.goal : null;
    $("goalpend").textContent = pend ? `待开始 ${pend[0]},${pend[1]}` : "";
  }
  $("legs").textContent = S.maze.legs;
  $("edges").textContent = S.maze.edges;
  const nav = S.nav || {};
  const pl = nav.planner || ((S.maze.state || "").slice(-1));
  const plName = { C: "C · 连续 A* + 平滑", F: "F · flood_nav 逐段", A: "A · A* 逐段" }[pl] || "—";
  $("planner").textContent = plName;
  updateNav(nav);
  updateLog();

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
  document.querySelectorAll(".ctrl-grid .btn, .seg-btn").forEach((b) => { b.disabled = !S.bench; });
  $("btn-stop").disabled = false;           // stop always works
  // Choosing a task is local only (nothing is sent), so it is never disabled.
  document.querySelectorAll(".mode-btn").forEach((b) => { b.disabled = false; });
  $("bypass").hidden = !S.bypass;
  $("btn-guard-on").classList.toggle("on", !S.bypass);
  $("btn-guard-off").classList.toggle("on", !!S.bypass);
  document.querySelectorAll("#planner-seg .seg-btn").forEach((b) => {
    const letter = { 2: "C", 0: "F", 1: "A" }[b.dataset.p];
    b.classList.toggle("on", letter === pl);
  });
  const hint = $("benchhint");
  hint.textContent = S.bench
    ? "台架控制开启 · PC 会发 Z/M/S/U/N（正式计时跑请关闭）"
    : "台架控制关闭 · 只读遥测（停车按钮始终可用）";
  hint.className = "hint" + (S.bench ? " on" : "");
}

const STATE_NAME = { I: "待命", R: "运行", D: "到达", B: "被拦", N: "无路", T: "超时", E: "错误", "-": "—" };

function updateNav(n) {
  const pill = $("navpill");
  if (!n || n.t_ms === undefined) {
    pill.textContent = "无 NAV"; pill.className = "pill bad";
    return;
  }
  pill.textContent = `${S.nav_frames} 帧`; pill.className = "pill ok";
  const set = (id, txt, alarm) => { const e = $(id); e.textContent = txt; e.classList.toggle("alarm", !!alarm); };
  set("d-state", `${STATE_NAME[n.state] || n.state} / ${n.planner}${n.run ? " · 运行中" : ""}`);
  set("d-gz", `${n.gz.toFixed(1)} °/s`, Math.abs(n.gz) > 900 || n.gyro_clip);
  set("d-hsrc", n.heading_wheels ? "轮差（陀螺不可用/削顶）" : "陀螺", n.heading_wheels);
  set("d-gsat", String(n.gyro_sat), n.gyro_sat > 0);
  set("d-tgt", `${n.tgt_l} / ${n.tgt_r}`);
  set("d-fb", `${n.fb_l} / ${n.fb_r}`);
  set("d-pwm", `${n.pwm_l} / ${n.pwm_r}`, Math.abs(n.pwm_l) >= 830 || Math.abs(n.pwm_r) >= 830);
  set("d-wu", `${n.windup} / ${n.pivot_holds}`);
  set("d-plan", `${n.plan_us} / ${n.plan_us_max} µs`, n.plan_us_max > 50000);
  set("d-q", `${n.q_path} / ${n.scale_pct}%`, n.scale_pct < 100);
  set("d-guard", `${n.bypass ? "旁路" : (n.guard_armed ? "已布防" : "未布防")} · 结果 ${n.guard}`, n.bypass);
  set("d-vw", `${n.v} mm/s · ${n.w.toFixed(1)} °/s`);
}

let lastLogLen = -1, lastLogTail = "";
function updateLog() {
  const lines = S.btlog || [];
  const tail = lines.length ? lines[lines.length - 1] : "";
  $("recname").textContent = S.rec ? `记录到 ${S.rec}.txt / .csv` : (S.sim ? "仿真不记录" : "—");
  if (lines.length !== lastLogLen || tail !== lastLogTail) {
    lastLogLen = lines.length; lastLogTail = tail;
    const esc = (t) => t.replace(/&/g, "&amp;").replace(/</g, "&lt;");
    const cls = (t) => /veto|refused|no route|fail|giving up|never|timeout|BYPASS ON|error/i.test(t) ? "w"
      : /goal .*reached|DONE|finished/i.test(t) ? "g" : /\[cont\]|\[plan\]/.test(t) ? "c" : "";
    const el = $("btlog");
    el.innerHTML = lines.length
      ? lines.map((t) => `<span class="${cls(t)}">${esc(t)}</span>`).join("\n")
      : (S.nav_frames ? "（NAV 帧在收，暂无日志行）" : "等待 NAV 帧…");
    if ($("log-follow").checked) el.scrollTop = el.scrollHeight;
  }
  $("cmdlog").textContent = (S.cmdlog || []).slice().reverse().join("\n") || "—";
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

// ONE place starts motion: the Start button, which runs the task selected in
// "设置".  Choosing a task or editing a cell / coordinate sends nothing.
let mode = "maze";

function readTask(m) {
  m = m || mode;
  const goal = [Number($("gc").value), Number($("gr").value)];
  const start = [Number($("sc").value), Number($("sr").value)];
  const x = Number($("tx").value), y = Number($("ty").value);
  const cellOk = (c) => c.every((v) => Number.isInteger(v) && v >= 1 && v <= 5);
  if (m === "go") {
    if (!Number.isInteger(x) || !Number.isInteger(y) || Math.abs(x) > 5000 || Math.abs(y) > 5000) {
      return { err: "坐标必须是整数毫米，范围 ±5000" };
    }
    return { mode: m, goal, start, x, y, text: `前往坐标 G ${x} ${y}（不避障）` };
  }
  if (!cellOk(goal) || !cellOk(start)) return { err: "格号必须是 1..5 的整数" };
  if (m === "return") {
    return { mode: m, goal, start, text: `返程 → 起点 (${start[0]},${start[1]})，保留地图` };
  }
  return { mode: m, goal, start, text: `清零位姿 + 迷宫 → 终点 (${goal[0]},${goal[1]})` };
}

function refreshTask() {
  const t = readTask();
  const r = readTask("return");
  $("taskhint").textContent = t.err ? `将执行：参数有误 · ${t.err}` : `将执行：${t.text}`;
  $("btn-start").textContent = { maze: "开始：迷宫", go: "开始：坐标 G" }[mode];
  $("btn-return").textContent = r.err ? "返程（保留地图）" : `返程 → (${r.start[0]},${r.start[1]})`;
  document.querySelectorAll(".mode-btn").forEach((b) => b.classList.toggle("on", b.dataset.m === mode));
  if (S) { updateDom(); draw(); }   // pending goal: task card + map, at once
}

async function cmd(action, extra) {
  const ok = await post("/api/cmd", Object.assign({ action }, extra || {}));
  if (!ok) $("benchhint").textContent = "命令被拒绝：先打开台架控制（或蓝牙未连接）";
}

$("btn-start").addEventListener("click", () => {
  const t = readTask();
  if (t.err) { alert(t.err); return; }
  if (mode === "go" && !confirm(`${t.text}？\nG 不避障，确认路线上没有障碍。`)) return;
  cmd("start", { mode: t.mode, goal: t.goal, start: t.start, x: t.x, y: t.y });
});
$("btn-stop").addEventListener("click", () => cmd("stop"));
$("btn-return").addEventListener("click", () => {
  const t = readTask("return");
  if (t.err) { alert(t.err); return; }
  cmd("start", { mode: "return", goal: t.goal, start: t.start });
});
$("btn-zero").addEventListener("click", () => {
  if (!confirm("清零位姿会同时清掉地图（返程需要的地图也没了）。继续？")) return;
  cmd("zero");
});
document.querySelectorAll(".mode-btn").forEach((b) =>
  b.addEventListener("click", () => { mode = b.dataset.m; refreshTask(); }));
["sc", "sr", "gc", "gr", "tx", "ty"].forEach((id) => $(id).addEventListener("input", refreshTask));
refreshTask();
$("btn-guard-on").addEventListener("click", () => cmd("bypass_off"));
$("btn-guard-off").addEventListener("click", () => {
  if (!confirm("旁路防撞门？旁路时车不会为障碍停车。")) return;
  cmd("bypass_on");
});
document.querySelectorAll("#planner-seg .seg-btn").forEach((b) =>
  b.addEventListener("click", () => cmd("planner", { planner: Number(b.dataset.p) })));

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
