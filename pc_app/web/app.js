"use strict";
const $ = (id) => document.getElementById(id);

const OGM_MIN = -1000, OGM_SPAN = 5000, CELL = 700, ROWS = 5;
let viewX = OGM_MIN, viewY = OGM_MIN, viewSpan = OGM_SPAN;
let S = null;
let W = 760, H = 760;
let ogmImg = null, lastPng = "";
let lastFrames = 0, lastFrameT = 0, rate = 0;
let speeds = [];

const canvas = $("map");
const ctx = canvas.getContext("2d");
const curve = $("curve");
const cctx = curve.getContext("2d");

function X(x) { return (x - viewX) / viewSpan * W; }
function Y(y) { return H - (y - viewY) / viewSpan * H; }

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

function cellPosition(col, row) {
  const field = S?.field ?? {cell: CELL, heading: 0};
  const start = S?.start ?? {col: 1, row: ROWS};
  const east = (col - start.col) * field.cell;
  const north = (start.row - row) * field.cell;
  return [[east, north], [-north, east], [-east, -north], [north, -east]][field.heading];
}

function layer(id) { return $(id).checked; }

function pendingTask() {
  const t = readTask();
  if (t.err) return null;
  if (S?.origin_known &&
      t.start[0] === S.start.col && t.start[1] === S.start.row &&
      t.goal[0] === S.goal.col && t.goal[1] === S.goal.row) return null;
  return t;
}

function drawCellMarker(cell, label, color, pending) {
  const [x, y] = cellPosition(...cell);
  const px = X(x), py = Y(y);
  ctx.save();
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = 2;
  if (pending) ctx.setLineDash([4, 3]);
  ctx.beginPath();
  ctx.arc(px, py, pending ? 11 : 7, 0, Math.PI * 2);
  ctx.stroke();
  ctx.font = "600 11px 'Segoe UI', sans-serif";
  ctx.textAlign = "center";
  ctx.fillText(`${label} (${cell.join(",")})`, px, py + (pending ? 23 : -13));
  ctx.restore();
}

function fitMap(field) {
  const a = cellPosition(0.5, 0.5);
  const b = cellPosition(field.cols + 0.5, field.rows + 0.5);
  const pad = 180;
  const left = Math.min(OGM_MIN, Math.min(a[0], b[0]) - pad);
  const right = Math.max(OGM_MIN + OGM_SPAN, Math.max(a[0], b[0]) + pad);
  const bottom = Math.min(OGM_MIN, Math.min(a[1], b[1]) - pad);
  const top = Math.max(OGM_MIN + OGM_SPAN, Math.max(a[1], b[1]) + pad);
  viewSpan = Math.max(right - left, top - bottom);
  viewX = (left + right - viewSpan) / 2;
  viewY = (bottom + top - viewSpan) / 2;
}

function draw() {
  const field = S?.field ?? {cols: 5, rows: ROWS};
  fitMap(field);
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = "#fbfcff";
  ctx.fillRect(0, 0, W, H);

  // ---- OGM image (top row = north, the server flips it) -----------------
  if (layer("ly-ogm") && ogmImg) {
    const side = OGM_SPAN / viewSpan * W;
    ctx.drawImage(ogmImg, X(OGM_MIN), Y(OGM_MIN + OGM_SPAN), side, side);
  }

  ctx.lineWidth = 1;
  ctx.strokeStyle = "#e6eaf2";
  function gridLine(c0, r0, c1, r1) {
    const [x0, y0] = cellPosition(c0, r0);
    const [x1, y1] = cellPosition(c1, r1);
    ctx.beginPath(); ctx.moveTo(X(x0), Y(y0)); ctx.lineTo(X(x1), Y(y1)); ctx.stroke();
  }
  for (let col = 0; col <= field.cols; col++) {
    gridLine(col + 0.5, 0.5, col + 0.5, field.rows + 0.5);
  }
  for (let row = 0; row <= field.rows; row++) {
    gridLine(0.5, row + 0.5, field.cols + 0.5, row + 0.5);
  }

  if (S?.origin_known) {
    drawCellMarker([S.start.col, S.start.row], "起点", "#16a34a", false);
    drawCellMarker([S.goal.col, S.goal.row], "终点", "#dc2626", false);
  }
  const t = pendingTask();
  if (t) {
    drawCellMarker(t.start, "待发车起点", "#15803d", true);
    drawCellMarker(t.goal, "待发车终点", "#b45309", true);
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
  if (layer("ly-robot") && S.link_up && S.link.data > 0) {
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
  $("goalcell").textContent = S.origin_known
    ? `已确认终点 (${S.goal.col},${S.goal.row})` : "等待小车确认任务";
  const pending = pendingTask();
  $("goalpend").textContent = pending
    ? `待发车 (${pending.start.join(",")}) → (${pending.goal.join(",")})` : "";
  const nav = S.nav || {};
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
  document.querySelectorAll(".ctrl-grid .btn, .seg-btn, #quick .btn").forEach((b) => { b.disabled = !S.bench; });
  $("btn-return").disabled = !S.bench || !S.origin_known;
  $("btn-stop").disabled = false;           // stop always works
  document.querySelector('#quick [data-cmd="S"]').disabled = false;
  {
    const t = readTask();
    $("q-goal").textContent = t.err ? "M 终点" : `M ${t.goal[0]} ${t.goal[1]}`;
  }
  $("bypass").hidden = !S.bypass;
  updateSpeed();
  $("btn-guard-on").classList.toggle("on", !S.bypass);
  $("btn-guard-off").classList.toggle("on", !!S.bypass);
  const hint = $("benchhint");
  if (!S.link_up) {
    hint.textContent = "蓝牙未连接 · 命令（包括停车）都发不出去，需要时直接按车上的键";
    hint.className = "hint on";
  } else {
    hint.textContent = S.bench
      ? "台架控制开启 · PC 会发 F/Z/M/S/U（正式计时跑请关闭）"
      : "台架控制关闭 · 只读遥测（停车按钮和 Esc 始终可用）";
    hint.className = "hint" + (S.bench ? " on" : "");
  }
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
  if (n.wall_l !== undefined) {
    const mm = (v) => (v ? `${v}` : "—");
    const near = (v) => v && v < 200;
    set("d-wall", `${mm(n.wall_l)} / ${mm(n.wall_r)} / ${mm(n.wall_f)} mm`,
        near(n.wall_l) || near(n.wall_r) || near(n.wall_f));
    set("d-ogm", `v${n.ogm_ver} · ${n.ogm_known} / ${n.ogm_occ}`, n.run && n.ogm_ver === 0);
    const WHY = { ok: "正常", map_empty: "地图还空", pose_invalid: "位姿无效", start_blocked: "起点被堵",
                  search_no_path: "A* 无路", path_rejected: "路径被拒", outside: "出界", grid_error: "栅格错误" };
    set("d-why", WHY[n.why] || n.why, n.why && n.why !== "ok");
  } else {
    ["d-wall", "d-ogm", "d-why"].forEach((id) => set(id, "固件未带（旧版本）"));
  }
}

let lastLogLen = -1, lastLogTail = "";
function updateLog() {
  const lines = S.btlog || [];
  const tail = lines.length ? lines[lines.length - 1] : "";
  $("recname").textContent = S.rec ? `本次测试记录到 ${S.rec}` : (S.sim ? "仿真不记录" : "—");
  if (lines.length !== lastLogLen || tail !== lastLogTail) {
    lastLogLen = lines.length; lastLogTail = tail;
    const esc = (t) => t.replace(/&/g, "&amp;").replace(/</g, "&lt;");
    const cls = (t) => /veto|why r|refused|no route|fail|giving up|never|timeout|BYPASS ON|error|watchdog|wd verdict/i.test(t) ? "w"
      : /goal .*reached|DONE|finished/i.test(t) ? "g" : /\[cont\]|\[plan\]/.test(t) ? "c" : "";
    const el = $("btlog");
    el.innerHTML = lines.length
      ? lines.map((t) => `<span class="${cls(t)}">${esc(t)}</span>`).join("\n")
      : (S.nav_frames ? "（NAV 帧在收，暂无日志行）" : "等待 NAV 帧…");
    if ($("log-follow").checked) el.scrollTop = el.scrollHeight;
  }
  $("cmdlist").innerHTML = renderCmdLog(S.cmdlog || []);
}

const CMD_ST = { sent: "等回执", ok: "已执行", noack: "无回执", fail: "发送失败", abort: "已取消", info: "记录" };
let lastCmdKey = "";
function renderCmdLog(list) {
  const key = list.map((e) => e.id + e.st).join(",");
  if (key === lastCmdKey) return $("cmdlist").innerHTML;
  lastCmdKey = key;
  if (!list.length) return '<li class="muted">还没发过命令</li>';
  const esc = (t) => String(t).replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/"/g, "&quot;");
  return list.slice().reverse().map((e) =>
    `<li class="${e.st}"><span class="ct">${e.t}</span><span class="cx">${esc(e.text)}</span>` +
    `<span class="cs" title="${esc(e.note)}"><b>${CMD_ST[e.st] || e.st}</b>${esc(e.note)}</span></li>`).join("");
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
  try {
    const r = await fetch(url, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    let data = {};
    try { data = await r.json(); } catch (e) { /* non-JSON error page */ }
    return { ok: r.ok, status: r.status, data };
  } catch (e) {
    return { ok: false, status: 0, data: { error: "仪表盘服务没响应（黑色窗口关了？）" } };
  }
}

$("bench").addEventListener("change", async (e) => {
  await post("/api/bench", { on: e.target.checked });
});

function readTask(mode = "maze") {
  const goal = [Number($("gc").value), Number($("gr").value)];
  const start = [Number($("sc").value), Number($("sr").value)];
  const {cols, rows} = S?.field ?? {cols: 5, rows: 5};
  const cellOk = ([c, r]) => Number.isInteger(c) && Number.isInteger(r) &&
                              c >= 1 && c <= cols && r >= 1 && r <= rows;
  if (mode === "return") {
    if (!S?.origin_known) return {err: "等待小车确认起点"};
    const confirmed = [S.start.col, S.start.row];
    return {mode, goal, start: confirmed, text: `返程 → 起点 (${confirmed.join(",")})，保留地图`};
  }
  if (!cellOk(goal) || !cellOk(start)) return { err: "格号必须是场地内的整数" };
  return { mode, goal, start, text: `起点 (${start.join(",")}) → 终点 (${goal.join(",")})，清零发车` };
}

function refreshTask() {
  const t = readTask();
  const r = readTask("return");
  $("taskhint").textContent = t.err ? `将执行：参数有误 · ${t.err}` : `将执行：${t.text}`;
  $("btn-start").textContent = "开始：迷宫";
  $("btn-return").textContent = r.err ? "返程（保留地图）" : `返程 → (${r.start[0]},${r.start[1]})`;
  if (S) { updateDom(); draw(); }   // pending goal: task card + map, at once
}

function say(msg, bad) {
  const h = $("cmd-hint");
  h.textContent = msg;
  h.className = "hint" + (bad ? " on" : "");
  if (bad) { h.classList.remove("flash"); void h.offsetWidth; h.classList.add("flash"); }
}

async function cmd(action, extra) {
  const r = await post("/api/cmd", Object.assign({ action }, extra || {}));
  if (r.ok && r.data.aborted) say("STOP 打断了这组命令，剩下的没有发", true);
  else if (r.ok) say(`已发送：${(r.data.sent || []).join(" → ")}`, false);
  else say(`没发出去：${r.data.error || "HTTP " + r.status}`, true);
  return r.ok;
}

function stopNow() { return cmd("stop"); }

$("btn-start").addEventListener("click", () => {
  const t = readTask();
  if (t.err) { alert(t.err); return; }
  cmd("start", { mode: t.mode, goal: t.goal, start: t.start });
});
$("btn-stop").addEventListener("click", stopNow);
$("btn-return").addEventListener("click", () => {
  const t = readTask("return");
  if (t.err) { alert(t.err); return; }
  cmd("start", { mode: "return", goal: t.goal, start: t.start });
});
$("btn-zero").addEventListener("click", () => {
  if (!confirm("清零位姿会同时清掉地图（返程需要的地图也没了）。继续？")) return;
  cmd("zero");
});
["sc", "sr", "gc", "gr"].forEach((id) => $(id).addEventListener("input", refreshTask));
refreshTask();
$("btn-guard-on").addEventListener("click", () => cmd("bypass_off"));
$("btn-guard-off").addEventListener("click", () => {
  if (!confirm("旁路防撞门？旁路时车不会为障碍停车。")) return;
  cmd("bypass_on");
});

// ---- command line ------------------------------------------------------------
// Same grammar as the firmware (Core/Src/bt_protocol.c); the server checks again.
function checkCmd(text) {
  const t = text.trim().split(/\s+/).filter(Boolean).join(" ").toUpperCase();
  if (!t) return { err: "空命令" };
  if (t.length > 31) return { err: "超过 31 个字符，小车会整行丢掉" };
  const p = t.split(" ");
  const k = p[0];
  if (["S", "Z", "P", "?"].includes(k)) return p.length === 1 ? { line: k } : { err: `${k} 后面不能带参数` };
  if (k === "M") {
    if (p.length === 1) return { line: "M" };
    if (p.length === 3 && /^\d+$/.test(p[1]) && /^\d+$/.test(p[2])) {
      const c = +p[1], r = +p[2];
      if (c >= 1 && c <= 32 && r >= 1 && r <= 32) return { line: `M ${c} ${r}` };
      return { err: "M 的格号从 1 开始（5×5 场地是 1..5）" };
    }
    return { err: "M 的写法：M 或 M 列 行，例如 M 5 1" };
  }
  if (k === "U") {
    if (p.length === 1) return { line: "U" };
    if (p.length === 2 && (p[1] === "0" || p[1] === "1")) return { line: `U ${p[1]}` };
    return { err: "U 的写法：U、U 0 或 U 1" };
  }
  if (k === "V") {
    if (p.length === 1) return { line: "V" };
    if (p.length === 2 && /^\d+$/.test(p[1])) {
      const v = +p[1];
      if (v >= 60 && v <= 360) return { line: `V ${v}` };
      return { err: "速度范围 60..360 mm/s" };
    }
    return { err: "V 的写法：V（查询）或 V 速度，例如 V 180" };
  }
  if (k === "G") return { err: "G 已随逐段导航删除，请用 M 列 行" };
  return { err: `小车不认识 ${k}，可用：S Z M U V P ?` };
}

const HIST_KEY = "amr_cmd_hist";
let hist = [];
try { hist = JSON.parse(localStorage.getItem(HIST_KEY) || "[]"); } catch (e) { hist = []; }
let histPos = hist.length;

async function sendLine(text) {
  const c = checkCmd(text);
  if (c.err) { say(c.err, true); $("cmd-in").classList.add("bad"); return false; }
  if (c.line !== "S" && S && !S.bench) { say("先打开右上角的台架控制开关（S 停车不需要）", true); return false; }
  if (c.line === "U 1" || c.line === "U") {
    if (!confirm(`${c.line}：可能会旁路防撞门，车不会为障碍停车。继续？`)) return false;
  }
  if (c.line === "Z" && !confirm("Z 会清零位姿并清掉地图。继续？")) return false;
  if (hist[hist.length - 1] !== c.line) {
    hist.push(c.line);
    hist = hist.slice(-50);
    try { localStorage.setItem(HIST_KEY, JSON.stringify(hist)); } catch (e) { /* ignore */ }
  }
  histPos = hist.length;
  return c.line === "S" ? stopNow() : cmd("raw", { text: c.line });
}

const cmdIn = $("cmd-in");
cmdIn.addEventListener("input", () => {
  const v = cmdIn.value;
  const c = v.trim() ? checkCmd(v) : { line: "" };
  cmdIn.classList.toggle("bad", !!c.err);
  if (c.err) say(c.err, false); else if (c.line) say(`将发送：${c.line}`, false);
});
cmdIn.addEventListener("keydown", async (e) => {
  if (e.key === "Enter") {
    e.preventDefault();
    if (await sendLine(cmdIn.value)) cmdIn.value = "";
  } else if (e.key === "ArrowUp" && hist.length) {
    e.preventDefault();
    histPos = Math.max(0, histPos - 1);
    cmdIn.value = hist[histPos];
  } else if (e.key === "ArrowDown") {
    e.preventDefault();
    histPos = Math.min(hist.length, histPos + 1);
    cmdIn.value = histPos < hist.length ? hist[histPos] : "";
  }
});
$("cmd-send").addEventListener("click", async () => {
  if (await sendLine(cmdIn.value)) cmdIn.value = "";
});
document.querySelectorAll("#quick .btn").forEach((b) => b.addEventListener("click", () => {
  let line = b.dataset.cmd;
  if (line === "M_GOAL") {
    const t = readTask();
    if (t.err) { say(t.err, true); return; }
    line = `M ${t.goal[0]} ${t.goal[1]}`;
  }
  sendLine(line);
}));
// Esc = emergency stop, from anywhere on the page (also inside the input box).
document.addEventListener("keydown", (e) => {
  if (e.key === "Escape") { e.preventDefault(); stopNow(); say("Esc → 已发 S", false); }
});

// ---- cruise speed (settings card) ---------------------------------------------
const spdIn = $("spd-in"), spdRange = $("spd-range");
let spdTouched = false;            // the user is editing: do not overwrite with the car's value
let spdPending = null;             // value sent, waiting for the car's [speed] line
function spdValue() {
  const v = Number(spdIn.value.trim());
  return (Number.isInteger(v) && v >= 60 && v <= 360) ? v : null;
}
function spdRefresh() {
  const v = spdValue();
  spdIn.classList.toggle("bad", v === null);
  $("spd-apply").disabled = !(S && S.bench) || v === null;
  const cur = S && S.speed ? S.speed.cruise : null;
  document.querySelectorAll("#spd-presets [data-v]").forEach((b) =>
    b.classList.toggle("cur", cur !== null && Number(b.dataset.v) === cur));
}
function updateSpeed() {
  const sp = S.speed || {};
  const now = $("spd-now");
  if (sp.cruise === null || sp.cruise === undefined) {
    now.textContent = `未知（重启后默认 ${sp.boot || 288}）`;
    now.className = "stale";
  } else {
    const v = spdValue();
    now.textContent = `${sp.cruise} mm/s`;
    now.className = (spdTouched && v !== null && v !== sp.cruise) ? "diff" : "";
    if (!spdTouched) { spdIn.value = sp.cruise; spdRange.value = sp.cruise; }
    if (spdPending !== null && sp.cruise === spdPending) {
      $("spd-hint").textContent = `小车已确认：巡航 ${sp.cruise} mm/s（跑动中也立即生效，重启回到 ${sp.boot}）`;
      spdPending = null;
    }
  }
  document.querySelectorAll("#spd-presets .btn").forEach((b) => { b.disabled = !S.bench; });
  spdRefresh();
}
async function applySpeed(v) {
  if (v === null) { say("速度范围 60..360 mm/s", true); return; }
  if (S && !S.bench) { say("先打开右上角的台架控制开关", true); return; }
  spdIn.value = v; spdRange.value = v;
  const ok = await cmd("speed", { value: v });
  if (ok) { spdTouched = false; spdPending = v; $("spd-hint").textContent = `已发 V ${v}，等小车回 [speed] …`; }
}
spdIn.addEventListener("input", () => {
  spdTouched = true;
  const v = spdValue();
  if (v !== null) spdRange.value = v;
  spdRefresh();
});
spdIn.addEventListener("keydown", (e) => { if (e.key === "Enter") applySpeed(spdValue()); });
spdRange.addEventListener("input", () => { spdTouched = true; spdIn.value = spdRange.value; spdRefresh(); });
$("spd-apply").addEventListener("click", () => applySpeed(spdValue()));
document.querySelectorAll("#spd-presets [data-v]").forEach((b) =>
  b.addEventListener("click", () => applySpeed(Number(b.dataset.v))));
$("spd-query").addEventListener("click", () => {
  if (S && !S.bench) { say("先打开右上角的台架控制开关", true); return; }
  cmd("speed_query");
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
