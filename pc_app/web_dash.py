#!/usr/bin/env python3
"""Local web dashboard for the EBU6470U AMR (read-only by default).

Serves a light, card-style page on http://127.0.0.1:8471 .  The page is fed
over Server-Sent Events at 10 Hz; the browser never talks to the car directly.

Data sources
    COM10  binary telemetry over Bluetooth:
             DATA  (10 Hz) pose, IMU, 360 scan
             NAV   (10 Hz, 2026-12-06) gyro rate/clip, wheel target/feedback/PWM,
                   planner state + timing, and the firmware's event log lines
    COM8   optional USB 1 Hz text block (only when the cable is plugged in)
The map is reconstructed on the PC (same OGM parameters as the firmware); the
planned leg is the MCU's own PLAN: line, not a PC plan.

Every Bluetooth session is recorded under tools/logs/:
    bt_log_<time>.txt   the mirrored firmware log lines, PC-timestamped
    bt_nav_<time>.csv   every NAV frame (10 Hz) - the post-mortem record

Commands (Z/M/S/U/N) are OFF by default and must be enabled in the page.
The scored run must not use them: the brief keeps Sense/Think/Act on the board.

  py -3 web_dash.py --port COM10 --no-debug --http 8471
  py -3 web_dash.py --sim
"""
from __future__ import annotations

import argparse
import base64
import io
import json
import re
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
from PIL import Image

from dashboard import LocalOGM, SimSource, Telemetry

WEB = Path(__file__).resolve().parent / "web"
LOG_DIR = Path(__file__).resolve().parent.parent / "tools" / "logs"
NAV_CSV_KEYS = ("t_ms", "x", "y", "h", "gz", "v", "w", "tgt_l", "tgt_r", "fb_l", "fb_r",
                "pwm_l", "pwm_r", "state", "planner", "flags", "guard", "plan_us",
                "plan_us_max", "gyro_sat", "windup", "pivot_holds", "q_path",
                "goal_col", "goal_row", "scale_pct")
BAUD = 115200
OGM_MIN = -1000
OGM_RES = 50
OGM_COLS = 100
OGM_ROWS = 100
CELL_MM = 700
ROWS = 5


def ogm_data_uri(ogm: LocalOGM) -> str:
    p = 1.0 / (1.0 + np.exp(-ogm.logodds))
    img = np.empty((OGM_ROWS, OGM_COLS, 3), dtype=np.uint8)
    img[:, :] = (248, 250, 252)
    img[p <= 0.35] = (219, 234, 254)
    img[p >= 0.65] = (30, 41, 59)
    img = np.flipud(img)                 # canvas y grows down; north on top
    im = Image.fromarray(img, "RGB").resize((400, 400), Image.NEAREST)
    buf = io.BytesIO()
    im.save(buf, "PNG")
    return "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode("ascii")


class State:
    def __init__(self, sim: bool) -> None:
        self.sim = sim
        self.lock = threading.Lock()
        self.tel = Telemetry()
        self.ogm = LocalOGM()
        self.trail: list[list[float]] = []
        self.plan: list[list[float]] = []
        self.speed_hist: deque[float] = deque(maxlen=300)
        self.speed = 0.0
        self.prev: tuple[float, float, float] | None = None
        self.last_trail = 0.0
        self.mcu: dict[str, str] = {}
        self.events: deque[str] = deque(maxlen=8)
        self.maze = {"state": "-", "goal": "5,1", "legs": 0, "edges": 0}
        self.goal_cell = (5, 1)
        self.start_cell = (1, 5)
        self.bench = False
        self.run_start: float | None = None
        self.run_done: float | None = None
        self.ser = None
        self.link_status = "connecting"
        self.write_lock = threading.Lock()
        self.ogm_uri = ""
        self.ogm_tick = 0
        self.frames = 0
        # NAV frames + mirrored firmware log (Bluetooth), recorded to disk.
        self.nav: dict = {}
        self.btlog: deque[str] = deque(maxlen=400)
        self.log_seen = 0
        self.cmd_log: deque[str] = deque(maxlen=20)
        self.rec_txt = None
        self.rec_csv = None
        self.rec_name = ""
        if not sim:
            try:
                LOG_DIR.mkdir(parents=True, exist_ok=True)
                stamp = time.strftime("%Y%m%d_%H%M%S")
                self.rec_txt = open(LOG_DIR / f"bt_log_{stamp}.txt", "a", encoding="utf-8")
                self.rec_csv = open(LOG_DIR / f"bt_nav_{stamp}.csv", "a", encoding="utf-8")
                self.rec_csv.write("pc_time," + ",".join(NAV_CSV_KEYS) + "\n")
                self.rec_name = f"tools/logs/bt_*_{stamp}"
            except OSError as exc:
                print(f"[warn] cannot record logs: {exc}")

    # ------------------------------------------------------------ BT NAV/log
    def on_nav(self, tel: Telemetry) -> None:
        tel.new_nav = False
        nav = dict(tel.nav)
        # log_lines is a bounded deque; log_total counts every line ever added,
        # so the difference is exactly what arrived since the last call.
        fresh = min(len(tel.log_lines), tel.log_total - self.log_seen)
        self.log_seen = tel.log_total
        new_lines = list(tel.log_lines)[-fresh:] if fresh > 0 else []
        now = time.time()
        with self.lock:
            self.nav = nav
            for ln in new_lines:
                self.btlog.append(time.strftime("%H:%M:%S ", time.localtime(now)) + ln)
                self.on_event_line(ln)
        if self.rec_csv is not None:
            try:
                self.rec_csv.write(f"{now:.3f}," + ",".join(str(nav.get(k, "")) for k in NAV_CSV_KEYS) + "\n")
                for ln in new_lines:
                    self.rec_txt.write(time.strftime("%H:%M:%S", time.localtime(now)) +
                                       f".{int(now * 1000) % 1000:03d} {ln}\n")
                if new_lines or tel.nav_frames % 20 == 0:
                    self.rec_csv.flush()
                    self.rec_txt.flush()
            except OSError:
                pass

    def on_event_line(self, line: str) -> None:
        """Run timing + event list, from either the USB or the Bluetooth log.
        Caller holds self.lock."""
        if line.startswith("[maze] run"):
            self.run_start = time.time()
            self.run_done = None
        elif (line.startswith("[maze] goal") or line.startswith("[maze] summary") or
              line.startswith("[maze] run stopped") or line.startswith("[maze] giving up") or
              line.startswith("[maze] no route")):
            if self.run_start is not None and self.run_done is None:
                self.run_done = time.time()
        if line.startswith(("[maze]", "[guard]", "[cont]", "[plan]")):
            self.events.append(line)

    # ---------------------------------------------------------------- data
    def on_data(self, tel: Telemetry) -> None:
        with self.lock:
            tel.new_data = False
            self.ogm.integrate(tel.x, tel.y, tel.heading, tel.scan)
            now = time.time()
            if now - self.last_trail > 0.2:
                self.last_trail = now
                self.trail.append([round(tel.x, 1), round(tel.y, 1)])
                self.trail = self.trail[-600:]
            if self.prev is not None:
                dt = now - self.prev[2]
                if dt > 0.01:
                    self.speed = ((tel.x - self.prev[0]) ** 2 + (tel.y - self.prev[1]) ** 2) ** 0.5 / dt
            self.prev = (tel.x, tel.y, now)
            self.speed_hist.append(self.speed)
            self.frames += 1

    def write_cmd(self, text: str) -> bool:
        if self.ser is None:
            return False
        with self.write_lock:
            try:
                self.ser.write((text + "\r\n").encode("ascii"))
                return True
            except Exception:  # noqa: BLE001
                return False

    # ------------------------------------------------------------ snapshot
    def snapshot(self) -> dict:
        with self.lock:
            self.ogm_tick += 1
            if self.ogm_tick % 2 == 1 or not self.ogm_uri:
                self.ogm_uri = ogm_data_uri(self.ogm)
            occ, free = self.ogm.counts()
            run_ms = 0.0
            if self.run_start is not None:
                end = self.run_done if self.run_done is not None else time.time()
                run_ms = max(0.0, (end - self.run_start) * 1000.0)
            run_state = "idle"
            if self.run_start is not None:
                run_state = "done" if self.run_done is not None else "running"
            return {
                "sim": self.sim,
                "t": time.time(),
                "pose": {"x": round(self.tel.x, 1), "y": round(self.tel.y, 1),
                         "h": round(self.tel.heading, 1), "imu": round(self.tel.imu_heading, 1),
                         "speed": round(self.speed, 1)},
                "scan": [int(v) for v in self.tel.scan],
                "trail": self.trail[-600:],
                "plan": self.plan,
                "ogm": {"png": self.ogm_uri, "known": occ + free, "occ": occ, "free": free},
                "goal": {"col": self.goal_cell[0], "row": self.goal_cell[1]},
                "start": {"col": self.start_cell[0], "row": self.start_cell[1]},
                "link": {"frames": self.tel.frames, "data": self.tel.data_frames,
                         "crc": self.tel.crc_errors,
                         "bps": self.tel.stats.get("bytes_per_s", 0),
                         "drops": self.tel.stats.get("drops", 0)},
                "mcu": self.mcu,
                "maze": self.maze,
                "run_ms": round(run_ms, 1),
                "run_state": run_state,
                "events": list(self.events),
                "bench": self.bench,
                "bypass": (bool(getattr(self.tel, "bypass", False)) or
                           bool(self.nav.get("bypass")) or
                           self.mcu.get("bypass") == "1"),
                "nav": self.nav,
                "nav_frames": self.tel.nav_frames,
                "btlog": list(self.btlog)[-80:],
                "cmdlog": list(self.cmd_log),
                "rec": self.rec_name,
                "link_status": self.link_status,
            }


class TelemetryReader(threading.Thread):
    """Reads COM10.  The Bluetooth SPP port often refuses to open for a few
    seconds (Windows error 121, "semaphore timeout") when the radio link is not
    up yet, and drops when the car is power-cycled.  Instead of crashing, keep
    retrying every 3 s and reconnect after a drop; the page shows the state."""

    def __init__(self, state: State, port: str) -> None:
        super().__init__(daemon=True)
        self.state = state
        self.port = port
        self.sim = SimSource() if state.sim else None
        self.running = True
        state.link_status = "sim" if state.sim else "connecting"

    def _open(self) -> bool:
        import serial
        try:
            ser = serial.Serial(self.port, BAUD, timeout=0)
        except Exception as exc:  # noqa: BLE001
            msg = str(exc)
            if self.state.link_status != "retrying":
                print(f"[link] {self.port} not available yet ({msg[:80]}) - retrying every 3 s")
            self.state.link_status = "retrying"
            return False
        with self.state.write_lock:
            self.state.ser = ser
        self.state.link_status = "connected"
        print(f"[link] {self.port} connected")
        return True

    def _drop(self) -> None:
        with self.state.write_lock:
            try:
                if self.state.ser is not None:
                    self.state.ser.close()
            except Exception:  # noqa: BLE001
                pass
            self.state.ser = None
        self.state.link_status = "retrying"
        print(f"[link] {self.port} lost - reconnecting")

    def run(self) -> None:
        while self.running:
            if self.sim is not None:
                data = self.sim.read()
                if data:
                    self.state.tel.feed(data)
            else:
                if self.state.ser is None:
                    if not self._open():
                        time.sleep(3.0)
                        continue
                try:
                    data = self.state.ser.read(8192)
                except Exception:  # noqa: BLE001
                    self._drop()
                    time.sleep(1.0)
                    continue
                if data:
                    self.state.tel.feed(data)
            if self.state.tel.new_data:
                self.state.on_data(self.state.tel)
            if self.state.tel.new_nav:
                self.state.on_nav(self.state.tel)
            time.sleep(0.01)


class McuReader(threading.Thread):
    def __init__(self, state: State, port: str) -> None:
        super().__init__(daemon=True)
        import serial
        self.state = state
        self.ser = serial.Serial(port, BAUD, timeout=0.2)
        self.running = True

    def run(self) -> None:
        buf = bytearray()
        while self.running:
            try:
                data = self.ser.read(4096)
            except Exception:  # noqa: BLE001
                break
            if not data:
                continue
            buf.extend(data)
            while b"\n" in buf:
                line, _, rest = buf.partition(b"\n")
                buf = bytearray(rest)
                self.handle(line.decode("utf-8", "replace").strip())

    def handle(self, line: str) -> None:
        if not line:
            return
        s = self.state
        if line.startswith("[1s] PLAN:"):
            rest = line[len("[1s] PLAN:"):].strip()
            if rest == "--":
                pts = []
            else:
                parts = rest.split()
                pts = []
                if parts and parts[0].startswith("n"):
                    n = int(parts[0][1:])
                    for p in parts[1:n + 1]:
                        try:
                            x, y = p.split(",")
                            pts.append([float(x), float(y)])
                        except ValueError:
                            break
            with s.lock:
                s.plan = pts
        elif line.startswith("[1s] T10:"):
            s.mcu["T10"] = line[5:]
        elif line.startswith("[1s] T50:"):
            s.mcu["T50"] = line[5:]
        elif line.startswith("[1s] STK:"):
            s.mcu["STK"] = line[5:]
        elif line.startswith("[1s] SAFE:"):
            s.mcu["SAFE"] = line[10:]
        elif line.startswith("[1s] L:"):
            # The 1 Hz link line carries " BP" while the collision gate is
            # bypassed; expose it so the page can show a red warning.
            s.mcu["bypass"] = "1" if " BP" in line else "0"
        elif line.startswith("[1s] P:"):
            m = re.search(r"MZ: (\S+) (\d+),(\d+) l(\d+) e(\d+)", line)
            if m:
                with s.lock:
                    s.maze = {"state": m.group(1), "goal": f"{m.group(2)},{m.group(3)}",
                              "legs": int(m.group(4)), "edges": int(m.group(5))}
        elif line.startswith("["):
            # Event lines: when the Bluetooth NAV log is live it already carries
            # these, so only use the USB copy when no NAV frames arrive.
            if s.tel.nav_frames == 0:
                with s.lock:
                    s.on_event_line(line)


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.0"
    state: State

    def log_message(self, fmt, *args):  # silence the per-request log
        pass

    def _send(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:  # noqa: N802
        path = self.path.split("?")[0]
        if path == "/api/state":
            body = json.dumps(self.state.snapshot(), separators=(",", ":")).encode()
            self._send(200, body, "application/json")
            return
        if path == "/events":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "close")
            self.end_headers()
            try:
                while True:
                    snap = self.state.snapshot()
                    self.wfile.write(b"data: " + json.dumps(snap, separators=(",", ":")).encode() + b"\n\n")
                    self.wfile.flush()
                    time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError):
                return
        files = {"/": "index.html", "/index.html": "index.html",
                 "/style.css": "style.css", "/app.js": "app.js"}
        name = files.get(path)
        if name is None:
            self._send(404, b"not found", "text/plain")
            return
        p = WEB / name
        if not p.exists():
            self._send(404, b"missing file", "text/plain")
            return
        ctype = {"html": "text/html; charset=utf-8",
                 "css": "text/css; charset=utf-8",
                 "js": "application/javascript; charset=utf-8"}[name.split(".")[-1]]
        self._send(200, p.read_bytes(), ctype)

    def do_POST(self) -> None:  # noqa: N802
        length = int(self.headers.get("Content-Length", "0"))
        try:
            body = json.loads(self.rfile.read(length) or b"{}")
        except json.JSONDecodeError:
            self._send(400, b'{"error":"bad json"}', "application/json")
            return
        s = self.state
        path = self.path.split("?")[0]
        if path == "/api/bench":
            with s.lock:
                s.bench = bool(body.get("on"))
            self._send(200, json.dumps({"bench": s.bench}).encode(), "application/json")
            return
        if path != "/api/cmd":
            self._send(404, b"not found", "text/plain")
            return
        action = str(body.get("action", ""))
        # Stop is always allowed: an emergency stop must not depend on a switch.
        if s.ser is None or (not s.bench and action != "stop"):
            self._send(403, b'{"error":"bench disabled"}', "application/json")
            return
        goal = body.get("goal", [5, 1])
        start = body.get("start", [1, 5])
        try:
            g = f"{int(goal[0])} {int(goal[1])}"
            st = f"{int(start[0])} {int(start[1])}"
        except (TypeError, ValueError, IndexError):
            self._send(400, b'{"error":"bad cell"}', "application/json")
            return
        planner = body.get("planner", None)
        # ONE ENTRY POINT FOR MOTION.  Only "start" may emit M or G; which one
        # is chosen by body["mode"] (maze / return / go).  The old stand-alone
        # actions "goal" (M c r), "return" and "go" made the car drive the
        # moment a goal was sent, which is easy to trigger by accident; they
        # are refused now so no other page or script can bypass the Start
        # button either.
        mode = str(body.get("mode", "maze"))
        start_cmds = None
        if action == "start":
            if mode == "maze":
                # Z twice with a gap (the first write after the SPP port opens
                # is sometimes swallowed, see tools/bt_run.ps1), then a settle
                # before M so the pose reset has run.
                start_cmds = [("Z", 0.25), ("Z", 0.7), (f"M {g}", 0.0)]
            elif mode == "return":
                start_cmds = [(f"M {st}", 0.0)]
            elif mode == "go":
                try:
                    gx = int(body.get("x"))
                    gy = int(body.get("y"))
                except (TypeError, ValueError):
                    self._send(400, b'{"error":"x/y must be integers (mm)"}', "application/json")
                    return
                if abs(gx) > 5000 or abs(gy) > 5000:
                    self._send(400, b'{"error":"|x|,|y| <= 5000 mm"}', "application/json")
                    return
                start_cmds = [(f"G {gx} {gy}", 0.0)]
            else:
                self._send(400, b'{"error":"mode must be maze/return/go"}', "application/json")
                return
        if action in ("goal", "return", "go"):
            self._send(400, b'{"error":"motion only via action=start (mode maze/return/go)"}',
                       "application/json")
            return
        cmds = {
            "start": start_cmds,
            "stop": [("S", 0.0)],
            "setstart": [("Z", 0.25), ("Z", 0.0)],
            "zero": [("Z", 0.25), ("Z", 0.0)],
            "bypass_on": [("U 1", 0.0)],
            "bypass_off": [("U 0", 0.0)],
            "bypass": [("U 0" if (s.nav.get("bypass") or s.tel.bypass) else "U 1", 0.0)],
        }.get(action)
        if action == "planner":
            if planner not in (0, 1, 2):
                self._send(400, b'{"error":"planner must be 0/1/2"}', "application/json")
                return
            cmds = [(f"N {planner}", 0.0)]
        if cmds is None:
            self._send(400, b'{"error":"unknown action"}', "application/json")
            return
        if action == "start":   # only a started task changes what the map shows
            with s.lock:
                s.goal_cell = (int(goal[0]), int(goal[1]))
                s.start_cell = (int(start[0]), int(start[1]))
        ok = True
        for text, pause in cmds:
            ok = s.write_cmd(text) and ok
            with s.lock:
                s.cmd_log.append(time.strftime("%H:%M:%S ") + ("> " if ok else "! ") + text)
            if s.rec_txt is not None:
                try:
                    s.rec_txt.write(time.strftime("%H:%M:%S") + f" PC> {text}\n")
                    s.rec_txt.flush()
                except OSError:
                    pass
            if pause:
                time.sleep(pause)
        self._send(200, json.dumps({"sent": [c for c, _ in cmds], "ok": ok}).encode(),
                   "application/json")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM10")
    ap.add_argument("--debug-port", default="COM8")
    ap.add_argument("--no-debug", action="store_true",
                    help="do not open the COM8 console (Bluetooth-only run)")
    ap.add_argument("--http", type=int, default=8471)
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()

    state = State(sim=args.sim)
    Handler.state = state
    TelemetryReader(state, args.port).start()
    if args.debug_port and not args.sim and not args.no_debug:
        try:
            McuReader(state, args.debug_port).start()
        except Exception as exc:  # noqa: BLE001
            print(f"[warn] debug port {args.debug_port}: {exc}")

    url = f"http://127.0.0.1:{args.http}"
    srv = ThreadingHTTPServer(("127.0.0.1", args.http), Handler)
    print(f"AMR dashboard: {url}   (Ctrl+C to stop)")
    if not args.no_browser:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
