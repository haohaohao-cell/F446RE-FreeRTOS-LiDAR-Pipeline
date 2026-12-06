#!/usr/bin/env python3
"""Local web dashboard for the EBU6470U AMR (read-only by default).

Serves a light, card-style page on http://127.0.0.1:8471 .  The page is fed
over Server-Sent Events at 10 Hz; the browser never talks to the car directly.

Data sources
    COM10  binary telemetry (20 Hz): pose, IMU, 360 scan, x/y
    COM8   1 Hz text block: PLAN:, T10:, T50:, STK:, SAFE:, [maze]/[guard]
The map is reconstructed on the PC (same OGM parameters as the firmware); the
planned leg is the MCU's own PLAN: line, not a PC plan.

Bench commands (Z/M/S) are OFF by default and must be enabled in the page.
The scored run must not use them: the brief keeps Sense/Think/Act on the board.

  py -3 web_dash.py --port COM10 --debug-port COM8 --http 8471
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
        self.write_lock = threading.Lock()
        self.ogm_uri = ""
        self.ogm_tick = 0
        self.frames = 0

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
                           self.mcu.get("bypass") == "1"),
            }


class TelemetryReader(threading.Thread):
    def __init__(self, state: State, port: str) -> None:
        super().__init__(daemon=True)
        self.state = state
        self.port = port
        self.sim = SimSource() if state.sim else None
        if not state.sim:
            import serial
            state.ser = serial.Serial(port, BAUD, timeout=0)
        self.running = True

    def run(self) -> None:
        while self.running:
            if self.sim is not None:
                data = self.sim.read()
                if data:
                    self.state.tel.feed(data)
            else:
                try:
                    data = self.state.ser.read(8192)
                except Exception:  # noqa: BLE001
                    break
                if data:
                    self.state.tel.feed(data)
            if self.state.tel.new_data:
                self.state.on_data(self.state.tel)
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
        elif line.startswith("[maze] run"):
            with s.lock:
                s.run_start = time.time()
                s.run_done = None
        elif line.startswith("[maze] goal") or line.startswith("[maze] summary"):
            with s.lock:
                if s.run_start is not None and s.run_done is None:
                    s.run_done = time.time()
        if line.startswith("[maze]") or line.startswith("[guard]"):
            with s.lock:
                s.events.append(line)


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
        if not s.bench or s.ser is None:
            self._send(403, b'{"error":"bench disabled"}', "application/json")
            return
        action = str(body.get("action", ""))
        goal = body.get("goal", [5, 1])
        start = body.get("start", [1, 5])
        try:
            g = f"{int(goal[0])} {int(goal[1])}"
            st = f"{int(start[0])} {int(start[1])}"
        except (TypeError, ValueError, IndexError):
            self._send(400, b'{"error":"bad cell"}', "application/json")
            return
        cmds = {
            "start": ["Z", "Z", f"M {g}"],
            "stop": ["S"],
            "goal": [f"M {g}"],
            "return": [f"M {st}"],
            "setstart": ["Z", "Z"],
            "bypass": ["U"],
        }.get(action)
        if cmds is None:
            self._send(400, b'{"error":"unknown action"}', "application/json")
            return
        with s.lock:
            s.goal_cell = (int(goal[0]), int(goal[1]))
            s.start_cell = (int(start[0]), int(start[1]))
        ok = all(s.write_cmd(c) for c in cmds)
        self._send(200, json.dumps({"sent": cmds, "ok": ok}).encode(), "application/json")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM10")
    ap.add_argument("--debug-port", default="COM8")
    ap.add_argument("--http", type=int, default=8471)
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()

    state = State(sim=args.sim)
    Handler.state = state
    TelemetryReader(state, args.port).start()
    if args.debug_port and not args.sim:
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
