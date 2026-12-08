#!/usr/bin/env python3
"""Live dashboard for the EBU6470U AMR (PC-side, READ-ONLY).

WHAT THIS IS
------------
A tkinter dashboard fed by the firmware's binary telemetry on the Bluetooth SPP
port (COM10).  It draws, at ~10 Hz:

  * the robot's pose and heading, its trail, and the two field landmarks;
  * the current 360-beam scan;
  * a LOCAL occupancy grid reconstructed on the PC from pose + scan, using the
    same parameters as the firmware OGM (50 mm, l_occ +0.85, l_free -0.40,
    clamp +-4.0, p>=0.65 occupied).  It is a visualisation of the same data, not
    a copy of the car's map - the brief allows offline PC visualisation and
    forbids PC participation in the control loop, so this app never writes a
    byte to the serial port;
  * link/latency/pose/speed numbers in the side panel.

USAGE
-----
    py -3 dashboard.py --port COM10                 # live, 115200 8N1
    py -3 dashboard.py --port COM10 --goal 2800 2800
    py -3 dashboard.py --sim                        # synthetic, no hardware
    py -3 dashboard.py --snapshot shot.png --frames 80
        # headless: read 80 frames, render one PNG, print the stats

The firmware frame (telemetry.c):
    0xAA 0x55 | type u8 | len u16 | payload | xor
    type 0x01 payload: h_centi_deg, gz_centi_dps, ax_milli_g, ay_milli_g,
                       n=360, n*u16 distances_mm, x_mm i16, y_mm i16
The heading in the frame is the IMU heading (0 at power-up); the POSE heading
is +90 deg (pose.c, POSE_IMU_TO_NAV_DEG).  Beam 0 points along the car's
forward axis; the C1 is mounted clockwise, so bearing = pose_heading - bin.
"""
from __future__ import annotations

import argparse
import math
import struct
import threading
import time
from collections import deque

import numpy as np
from PIL import Image, ImageDraw, ImageTk

SYNC = b"\xAA\x55"
TYPE_DATA = 0x01
TYPE_STATS = 0x02
TYPE_NAV = 0x03
# NAV payload (Core/Inc/telemetry.h): u32, 12 x i16, 4 x u8/i8, 5 x u16, 4 x u8
NAV_FMT = "<I12hBBBb5H4B"
NAV_FIXED = struct.calcsize(NAV_FMT)   # 46
# Extension v1 after the log text: ver, wall L/R/F mm, OGM version, known, occ, why
NAV_EXT_FMT = "<B3HI2HB"
NAV_EXT_LEN = struct.calcsize(NAV_EXT_FMT)   # 16 = TELEMETRY_NAV_EXT_LEN
WHY_NAMES = ("ok", "map_empty", "pose_invalid", "start_blocked", "search_no_path",
             "path_rejected", "outside", "grid_error")   # maze_why_t order
N_POINTS = 360
BAUD = 115200

# Same OGM parameters as Core/Inc/ogm.h
OGM_RES_MM = 50
OGM_MIN_X = -1000
OGM_MIN_Y = -1000
OGM_COLS = 100
OGM_ROWS = 100
L_OCC = 0.85
L_FREE = -0.40
L_MIN, L_MAX = -4.0, 4.0
P_OCC = 0.65
P_FREE = 0.35
SELF_RANGE_MM = 150.0
MAX_RANGE_MM = 4000.0
NO_ECHO_MM = 2000.0
LIDAR_CW = True

# Colours (dark dashboard)
C_BG = (13, 17, 23)
C_UNKNOWN = (22, 27, 34)
C_FREE = (28, 58, 74)
C_OCC = (230, 237, 243)
C_GRID = (48, 54, 61)
C_AXIS = (88, 166, 255)
C_SCAN = (248, 81, 73)
C_TRAIL = (56, 189, 248)
C_ROBOT = (255, 123, 114)
C_GOAL = (63, 185, 80)
C_START = (163, 113, 247)
C_PLAN = (88, 166, 255)
C_BENCH = (248, 81, 73)


def wrap180(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def xor_checksum(ftype: int, payload: bytes) -> int:
    x = ftype ^ (len(payload) & 0xFF) ^ ((len(payload) >> 8) & 0xFF)
    for b in payload:
        x ^= b
    return x & 0xFF


class Telemetry:
    """Incremental parser for the firmware's binary frames."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.scan = np.zeros(N_POINTS, dtype=np.float32)
        self.imu_heading = 0.0
        self.gz = 0.0
        self.ax = 0.0
        self.ay = 0.0
        self.x = 0.0
        self.y = 0.0
        self.frames = 0
        self.data_frames = 0
        self.crc_errors = 0
        self.stats = {}
        self.last_data_time = 0.0
        self.new_data = False
        self.flags = 0
        self.bypass = False
        # NAV frame (type 0x03): latest values + mirrored firmware log lines.
        self.nav: dict = {}
        self.nav_frames = 0
        self.new_nav = False
        self.log_lines: deque = deque(maxlen=2000)
        self.log_total = 0
        self._log_buf = ""

    @property
    def heading(self) -> float:
        """Pose heading: IMU heading + 90 deg (pose.c)."""
        return wrap180(self.imu_heading + 90.0)

    def feed(self, data: bytes) -> None:
        self.new_data = False
        self.buf.extend(data)
        while True:
            idx = self.buf.find(SYNC)
            if idx < 0:
                if len(self.buf) > 1:
                    del self.buf[:-1]
                return
            if idx:
                del self.buf[:idx]
            if len(self.buf) < 5:
                return
            length = self.buf[3] | (self.buf[4] << 8)
            total = 5 + length + 1
            if len(self.buf) < total:
                return
            ftype = self.buf[2]
            payload = bytes(self.buf[5:5 + length])
            crc = self.buf[5 + length]
            del self.buf[:total]
            if crc != xor_checksum(ftype, payload):
                self.crc_errors += 1
                continue
            self.frames += 1
            if ftype == TYPE_DATA:
                self._data(payload)
            elif ftype == TYPE_STATS:
                self._stats(payload)
            elif ftype == TYPE_NAV:
                self._nav(payload)

    def _nav(self, payload: bytes) -> None:
        """NAV frame (telemetry.h, 2026-12-06): diagnosis values + log text."""
        if len(payload) < NAV_FIXED + 1:
            return
        v = struct.unpack_from(NAV_FMT, payload, 0)
        keys = ("t_ms", "x", "y", "h_cdeg", "gz_ddps", "v", "w_ddps",
                "tgt_l", "tgt_r", "fb_l", "fb_r", "pwm_l", "pwm_r",
                "state", "planner", "flags", "guard",
                "plan_us", "plan_us_max", "gyro_sat", "windup", "pivot_holds",
                "q_path", "goal_col", "goal_row", "scale_pct")
        d = dict(zip(keys, v))
        d["h"] = d.pop("h_cdeg") / 100.0
        d["gz"] = d.pop("gz_ddps") / 10.0
        d["w"] = d.pop("w_ddps") / 10.0
        d["state"] = chr(d["state"]) if 32 <= d["state"] < 127 else "?"
        d["planner"] = chr(d["planner"]) if 32 <= d["planner"] < 127 else "?"
        fl = d["flags"]
        d["bypass"] = bool(fl & 0x01)
        d["gyro_clip"] = bool(fl & 0x02)
        d["heading_wheels"] = bool(fl & 0x04)
        d["guard_armed"] = bool(fl & 0x08)
        d["run"] = bool(fl & 0x10)
        n = payload[NAV_FIXED]
        # Extension v1 (telemetry.h, 2026-12-08), after the log text; absent in
        # frames from older firmware, which simply leaves the keys out.
        ext = NAV_FIXED + 1 + n
        if len(payload) >= ext + NAV_EXT_LEN and payload[ext] >= 1:
            (_, d["wall_l"], d["wall_r"], d["wall_f"], d["ogm_ver"], d["ogm_known"],
             d["ogm_occ"], why) = struct.unpack_from(NAV_EXT_FMT, payload, ext)
            d["why"] = WHY_NAMES[why] if why < len(WHY_NAMES) else str(why)
        self.nav = d
        self.nav_frames += 1
        self.new_nav = True
        if n:
            text = payload[NAV_FIXED + 1:NAV_FIXED + 1 + n].decode("ascii", "replace")
            self._log_buf += text
            while "\n" in self._log_buf:
                line, _, self._log_buf = self._log_buf.partition("\n")
                line = line.strip()
                if line:
                    self.log_lines.append(line)
                    self.log_total += 1

    def _data(self, payload: bytes) -> None:
        if len(payload) < 10 + 2 * N_POINTS:
            return
        h, gz, ax, ay, n = struct.unpack_from("<hhhhH", payload, 0)
        if n != N_POINTS:
            return
        self.scan = np.frombuffer(payload, dtype="<u2", count=n, offset=10).astype(np.float32)
        self.imu_heading = h / 100.0
        self.gz = gz / 100.0
        self.ax = ax / 1000.0
        self.ay = ay / 1000.0
        if len(payload) >= 10 + 2 * N_POINTS + 4:
            x, y = struct.unpack_from("<hh", payload, 10 + 2 * N_POINTS)
            self.x, self.y = float(x), float(y)
        if len(payload) >= 10 + 2 * N_POINTS + 5:
            self.flags = payload[10 + 2 * N_POINTS + 4]
            self.bypass = bool(self.flags & 0x01)
        self.data_frames += 1
        self.last_data_time = time.time()
        self.new_data = True

    def _stats(self, payload: bytes) -> None:
        keys = ("frames_sent", "bytes_per_s", "packets", "invalid", "proc_us_max",
                "ht", "tc", "restarts", "uart_err", "drops", "imu_err")
        if len(payload) >= 32:
            self.stats = dict(zip(keys, struct.unpack_from("<IIIII6H", payload, 0)))


class LocalOGM:
    """PC-side log-odds grid reconstructed from pose + scan (visualisation)."""

    def __init__(self) -> None:
        self.logodds = np.zeros((OGM_ROWS, OGM_COLS), dtype=np.float32)
        self.version = 0

    def clear(self) -> None:
        self.logodds.fill(0.0)
        self.version += 1

    def _cells(self, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
        cols = np.floor((xs - OGM_MIN_X) / OGM_RES_MM).astype(np.int32)
        rows = np.floor((ys - OGM_MIN_Y) / OGM_RES_MM).astype(np.int32)
        ok = (cols >= 0) & (cols < OGM_COLS) & (rows >= 0) & (rows < OGM_ROWS)
        return rows[ok] * OGM_COLS + cols[ok]

    def integrate(self, x: float, y: float, heading_deg: float, scan: np.ndarray) -> None:
        free_idx = []
        occ_idx = []
        base = math.radians(heading_deg)
        for b in range(N_POINTS):
            d = float(scan[b])
            hit = d >= SELF_RANGE_MM and d < MAX_RANGE_MM
            if d == 0.0:
                d = NO_ECHO_MM
                hit = False
            elif d < SELF_RANGE_MM:
                continue
            elif d >= MAX_RANGE_MM:
                d = MAX_RANGE_MM
                hit = False
            ang = base + (math.radians(-b) if LIDAR_CW else math.radians(b))
            c, s = math.cos(ang), math.sin(ang)
            rng = np.arange(0.0, d + 1.0, OGM_RES_MM * 0.5)
            xs = x + rng * c
            ys = y + rng * s
            idx = self._cells(xs, ys)
            if idx.size:
                free_idx.append(np.unique(idx))
                if hit:
                    occ_idx.append(idx[-1:])
        if not free_idx:
            return
        free_hist = np.bincount(np.concatenate(free_idx), minlength=OGM_ROWS * OGM_COLS)
        occ_hist = (np.bincount(np.concatenate(occ_idx), minlength=OGM_ROWS * OGM_COLS)
                    if occ_idx else np.zeros(OGM_ROWS * OGM_COLS, dtype=np.int64))
        delta = (L_FREE * free_hist + L_OCC * occ_hist).astype(np.float32)
        self.logodds += delta.reshape(OGM_ROWS, OGM_COLS)
        np.clip(self.logodds, L_MIN, L_MAX, out=self.logodds)
        self.version += 1

    def counts(self) -> tuple[int, int]:
        p = 1.0 / (1.0 + np.exp(-self.logodds))
        return int(np.count_nonzero(p >= P_OCC)), int(np.count_nonzero(p <= P_FREE))


class SimSource:
    """A moving robot inside a 3 m x 3 m box, for demos without the car.

    Emits the same binary frames as the firmware, so every path in this file is
    exercised (parser, OGM, render) exactly as it is with the real link.
    """

    def __init__(self) -> None:
        self.t0 = time.time()
        self.n = 0

    def read(self) -> bytes:
        now = time.time()
        if now - sim_clock.get("last", 0.0) < 0.1:
            return b""
        sim_clock["last"] = now
        t = now - self.t0
        hx, hy = 1400.0 + 500.0 * math.sin(t * 0.35), 1400.0 + 500.0 * math.cos(t * 0.27)
        heading = (t * 25.0) % 360.0
        dist = np.zeros(N_POINTS, dtype=np.uint16)
        for b in range(N_POINTS):
            ang = math.radians(heading) + (math.radians(-b) if LIDAR_CW else math.radians(b))
            dx, dy = math.cos(ang), math.sin(ang)
            tx = (3150.0 - hx) / dx if dx > 1e-6 else ((-350.0 - hx) / dx if dx < -1e-6 else 1e9)
            ty = (3150.0 - hy) / dy if dy > 1e-6 else ((-350.0 - hy) / dy if dy < -1e-6 else 1e9)
            r = min(tx, ty)
            dist[b] = int(max(0, min(6000, r)))
        payload = struct.pack("<hhhhH", int((heading - 90.0) * 100), 0, 0, 0, N_POINTS)
        payload += dist.astype("<u2").tobytes()
        payload += struct.pack("<hh", int(hx), int(hy))
        x = TYPE_DATA ^ (len(payload) & 0xFF) ^ ((len(payload) >> 8) & 0xFF)
        for byte in payload:
            x ^= byte
        head = SYNC + bytes((TYPE_DATA, len(payload) & 0xFF, (len(payload) >> 8) & 0xFF))
        self.n += 1
        out = head + payload + bytes((x,))
        out += self._nav_frame(t, hx, hy, heading)
        return out

    def _nav_frame(self, t: float, hx: float, hy: float, heading: float) -> bytes:
        """A synthetic NAV frame (type 0x03) so the web page's diagnosis card
        and log panel can be checked without the car."""
        log = b""
        if self.n % 30 == 1:
            log = f"[cont] path {40 + self.n % 7} pts, {int(3000 - (t * 50) % 3000)} mm left | sim\n".encode()
        rpm = 70
        nav = struct.pack(NAV_FMT, int(t * 1000) & 0xFFFFFFFF, int(hx), int(hy),
                          int(((heading + 180) % 360 - 180) * 100), 250, 240, 250,
                          rpm, rpm, rpm - 2, rpm + 1, 600, 610,
                          ord("R"), ord("C"), 0x10, 0,
                          1800, 4200, 0, 3, 1, 12, 5, 1, 100)
        payload = nav + bytes((len(log),)) + log
        wl = 300 + int(80 * math.sin(t))
        payload += struct.pack(NAV_EXT_FMT, 1, wl, 650 - wl, 900, self.n, 4000 + self.n % 900,
                               300, 0)
        x = TYPE_NAV ^ (len(payload) & 0xFF) ^ ((len(payload) >> 8) & 0xFF)
        for byte in payload:
            x ^= byte
        return SYNC + bytes((TYPE_NAV, len(payload) & 0xFF, (len(payload) >> 8) & 0xFF)) + payload + bytes((x,))


sim_clock: dict[str, float] = {}


def world_to_px(x: float, y: float, scale: float, size: int,
                cx: float, cy: float) -> tuple[float, float]:
    """World mm -> image px.  Image y grows DOWN, world y grows UP."""
    return (size / 2.0 + (x - cx) * scale, size / 2.0 - (y - cy) * scale)


def render(tel: Telemetry, ogm: LocalOGM, size: int, cx: float, cy: float,
           goal: tuple[float, float], trail: list[tuple[float, float]],
           plan: list[tuple[float, float]] | None = None) -> Image.Image:
    span_mm = 5000.0
    scale = size / span_mm
    img = Image.new("RGB", (size, size), C_BG)
    draw = ImageDraw.Draw(img)

    # OGM: unknown / free / occupied, upscaled with NEAREST so cells stay square.
    p = 1.0 / (1.0 + np.exp(-ogm.logodds))
    cell = np.full((OGM_ROWS, OGM_COLS, 3), C_UNKNOWN, dtype=np.uint8)
    cell[p <= P_FREE] = C_FREE
    cell[p >= P_OCC] = C_OCC
    small = Image.fromarray(cell, "RGB")
    img.paste(small.resize((size, size), Image.NEAREST), (0, 0))

    # 700 mm cell boundaries, drawn from -350 (the outer wall of the 5x5 field).
    for g in range(0, 6):
        v = -350.0 + g * 700.0
        x0, y0 = world_to_px(v, -1000, scale, size, cx, cy)
        x1, y1 = world_to_px(v, 4000, scale, size, cx, cy)
        draw.line((x0, y0, x1, y1), fill=C_GRID, width=1)
        x0, y0 = world_to_px(-1000, v, scale, size, cx, cy)
        x1, y1 = world_to_px(4000, v, scale, size, cx, cy)
        draw.line((x0, y0, x1, y1), fill=C_GRID, width=1)

    # Cell labels: maze column 1..5 left to right, row 5..1 bottom to top.
    for i in range(5):
        lx, ly = world_to_px(i * 700.0, -470.0, scale, size, cx, cy)
        draw.text((lx - 3, ly - 5), str(i + 1), fill=(139, 148, 158))
        lx, ly = world_to_px(-480.0, i * 700.0, scale, size, cx, cy)
        draw.text((lx, ly - 5), str(5 - i), fill=(139, 148, 158))

    # start / goal
    sx, sy = world_to_px(0.0, 0.0, scale, size, cx, cy)
    draw.ellipse((sx - 5, sy - 5, sx + 5, sy + 5), outline=C_START, width=2)
    gx, gy = world_to_px(goal[0], goal[1], scale, size, cx, cy)
    draw.ellipse((gx - 8, gy - 8, gx + 8, gy + 8), outline=C_GOAL, width=2)
    draw.line((gx - 12, gy, gx + 12, gy), fill=C_GOAL, width=1)
    draw.line((gx, gy - 12, gx, gy + 12), fill=C_GOAL, width=1)

    # planned leg from the MCU (PLAN: line on the debug console)
    if plan:
        pts = [world_to_px(x, y, scale, size, cx, cy) for x, y in plan]
        if len(pts) >= 2:
            draw.line(pts, fill=C_PLAN, width=2)
        for px, py in pts:
            draw.rectangle((px - 2, py - 2, px + 2, py + 2), fill=C_PLAN)
        draw.text((pts[-1][0] + 5, pts[-1][1] - 10), "P", fill=C_PLAN)

    # trail
    if len(trail) >= 2:
        pts = [world_to_px(x, y, scale, size, cx, cy) for x, y in trail[-600:]]
        draw.line(pts, fill=C_TRAIL, width=2)

    # scan points (pose frame: beam b is CW from forward)
    hdg = math.radians(tel.heading)
    for b in range(N_POINTS):
        d = float(tel.scan[b])
        if d <= SELF_RANGE_MM or d >= MAX_RANGE_MM:
            continue
        ang = hdg + (math.radians(-b) if LIDAR_CW else math.radians(b))
        px, py = world_to_px(tel.x + d * math.cos(ang), tel.y + d * math.sin(ang),
                             scale, size, cx, cy)
        draw.ellipse((px - 1.4, py - 1.4, px + 1.4, py + 1.4), fill=C_SCAN)

    # robot: triangle pointing along the pose heading
    rx, ry = world_to_px(tel.x, tel.y, scale, size, cx, cy)
    for k, ln in ((0.0, 13.0), (2.5, 9.0), (-2.5, 9.0)):
        a = hdg + k
        px, py = rx + ln * math.cos(a), ry - ln * math.sin(a)
        draw.line((rx, ry, px, py), fill=C_ROBOT, width=3)
    draw.ellipse((rx - 3, ry - 3, rx + 3, ry + 3), fill=C_ROBOT)

    draw.text((8, 6), "LOCAL OGM  (PC reconstruction, read-only)", fill=(139, 148, 158))
    draw.text((8, size - 16), f"pose {tel.x:+.0f},{tel.y:+.0f} mm  "
                              f"h {tel.heading:+.1f} deg  "
                              f"scan {N_POINTS} bins", fill=(139, 148, 158))
    return img


class DebugReader(threading.Thread):
    """Reads the USB debug console (COM8) and extracts the planned leg + MCU
    timing lines.  The 20 Hz pose/scan link stays on COM10; this thread only
    parses the 1 Hz text block and the [maze] events."""

    def __init__(self, port: str, baud: int = 115200) -> None:
        super().__init__(daemon=True)
        import serial

        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.lock = threading.Lock()
        self.plan: list[tuple[float, float]] = []
        self.mcu: dict[str, str] = {}
        self.events: deque[str] = deque(maxlen=8)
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
        with self.lock:
            if line.startswith("[1s] PLAN:"):
                rest = line[len("[1s] PLAN:"):].strip()
                if rest == "--":
                    self.plan = []
                else:
                    parts = rest.split()
                    if parts and parts[0].startswith("n"):
                        n = int(parts[0][1:])
                        pts: list[tuple[float, float]] = []
                        for p in parts[1:n + 1]:
                            try:
                                x, y = p.split(",")
                                pts.append((float(x), float(y)))
                            except ValueError:
                                break
                        self.plan = pts
            elif line.startswith("[1s] T10:"):
                self.mcu["T10"] = line[5:]
            elif line.startswith("[1s] T50:"):
                self.mcu["T50"] = line[5:]
            elif line.startswith("[1s] STK:"):
                self.mcu["STK"] = line[5:]
            elif line.startswith("[1s] SAFE:"):
                self.mcu["SAFE"] = line[10:]
            elif line.startswith("[maze]") or line.startswith("[guard]"):
                self.events.append(line)

    def snapshot(self):
        with self.lock:
            return list(self.plan), dict(self.mcu), list(self.events)

    def close(self) -> None:
        self.running = False
        try:
            self.ser.close()
        except Exception:  # noqa: BLE001
            pass


class App:
    def __init__(self, root, args) -> None:
        import serial
        from tkinter import (BooleanVar, Button, Canvas, Checkbutton, Entry,
                             Frame, Label, StringVar)

        self.root = root
        self.args = args
        self.tel = Telemetry()
        self.ogm = LocalOGM()
        self.trail: list[tuple[float, float]] = []
        self.speed_hist: deque[float] = deque(maxlen=300)
        self.paused = False
        self.last_render = 0.0
        self.last_trail = 0.0
        self.prev_pose = None
        self.speed = 0.0
        self.image = None
        self.debug = None
        self.debug_error = ""
        self.plan: list[tuple[float, float]] = []

        self.ser = None
        self.sim = SimSource() if args.sim else None
        if not args.sim:
            self.ser = serial.Serial(args.port, args.baud, timeout=0)
        if args.debug_port and not args.sim:
            try:
                self.debug = DebugReader(args.debug_port)
                self.debug.start()
            except Exception as exc:  # noqa: BLE001
                self.debug_error = str(exc)

        root.title("AMR dashboard - NUCLEO-F446RE / RPLidar C1")
        root.configure(bg="#0d1117")
        root.geometry("1180x880")

        left = Frame(root, bg="#0d1117")
        left.pack(side="left", padx=8, pady=8)
        self.canvas = Canvas(left, width=args.size, height=args.size,
                             bg="#0d1117", highlightthickness=0)
        self.canvas.pack(anchor="nw")
        self.curve = Canvas(left, width=args.size, height=110,
                            bg="#0d1117", highlightthickness=0)
        self.curve.pack(anchor="nw", pady=(6, 0))

        side = Frame(root, bg="#0d1117")
        side.pack(side="right", fill="both", expand=True, padx=(0, 12), pady=8)
        Label(side, text="AMR  LIVE", bg="#0d1117", fg="#e6edf3",
              font=("Segoe UI", 16, "bold")).pack(anchor="w")
        Label(side, text="COM10 telemetry (read-only) + COM8 MCU console",
              bg="#0d1117", fg="#8b949e", font=("Segoe UI", 9)).pack(anchor="w")
        self.banner = Label(side, text="READ-ONLY  (bench commands disabled)",
                            bg="#0d1117", fg="#8b949e", font=("Segoe UI", 9, "bold"))
        self.banner.pack(anchor="w", pady=(2, 6))

        self.bench = BooleanVar(value=False)
        bench_row = Frame(side, bg="#0d1117")
        bench_row.pack(anchor="w", fill="x")
        Checkbutton(bench_row, text="Enable bench commands", variable=self.bench,
                    command=self.set_bench, bg="#0d1117", fg="#c9d1d9",
                    activebackground="#0d1117", activeforeground="#ffffff",
                    selectcolor="#21262d", font=("Segoe UI", 9)).pack(side="left")

        cell_row = Frame(side, bg="#0d1117")
        cell_row.pack(anchor="w", pady=(4, 2))
        Label(cell_row, text="start", bg="#0d1117", fg="#8b949e",
              font=("Consolas", 9)).pack(side="left")
        self.start_col = StringVar(value="1")
        self.start_row = StringVar(value="5")
        self.goal_col = StringVar(value="5")
        self.goal_row = StringVar(value="1")
        for var in (self.start_col, self.start_row):
            Entry(cell_row, textvariable=var, width=2, bg="#161b22", fg="#e6edf3",
                  insertbackground="#e6edf3", relief="flat").pack(side="left", padx=1)
        Label(cell_row, text="  goal", bg="#0d1117", fg="#8b949e",
              font=("Consolas", 9)).pack(side="left")
        for var in (self.goal_col, self.goal_row):
            Entry(cell_row, textvariable=var, width=2, bg="#161b22", fg="#e6edf3",
                  insertbackground="#e6edf3", relief="flat").pack(side="left", padx=1)

        btn_row = Frame(side, bg="#0d1117")
        btn_row.pack(anchor="w", pady=(2, 6))
        self.bench_buttons = []
        for text, cmd in (("Set start (Z)", self.set_start),
                          ("Send goal (M)", self.send_goal),
                          ("Start (Z+M)", self.start_run),
                          ("Stop (S)", self.stop_run),
                          ("Return", self.return_run)):
            b = Button(btn_row, text=text, command=cmd, bg="#21262d", fg="#e6edf3",
                       activebackground="#30363d", activeforeground="#ffffff",
                       relief="flat", padx=6, pady=2, font=("Segoe UI", 8),
                       state="disabled")
            b.pack(side="left", padx=(0, 3))
            self.bench_buttons.append(b)

        self.labels = {}
        for key, title in (
            ("pose", "POSE (mm) / HEADING"),
            ("speed", "SPEED / IMU"),
            ("scan", "SCAN"),
            ("link", "LINK"),
            ("map", "LOCAL OGM"),
            ("mcu", "MCU  (COM8 1 Hz)"),
            ("event", "LAST EVENT"),
            ("hint", "KEYS"),
        ):
            Label(side, text=title, bg="#0d1117", fg="#58a6ff",
                  font=("Segoe UI", 9, "bold")).pack(anchor="w", pady=(6, 0))
            lab = Label(side, text="-", bg="#0d1117", fg="#c9d1d9",
                        font=("Consolas", 9), justify="left", anchor="w", wraplength=440)
            lab.pack(anchor="w", fill="x")
            self.labels[key] = lab

        row = Frame(side, bg="#0d1117")
        row.pack(anchor="w", pady=10)
        for text, cmd in (("Pause", self.toggle_pause), ("Clear map", self.clear_map),
                          ("Snapshot", self.save_snapshot)):
            Button(row, text=text, command=cmd, bg="#21262d", fg="#e6edf3",
                   activebackground="#30363d", activeforeground="#ffffff",
                   relief="flat", padx=10, pady=4).pack(side="left", padx=(0, 6))

        root.bind("<space>", lambda e: self.toggle_pause())
        root.bind("c", lambda e: self.clear_map())
        root.bind("s", lambda e: self.save_snapshot())
        root.after(50, self.tick)

    # ---------------------------------------------------------------- bench
    def set_bench(self) -> None:
        on = bool(self.bench.get())
        state = "normal" if (on and self.ser is not None) else "disabled"
        for b in self.bench_buttons:
            b.config(state=state)
        if on and self.ser is not None:
            self.banner.config(text="BENCH CONTROL ON  -  PC sends Z / M / S  (NOT for the scored run)",
                               fg="#f85149")
        else:
            self.banner.config(text="READ-ONLY  (bench commands disabled)", fg="#8b949e")

    def _cell(self, var) -> int | None:
        try:
            v = int(var.get())
        except ValueError:
            return None
        return v if 1 <= v <= 5 else None

    def send_cmd(self, text: str) -> None:
        if not self.bench.get() or self.ser is None:
            return
        self.ser.write((text + "\r\n").encode("ascii"))
        self.labels["hint"].config(text=f"sent: {text}")

    def set_start(self) -> None:
        self.send_cmd("Z")
        self.send_cmd("Z")   # pose and path zeroed, same as maze_run.cmd

    def send_goal(self) -> None:
        c, r = self._cell(self.goal_col), self._cell(self.goal_row)
        if c is None or r is None:
            self.labels["hint"].config(text="goal must be col,row in 1..5")
            return
        self.send_cmd(f"M {c} {r}")

    def start_run(self) -> None:
        c, r = self._cell(self.goal_col), self._cell(self.goal_row)
        if c is None or r is None:
            self.labels["hint"].config(text="goal must be col,row in 1..5")
            return
        self.set_start()
        self.send_cmd(f"M {c} {r}")

    def stop_run(self) -> None:
        self.send_cmd("S")

    def return_run(self) -> None:
        c, r = self._cell(self.start_col), self._cell(self.start_row)
        if c is None or r is None:
            self.labels["hint"].config(text="start must be col,row in 1..5")
            return
        self.send_cmd(f"M {c} {r}")

    # ----------------------------------------------------------------- misc
    def toggle_pause(self) -> None:
        self.paused = not self.paused
        self.labels["hint"].config(text="SPACE pause  C clear  S snapshot   [%s]" %
                                   ("PAUSED" if self.paused else "LIVE"))

    def clear_map(self) -> None:
        self.ogm.clear()
        self.trail.clear()

    def save_snapshot(self) -> None:
        if self.image is not None:
            path = f"dashboard_{time.strftime('%Y%m%d_%H%M%S')}.png"
            self.image.save(path)
            self.labels["hint"].config(text=f"saved {path}")

    # ------------------------------------------------------------- main loop
    def tick(self) -> None:
        if self.ser is not None:
            try:
                data = self.ser.read(8192)
            except Exception as exc:  # noqa: BLE001
                data = b""
                self.labels["link"].config(text=f"serial error: {exc}")
        else:
            data = self.sim.read() if self.sim is not None else b""
        if data:
            self.tel.feed(data)
        if self.tel.new_data and not self.paused:
            self.tel.new_data = False
            self.ogm.integrate(self.tel.x, self.tel.y, self.tel.heading, self.tel.scan)
            now = time.time()
            if now - self.last_trail > 0.2:
                self.last_trail = now
                self.trail.append((self.tel.x, self.tel.y))
                self.trail = self.trail[-600:]
            if self.prev_pose is not None:
                dt = now - self.prev_pose[2]
                if dt > 0.01:
                    d = math.hypot(self.tel.x - self.prev_pose[0],
                                   self.tel.y - self.prev_pose[1])
                    self.speed = d / dt
            self.prev_pose = (self.tel.x, self.tel.y, now)
            self.speed_hist.append(self.speed)

        if self.debug is not None:
            self.plan, mcu, events = self.debug.snapshot()
            self.mcu = mcu
            self.events = events
        else:
            self.plan = []
            self.mcu = {}
            self.events = []

        if time.time() - self.last_render > 0.08:
            self.last_render = time.time()
            self.render()
        self.root.after(30, self.tick)

    def draw_curve(self) -> None:
        c = self.curve
        w = int(c["width"])
        h = int(c["height"])
        c.delete("all")
        c.create_rectangle(0, 0, w, h, fill="#0d1117", outline="")
        for i in range(1, 5):
            c.create_line(0, h * i / 5, w, h * i / 5, fill="#21262d")
        if len(self.speed_hist) >= 2:
            pts = []
            n = len(self.speed_hist)
            for i, v in enumerate(self.speed_hist):
                x = i * (w - 1) / max(1, n - 1)
                y = h - 3 - min(v, 250.0) / 250.0 * (h - 10)
                pts.extend([x, y])
            c.create_line(*pts, fill="#f78166", width=2)
        c.create_text(4, 4, anchor="nw", fill="#8b949e", font=("Consolas", 8),
                      text=f"speed mm/s  (0..250, last {len(self.speed_hist)} frames)")

    def render(self) -> None:
        img = render(self.tel, self.ogm, self.args.size, self.args.center[0],
                     self.args.center[1], tuple(self.args.goal), self.trail, self.plan)
        self.image = img
        photo = ImageTk.PhotoImage(img)
        self.canvas.delete("all")
        self.canvas.create_image(0, 0, image=photo, anchor="nw")
        self.canvas.image = photo
        self.draw_curve()
        occ, free = self.ogm.counts()
        st = self.tel.stats
        age = (time.time() - self.tel.last_data_time) * 1000.0 if self.tel.last_data_time else 0.0
        self.labels["pose"].config(text=f"x {self.tel.x:+8.0f}   y {self.tel.y:+8.0f}   "
                                        f"h {self.tel.heading:+7.1f}")
        self.labels["speed"].config(text=f"{self.speed:6.0f} mm/s   gz {self.tel.gz:+6.1f} dps   "
                                        f"imu {self.tel.imu_heading:+7.1f}")
        self.labels["scan"].config(text=f"{N_POINTS} bins   age {age:5.0f} ms   "
                                        f"proc max {st.get('proc_us_max', 0)} us")
        sent = st.get("frames_sent", 0)
        self.labels["link"].config(text=f"frames {self.tel.frames}  data {self.tel.data_frames}  "
                                        f"crc {self.tel.crc_errors}   MCU sent {sent}   "
                                        f"{st.get('bytes_per_s', 0)} B/s   drops {st.get('drops', 0)}")
        self.labels["map"].config(text=f"occupied {occ:4d}   free {free:4d}   "
                                       f"known {occ + free:4d}/{OGM_ROWS * OGM_COLS}   "
                                       f"plan {len(self.plan)} pts")
        if self.debug is None:
            self.labels["mcu"].config(text=f"debug port off  {self.debug_error}")
            self.labels["event"].config(text="-")
        else:
            m = getattr(self, "mcu", {})
            self.labels["mcu"].config(text=(m.get("T10", "-") + "\n" + m.get("T50", "-") + "\n" +
                                            m.get("STK", "-") + "\n" + m.get("SAFE", "-")))
            ev = getattr(self, "events", [])
            self.labels["event"].config(text=(ev[-1] if ev else "-"))
        self.labels["hint"].config(text="SPACE pause  C clear  S snapshot   [%s]" %
                                   ("PAUSED" if self.paused else "LIVE"))


def snapshot(args) -> None:
    """Headless: read until `frames` data frames, render one PNG, print stats."""
    import serial

    tel = Telemetry()
    ogm = LocalOGM()
    trail: list[tuple[float, float]] = []
    ser = None if args.sim else serial.Serial(args.port, args.baud, timeout=0)
    sim = SimSource() if args.sim else None
    t0 = time.time()
    last = 0.0
    last_df = -1
    target = args.frames
    while tel.data_frames < target and time.time() - t0 < args.timeout:
        data = sim.read() if sim is not None else ser.read(8192)
        if data:
            tel.feed(data)
        if tel.new_data and tel.data_frames != last_df:
            tel.new_data = False
            last_df = tel.data_frames
            ogm.integrate(tel.x, tel.y, tel.heading, tel.scan)
            now = time.time()
            if now - last > 0.2:
                last = now
                trail.append((tel.x, tel.y))
        time.sleep(0.01)
    if ser is not None:
        ser.close()
    img = render(tel, ogm, args.size, args.center[0], args.center[1],
                 tuple(args.goal), trail)
    img.save(args.snapshot)
    occ, free = ogm.counts()
    print(f"frames {tel.data_frames}  crc {tel.crc_errors}  pose {tel.x:.0f},{tel.y:.0f}  "
          f"h {tel.heading:.1f}  occupied {occ}  free {free}")
    print(f"saved {args.snapshot}")


def main() -> None:
    ap = argparse.ArgumentParser(description="AMR live dashboard (read-only)")
    ap.add_argument("--port", default="COM10")
    ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--debug-port", default="COM8",
                    help="USB debug console for PLAN/timing (default COM8; '' disables)")
    ap.add_argument("--goal", nargs=2, type=float, default=(2800.0, 2800.0),
                    help="goal in pose-frame mm (default: MAZE5 exit 5,1)")
    ap.add_argument("--center", nargs=2, type=float, default=(1500.0, 1500.0),
                    help="view centre in pose-frame mm")
    ap.add_argument("--size", type=int, default=680, help="map image size (px)")
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--snapshot", help="headless: save one PNG and exit")
    ap.add_argument("--frames", type=int, default=60)
    ap.add_argument("--timeout", type=float, default=20.0)
    args = ap.parse_args()

    if args.snapshot:
        snapshot(args)
        return

    import tkinter as tk

    root = tk.Tk()
    App(root, args)
    root.mainloop()


if __name__ == "__main__":
    main()
