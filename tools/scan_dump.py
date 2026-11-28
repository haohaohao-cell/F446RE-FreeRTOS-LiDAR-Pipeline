"""scan_dump.py - read the binary telemetry stream and print what the LiDAR sees.

WHY THIS EXISTS
---------------
The collision guard reports only a verdict ("obstacle inside the envelope"), not
which bearing produced it.  When 'G 0 1400' was refused with nothing visibly in
front of the car, the only way to tell "the obstacle really is that close" from
"the beams are mapped to the wrong angles" is to look at the 360 ranges
themselves - which travel in the binary frame on UART5 / the Bluetooth SPP port,
not on the debug console.

This is an OFFLINE DIAGNOSTIC.  It opens the Bluetooth port read-only and prints
a table; it never writes to the car, so it cannot influence the control loop.

FRAME (Core/Src/telemetry.c, Core/Inc/telemetry.h):
    AA 55 type len_lo len_hi payload... xor
    type 0x01 = DATA:
        int16 heading_cdeg, gz_cdeg_s, ax_mg, ay_mg, count
        uint16 dist[count]                     (mm, 0 = no return)
        int16  x_mm, y_mm

Usage:
    python scan_dump.py --port COM10 --frames 5
    python scan_dump.py --port COM10 --sectors 24
    python scan_dump.py --port COM10 --save a.json      # raw bins for later
"""
import argparse
import json
import statistics
import sys

SYNC0, SYNC1, TYPE_DATA = 0xAA, 0x55, 0x01


def read_exact(ser, n):
    buf = b""
    while len(buf) < n:
        chunk = ser.read(n - len(buf))
        if not chunk:
            raise TimeoutError("no data")
        buf += chunk
    return buf


def read_frame(ser, timeout_s=3.0):
    """Return (type, payload) for the next well-formed frame."""
    deadline = timeout_s
    while True:
        b = read_exact(ser, 3)
        if b[0] != SYNC0 or b[1] != SYNC1:
            continue
        ftype = b[2]
        ln = read_exact(ser, 2)
        length = ln[0] | (ln[1] << 8)
        if length == 0 or length > 4096:
            continue
        payload = read_exact(ser, length)
        _xor = read_exact(ser, 1)
        x = 0
        for v in bytes([ftype]) + ln + payload:
            x ^= v
        if x != _xor[0]:
            continue
        return ftype, payload
    # not reached


def parse_data(payload):
    def s16(o):
        v = payload[o] | (payload[o + 1] << 8)
        return v - 0x10000 if v & 0x8000 else v

    def u16(o):
        return payload[o] | (payload[o + 1] << 8)

    heading = s16(0) / 100.0
    gz = s16(2) / 100.0
    count = u16(8)
    dist = [u16(10 + 2 * i) for i in range(count)]
    x = s16(10 + 2 * count)
    y = s16(12 + 2 * count)
    return heading, gz, dist, x, y


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM10")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--frames", type=int, default=5)
    ap.add_argument("--sectors", type=int, default=24,
                    help="how many angular sectors to summarise (24 = 15 deg)")
    ap.add_argument("--save", default="",
                    help="write the last frame's raw bins to this JSON file")
    args = ap.parse_args()

    try:
        import serial
    except ImportError:
        print("pyserial is missing: pip install pyserial", file=sys.stderr)
        return 2

    ser = serial.Serial(args.port, args.baud, timeout=0.5)
    try:
        ser.reset_input_buffer()
        frames = []
        while len(frames) < args.frames:
            ftype, payload = read_frame(ser)
            if ftype == TYPE_DATA:
                frames.append(parse_data(payload))
    finally:
        ser.close()

    if not frames:
        print("no DATA frames", file=sys.stderr)
        return 2

    heading, gz, dist, x, y = frames[-1]
    n = len(dist)
    print(f"frames {len(frames)} | pose x{x} y{y} heading {heading:.2f} | gz {gz:.2f} dps")
    print(f"bins {n}")

    valid = [(i, d) for i, d in enumerate(dist) if d > 0]
    if not valid:
        print("every bin reports no return")
        return 0

    i_min, d_min = min(valid, key=lambda t: t[1])
    deg = i_min * 360.0 / n
    print(f"closest return: bin {i_min} ({deg:.1f} deg) = {d_min} mm")
    print(f"no-return bins: {n - len(valid)}/{n}")

    step = max(1, n // args.sectors)
    print("\n  bearing    min   max   noret")
    for s in range(0, n, step):
        seg = dist[s:s + step]
        hits = [d for d in seg if d > 0]
        if hits:
            print(f"  {s * 360.0 / n:6.1f}  {min(hits):5d} {max(hits):5d}   {len(seg) - len(hits):3d}")
        else:
            print(f"  {s * 360.0 / n:6.1f}      -     -   {len(seg):3d}")

    win = [d for d in dist if d > 0]
    print(f"\nall returns: median {statistics.median(win):.0f} mm, min {min(win)} mm, max {max(win)} mm")

    if args.save:
        with open(args.save, "w", encoding="utf-8") as f:
            json.dump({"heading": heading, "gz": gz, "x": x, "y": y, "dist": dist}, f)
        print(f"saved {n} bins -> {args.save}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
