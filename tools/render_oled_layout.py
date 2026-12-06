"""Render the OLED status card to a PNG, off the hardware.

WHY THIS EXISTS
---------------
The status page is drawn with pixel-level primitives (oled_draw_rect /
oled_fill_rect / oled_show_text_scaled), which is great for the person looking
at the car and useless for reviewing a diff: you cannot see a 128x64 framebuffer
in a code review, and the panel is usually on the robot while you are editing.

So this script re-implements those three calls in ~40 lines of Python and writes
what the panel would show.  It is a LAYOUT checker, not a second driver:

    python tools\\render_oled_layout.py            -> tools\\oled_layout.png
    python tools\\render_oled_layout.py out.png

It reads the real font table from Core/Src/oled_font.c, so the glyphs are the
ones on the car.  The drawing calls at the bottom of this file mirror
status_page_card() in Core/Src/app_rtos.c - if you change the layout there,
change it here too (that duplication is the price of not linking HAL code into
a host script; keep them next to each other in your head).

No pyserial, no HAL, no board: PIL only.
"""

import re
import sys
from pathlib import Path

from PIL import Image

ROOT = Path(__file__).resolve().parent.parent
FONT_C = ROOT / "Core" / "Src" / "oled_font.c"

W, H = 128, 64
FIRST = 0x20


def load_font():
    src = FONT_C.read_text(encoding="utf-8")
    rows = re.findall(r"\{\s*((?:0x[0-9A-Fa-f]{2}\s*,\s*){6})\}", src)
    glyphs = [[int(x, 16) for x in re.findall(r"0x([0-9A-Fa-f]{2})", r)] for r in rows]
    if len(glyphs) != 95:
        raise SystemExit("expected 95 glyphs in %s, found %d" % (FONT_C, len(glyphs)))
    return glyphs


class Panel:
    def __init__(self, glyphs):
        self.glyphs = glyphs
        self.fb = [[0] * W for _ in range(H)]

    def px(self, x, y):
        if 0 <= x < W and 0 <= y < H:
            self.fb[int(y)][int(x)] = 1

    def fill_rect(self, x, y, w, h):
        for yy in range(int(y), min(int(y) + int(h), H)):
            for xx in range(int(x), min(int(x) + int(w), W)):
                self.px(xx, yy)

    def draw_rect(self, x, y, w, h):
        self.fill_rect(x, y, w, 1)
        self.fill_rect(x, y + h - 1, w, 1)
        self.fill_rect(x, y, 1, h)
        self.fill_rect(x + w - 1, y, 1, h)

    def text(self, x, y, s, scale=1):
        for ch in s:
            o = ord(ch) - FIRST
            if o < 0 or o >= 95:
                o = ord("?") - FIRST
            for ci in range(6):
                col = self.glyphs[o][ci]
                for ri in range(8):
                    if col & (1 << ri):
                        for dy in range(scale):
                            for dx in range(scale):
                                self.px(x + ci * scale + dx, y + ri * scale + dy)
            x += 6 * scale

    def save(self, path, zoom=6):
        img = Image.new("1", (W, H), 0)
        for y in range(H):
            for x in range(W):
                img.putpixel((x, y), self.fb[y][x])
        img.resize((W * zoom, H * zoom), Image.NEAREST).save(path)


def draw_status_card(p):
    """Mirror of status_page_card() in Core/Src/app_rtos.c (sample values)."""

    p.draw_rect(0, 0, 128, 64)
    p.text(6, 0, "NAV", 2)
    p.text(56, 4, ">CFG", 1)
    p.text(110, 0, "D", 2)                       # maze state letter
    p.fill_rect(6, 17, 116, 1)
    p.text(6, 19, "X  2746 Y  2790", 1)
    p.text(6, 28, "H    90 QP   0", 1)
    p.text(6, 37, "MAP 5x5 700mm", 1)
    p.text(6, 46, "I2C 556/0 GYRO", 1)
    p.text(4, 55, "OK=GO SEL=STOP ^HOME", 1)


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "tools" / "oled_layout.png"
    panel = Panel(load_font())
    draw_status_card(panel)
    panel.save(out)
    print("wrote %s (%dx%d)" % (out, W, H))


if __name__ == "__main__":
    main()
