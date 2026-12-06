#!/usr/bin/env python3
"""Compare the C occupancy grid with the course reference simulation.

The plan (Docs/AMR_Project_Plan_CN.md WP1) accepts the OGM only when "the same
data produces the same picture" as the Python reference.  This script closes
that loop:

    tools\\host_tests\\ogm_dump.exe build\\ogm_compare
    python tools\\host_tests\\ref_ogm_compare.py build\\ogm_compare

It replays the exact rays the C code used (ogm_box_scan.csv) through
`embedded_algorithm.update_ogm()` at the same 5 cm resolution / same log-odds
parameters, then diffs the occupied sets and writes a side-by-side PNG.

The reference lives in the course materials, OUTSIDE this repository, so this
script is not part of run_tests.cmd.  Pass --ref to point at it.

Known, expected difference: the reference treats the longest range in a scan as
"no echo" (`hit = dist < max(range) - margin`).  Our C LiDAR reports no-echo as
0 mm, so every real return is a hit.  On this synthetic box that costs the four
farthest rays; the mismatch is reported, not hidden.
"""
import argparse
import importlib.util
import os
import sys

import numpy as np

DEFAULT_REF = r"D:\嵌入式小车\course_materials\amr_sim\EBU6475_AMR_Python"
RES_M = 0.05
MIN_M = -2.0
MAX_M = 2.0
L_OCC, L_FREE, L_MIN, L_MAX = 0.85, -0.4, -4.0, 4.0
P_OCC = 0.65
P_FREE = 0.35


def load_reference(ref_dir):
    path = os.path.join(ref_dir, "embedded_algorithm.py")
    if not os.path.isfile(path):
        return None
    spec = importlib.util.spec_from_file_location("embedded_algorithm", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def read_pgm(path):
    with open(path, "r", encoding="ascii") as f:
        tokens = []
        for line in f:
            line = line.split("#", 1)[0]
            tokens.extend(line.split())
    assert tokens[0] == "P2", tokens[0]
    w, h, mx = int(tokens[1]), int(tokens[2]), int(tokens[3])
    vals = np.array([int(t) for t in tokens[4:4 + w * h]], dtype=np.int16)
    assert vals.size == w * h, (vals.size, w, h)
    return vals.reshape(h, w)


def read_scan(path):
    angles, ranges = [], []
    with open(path, "r", encoding="ascii") as f:
        next(f)
        for line in f:
            a, d = line.strip().split(",")
            angles.append(float(a) * np.pi / 180.0)
            ranges.append(float(d) / 1000.0)   # the reference works in metres
    return angles, ranges


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out_dir", help="directory written by ogm_dump")
    ap.add_argument("--ref", default=DEFAULT_REF)
    args = ap.parse_args()

    mod = load_reference(args.ref)
    if mod is None:
        print(f"SKIP: reference simulation not found at {args.ref}")
        return 0

    c_pgm = os.path.join(args.out_dir, "ogm_box_c.pgm")
    c_csv = os.path.join(args.out_dir, "ogm_box_scan.csv")
    for p in (c_pgm, c_csv):
        if not os.path.isfile(p):
            print(f"missing {p}; run ogm_dump first")
            return 2

    # The PGM is written north-up (image row 0 = the highest y), while the
    # reference grid's row 0 is miny (south).  Flip one of them before diffing.
    c_grid = np.flipud(read_pgm(c_pgm))
    angles, ranges = read_scan(c_csv)

    cfg = {
        "xyreso_m": RES_M,
        "size_eps": 1e-9,
        "l_occ": L_OCC,
        "l_free": L_FREE,
        "l_min": L_MIN,
        "l_max": L_MAX,
        "hit_margin_m": 0.001,
    }
    ogm = mod.create_ogm(cfg, MIN_M, MIN_M, MAX_M, MAX_M)
    pose = {"x": 0.0, "y": 0.0, "theta": 0.0}
    scan = {"angles": angles, "ranges": ranges}
    mod.update_ogm(ogm, scan, pose)
    mod.update_ogm(ogm, scan, pose)

    ref = ogm["grid"]                       # float log-odds, shape (rows, cols)
    ref_occ = ref >= np.log(P_OCC / (1.0 - P_OCC))
    ref_free = ref <= np.log(P_FREE / (1.0 - P_FREE))

    # Our PGM: 205 unknown, 254 free, 0 occupied.  c_occ/c_free are now in the
    # reference's south-up row order.
    c_occ = c_grid == 0
    c_free = c_grid == 254

    total = c_grid.size
    only_c = int(np.count_nonzero(c_occ & ~ref_occ))
    only_ref = int(np.count_nonzero(ref_occ & ~c_occ))
    both = int(np.count_nonzero(c_occ & ref_occ))
    free_only_c = int(np.count_nonzero(c_free & ~ref_free))
    free_only_ref = int(np.count_nonzero(ref_free & ~c_free))

    def dilate(mask):
        """3x3 dilation: everything within one cell of the mask."""
        out = mask.copy()
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                out |= np.roll(np.roll(mask, dy, axis=0), dx, axis=1)
        return out

    ref_d = dilate(ref_occ)
    c_d = dilate(c_occ)
    c_outside = int(np.count_nonzero(c_occ & ~ref_d))
    ref_outside = int(np.count_nonzero(ref_occ & ~c_d))

    print(f"grid {c_grid.shape[0]}x{c_grid.shape[1]} = {total} cells")
    print(f"occupied: C={int(c_occ.sum())} ref={int(ref_occ.sum())} both={both} "
          f"only_C={only_c} only_ref={only_ref}")
    print(f"free    : C={int(c_free.sum())} ref={int(ref_free.sum())} "
          f"only_C={free_only_c} only_ref={free_only_ref}")
    print(f"exact occupied mismatch {only_c + only_ref}/{total} = "
          f"{100.0 * (only_c + only_ref) / total:.2f}%")
    # The acceptance in the plan is "synthetic scan vs truth <= 1 cell", so the
    # number that matters is how much of each map is NOT within one cell of the
    # other.  The exact mismatch above is dominated by a half-cell boundary
    # convention: a hit exactly on x=1750 is cell 74 in float maths
    # (74.999999...) and cell 75 in our integer maths.  Both are "the wall".
    print(f"outside 1 cell: C={c_outside} ref={ref_outside} "
          f"({100.0 * (c_outside + ref_outside) / total:.3f}% of the grid)")

    # Side-by-side PNG, if Pillow is available.  Unknown grey, free white,
    # occupied black; differences in red (only C) / blue (only ref).
    try:
        from PIL import Image

        def colour(occ, free):
            img = np.zeros((occ.shape[0], occ.shape[1], 3), dtype=np.uint8)
            img[:, :] = (128, 128, 128)
            img[free] = (255, 255, 255)
            img[occ] = (0, 0, 0)
            return img

        a = colour(c_occ, c_free)
        b = colour(ref_occ, ref_free)
        d = colour(c_occ & ref_occ, c_free & ref_free)
        d[c_occ & ~ref_occ] = (220, 30, 30)
        d[ref_occ & ~c_occ] = (30, 60, 220)
        gap = np.full((a.shape[0], 4, 3), 255, dtype=np.uint8)
        row = np.concatenate([a, gap, b, gap, d], axis=1)
        zoom = 4
        row = np.repeat(np.repeat(row, zoom, axis=0), zoom, axis=1)
        out = os.path.join(args.out_dir, "ogm_box_compare.png")
        Image.fromarray(row).save(out)
        print(f"wrote {out}")
    except ImportError:
        print("Pillow not available; PNG not written")

    # Acceptance: "<= 1 cell" means neither map may have a wall cell that the
    # other map does not have within one cell of it.  A handful of cells is the
    # reference's max-range quirk and is reported.
    return 0 if (c_outside + ref_outside) <= total // 200 else 1


if __name__ == "__main__":
    sys.exit(main())
