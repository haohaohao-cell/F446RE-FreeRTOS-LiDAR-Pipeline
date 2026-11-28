"""Replicate maze_observe_scan()'s voting exactly, and print every vote.

Written 2026-11-28 because the on-board observer called edges WALL that the
operator could see were open, and the firmware log only prints the verdict, not
the evidence.  This mirrors the C loop line for line (angle convention, band,
lateral window, self-filter) so the votes can be inspected offline.

Usage:  py -3 obs_votes.py <scan.json> <pose_heading_deg> <cell_col> <cell_row>
"""
import json
import math
import sys

CELL = 700.0
BAND = 120.0
HALF_W = 0.40 * CELL
SELF = 150.0
MIN_VOTES = 3
START_COL, START_ROW = 1, 5
INITIAL_HEADING = 0            # N
NE = {0: 0.0, 1: 1.0, 2: 0.0, 3: -1.0}     # east component per direction
NN = {0: 1.0, 1: 0.0, 2: -1.0, 3: 0.0}     # north component
NAME = {0: "N", 1: "E", 2: "S", 3: "W"}

path = sys.argv[1]
pose_h = float(sys.argv[2])
col = int(sys.argv[3])
row = int(sys.argv[4])

d = json.load(open(path))
dist = d["dist"]
east = d.get("x", 0)
north = d.get("y", 0)

# pose heading -> map angle of the forward axis (maze.c: forward_deg)
forward_deg = (90.0 - 90.0 * INITIAL_HEADING) + (pose_h - 90.0)
angle_sign = -1.0            # MAZE_LIDAR_CW = 1

cell_mm = CELL
print("pose heading %.2f -> forward_deg %.2f ; car at (%.0f, %.0f) ; cell %d,%d"
      % (pose_h, forward_deg, east, north, col, row))

for dir_idx in (0, 1, 2, 3):
    ne = NE[dir_idx]
    nn = NN[dir_idx]
    te = nn
    tn = -ne
    mx = ((col - START_COL) * cell_mm) + (0.5 * cell_mm * ne)
    my = ((START_ROW - row) * cell_mm) + (0.5 * cell_mm * nn)

    wall = 0
    openv = 0
    wall_bins = []
    open_bins = []
    for b in range(360):
        rng = dist[b]
        if rng > 0 and rng < SELF:
            continue                              # own chassis: no evidence
        angle_deg = forward_deg + angle_sign * b
        a = math.radians(angle_deg)
        dx, dy = math.cos(a), math.sin(a)
        denom = dx * ne + dy * nn
        if abs(denom) < 0.2:
            continue
        t_edge = (((mx - east) * ne) + ((my - north) * nn)) / denom
        if t_edge <= 0:
            continue
        px = east + dx * t_edge
        py = north + dy * t_edge
        lateral = (px - mx) * te + (py - my) * tn
        if abs(lateral) > HALF_W:
            continue
        if rng > 0:
            if rng < t_edge - BAND:
                wall += 1
                wall_bins.append((b, rng))
            elif rng > t_edge + BAND:
                openv += 1
                open_bins.append((b, rng))
            else:
                wall += 1
                wall_bins.append((b, rng))
        elif t_edge <= 2000.0:
            openv += 1
            open_bins.append((b, 0))

    verdict = "UNKNOWN"
    if wall >= MIN_VOTES:
        verdict = "WALL"
    elif openv >= MIN_VOTES and wall == 0:
        verdict = "OPEN"
    print("%s edge mid=(%.0f,%.0f)  wall=%d open=%d  -> %s"
          % (NAME[dir_idx], mx, my, wall, openv, verdict))
    if verdict == "WALL":
        print("    wall votes: %s" % (wall_bins[:12],))
    if verdict == "OPEN":
        print("    open votes: %s" % (open_bins[:12],))
