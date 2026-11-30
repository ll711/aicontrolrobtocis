#!/usr/bin/env python3
"""Generate FRESH validation routes. Usage: make_fresh_routes.py OUT.csv [SEED]
Seed 20261130 = fresh set 1 (generated after debugging fix 3; fix 5 was later found partly on it).
Seed 20261201 = fresh set 2, generated after the code was frozen: the final untouched check.

24 random forward polylines and 4 reverse-start lines, fixed seed 20261130.
Vertices in mm, robot starts at (0, 0) with yaw 0 (FeedbackRollouts convention).
"""
import math, random, sys
from pathlib import Path

rng = random.Random(int(sys.argv[2]) if len(sys.argv) > 2 else 20261130)
rows = ["route,x_mm,y_mm"]
for k in range(24):
    n = rng.randint(3, 6)
    heading = math.radians(rng.uniform(-100, 100))   # initial heading error up to 100 deg
    x = y = total = 0.0
    pts = [(0.0, 0.0)]
    for i in range(n - 1):
        length = rng.uniform(60, 220)
        if total + length > 1100:
            break
        if i:
            heading += math.radians(rng.choice([-1, 1]) * rng.uniform(15, 150))
        x += length * math.cos(heading); y += length * math.sin(heading); total += length
        pts.append((x, y))
    rows += [f"fresh_{k:02d},{px:.3f},{py:.3f}" for px, py in pts]
for k in range(4):
    angle = math.radians(180 + rng.uniform(-60, 60))   # starts behind the robot: reverse run
    length = rng.uniform(150, 300)
    rows += [f"fresh_rev_{k},0.000,0.000", f"fresh_rev_{k},{length * math.cos(angle):.3f},{length * math.sin(angle):.3f}"]
Path(sys.argv[1]).write_text("\n".join(rows) + "\n", encoding="utf-8")
print(len(rows) - 1, "vertices")
