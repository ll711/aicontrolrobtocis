#!/usr/bin/env python3
"""Compare two FeedbackRollouts output folders ignoring the wall-clock timing columns
(step_us, step_us_mean, step_us_max). Usage: compare_traces.py DIR_A DIR_B"""
import sys
from pathlib import Path
import pandas as pd
a, b = Path(sys.argv[1]), Path(sys.argv[2])
TIMING = {"step_us", "step_us_mean", "step_us_max"}
bad = 0; n = 0
for f in sorted(a.glob("*.csv")):
    g = b / f.name
    x = pd.read_csv(f); y = pd.read_csv(g)
    cols = [c for c in x.columns if c not in TIMING]
    n += 1
    if list(x.columns) != list(y.columns) or len(x) != len(y) or not x[cols].equals(y[cols]):
        bad += 1; print("DIFF", f.name)
print(f"compared {n} files, {bad} differ")
sys.exit(1 if bad else 0)
