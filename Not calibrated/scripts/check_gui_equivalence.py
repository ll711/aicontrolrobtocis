#!/usr/bin/env python3
"""Equivalence check: the Processing GUI copy (simulation/gui, PhysicalEnvironment.java + patched
RobotSimulation/Controller) against the independent headless harness tests/offline_sim/FeedbackRollouts.java
for both twins, both environments and both physical profiles, on the seven routes. Every decision
(50 ms) must agree in time, true pose, estimated pose, motor command and encoder counts.

  python scripts/check_gui_equivalence.py build      # headless compile of the GUI copy
  python scripts/check_gui_equivalence.py check
"""
import json, subprocess, sys
from pathlib import Path
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
GUI = ROOT / "simulation/gui"; BUILD = ROOT / "simulation/build_gui"
ROUTES = ROOT / "odometry_data/route_vertices.csv"
OUT = ROOT / "results/raw/gui_equivalence"
GEOM = {"uncalibrated": (16.0, 90.0), "calibrated": (16.85, 86.888)}
S1130 = {"dz.left.fwd.start": 47, "dz.right.fwd.start": 41}
for w in ("left", "right"):
    S1130.update({f"dz.{w}.pivot.start": 42, f"dz.{w}.pivot.sustain": 27, f"dz.{w}.spin.start": 40,
                  f"dz.{w}.spin.sustain": 30, f"dz.{w}.tailProb": 0})
COLS = ["t_ms", "x_mm", "y_mm", "yaw", "est_x_mm", "est_y_mm", "est_yaw", "left_cmd", "right_cmd", "left_count", "right_count"]


def headless_props(twin, env, profile):
    r, b = GEOM[twin]
    props = {"truth.radius": r, "truth.separation": b, "routes": "team", "team.routes": str(ROUTES)}
    if env == "physical":
        props.update({"est": "counts", "est.radius": r, "est.separation": b, "dz.model": "on", "dz.reverseScale": 0.9,
                      "pert.actuationDelayMs": 50, "pert.leftGain": 1.059})
        if profile == "s1130":
            props.update(S1130)
    return props


def main():
    if sys.argv[1] == "build":
        src = GUI / "tests/offline_sim"
        subprocess.run([sys.executable, str(src / "build_headless_sketch.py"), str(BUILD), str(src / "OfflineRollouts.java"),
                        str(src / "AblationPolicy.java"), str(src / "FeedbackRollouts.java"), str(GUI / "extras/GuiEnvRollouts.java"),
                        str(GUI / "extras/TwinReplayPhysical.java")], check=True)
        return
    rows = []
    for twin in GEOM:
        for env, profile in (("ideal", "data"), ("physical", "data"), ("physical", "s1130")):
            tag = f"{twin}_{env}_{profile}"
            g = OUT / tag / "gui"; h = OUT / tag / "headless"
            subprocess.run(["java", "-cp", str(BUILD), "GuiEnvRollouts", str(ROUTES), twin, env, profile, str(g)], check=True, capture_output=True)
            p = headless_props(twin, env, profile)
            subprocess.run(["java", *[f"-D{k}={v}" for k, v in p.items()], "-cp", str(BUILD), "FeedbackRollouts", "deployed",
                            "calibrated" if env == "physical" else "ideal", str(h)], check=True, capture_output=True)
            sg = pd.read_csv(g / "summary.csv").set_index("scenario"); sh = pd.read_csv(h / "summary.csv").set_index("scenario")
            for name in sg.index:
                a = pd.read_csv(g / f"{name}.csv"); b = pd.read_csv(h / f"{name}.csv")
                n = min(len(a), len(b))
                diff = max(float((a[c][:n] - b[c][:n]).abs().max()) for c in COLS)
                rows.append(dict(config=tag, scenario=name, decisions_gui=len(a), decisions_headless=len(b),
                                 max_abs_difference=diff, success_gui=bool(sg.success[name]), success_headless=bool(sh.success[name]),
                                 seconds_gui=float(sg.seconds[name]), seconds_headless=float(sh.seconds[name]),
                                 identical=len(a) == len(b) and diff <= 1e-6 and sg.success[name] == sh.success[name]))
    df = pd.DataFrame(rows)
    (ROOT / "results/metrics").mkdir(parents=True, exist_ok=True)
    df.to_csv(ROOT / "results/metrics/gui_equivalence.csv", index=False)
    print(df.groupby("config").agg(runs=("identical", "size"), identical=("identical", "sum"), max_diff=("max_abs_difference", "max"),
                                   passes_gui=("success_gui", "sum"), passes_headless=("success_headless", "sum")).to_string())
    if not df.identical.all():
        sys.exit(1)


if __name__ == "__main__":
    main()
