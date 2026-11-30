#!/usr/bin/env python3
"""Replay the team's 7 validation routes through the real DigitalTwin Controller_c
(DigitalTwin/Controller.pde, the same path as the GUI and TCP mode), using the team's own
Path_Reproduction_方向修正/validation/UserRouteReplay.java and route_vertices.csv unchanged.

Controllers: A = original Tree 1 (127c76f sources), B = direction fix (feedback off),
G1 = previous round's supervisor, G = latest supervisor. PWM combinations of team_28.csv
(45/35, 60/45, 80/45, 80/60) and the ideal / calibrated motor models.
Metrics use the definitions of team_28.csv (nearest-path RMSE over the 50 ms samples,
first action to STOP, end error, reverse seconds) so B reproduces the team's 'fixed'
columns exactly. The controller here reads the simulated pose like the team baseline.

  python team_replay.py run | metrics
"""
import math, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
REPO = EXP.parents[1]
VAL = REPO / "Path_Reproduction_方向修正/validation"
SK = Path(os.environ.get("T1_SKETCHES", str(Path.home() / "work/t1/sk")))
OUT = EXP / "sim/team7_replay"
CTRL = {"A": ("base127", []), "B": ("head", ["-Dtree1.feedback=false"]), "G1": ("headv1", []), "G": ("head", [])}
COMBOS = [(45, 35), (60, 45), (80, 45), (80, 60)]
DYNS = ["ideal", "calibrated"]


def run_one(job):
    c, (f, t), dyn = job
    sk, props = CTRL[c]
    out = OUT / c / f"{f}_{t}" / dyn
    out.mkdir(parents=True, exist_ok=True)
    r = subprocess.run(["java", *props, "-cp", str(SK / sk), "UserRouteReplay", str(VAL / "route_vertices.csv"), str(out), str(f), str(t), dyn],
                       capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(r.stderr[-2000:])


def seg_dist(p, v):
    best = np.full(len(p), np.inf)
    for a, b in zip(v[:-1], v[1:]):
        ab = b - a
        if ab @ ab < 1e-18:
            best = np.minimum(best, np.hypot(*(p - a).T)); continue
        t = np.clip(((p - a) @ ab) / (ab @ ab), 0, 1)
        best = np.minimum(best, np.hypot(*(p - (a + t[:, None] * ab)).T))
    return best


def metrics():
    routes = pd.read_csv(VAL / "route_vertices.csv")
    rows = []
    for c in CTRL:
        for f, t in COMBOS:
            for dyn in DYNS:
                d = OUT / c / f"{f}_{t}" / dyn
                for name, g in routes.groupby("route", sort=False):
                    tr = pd.read_csv(d / f"{name}.csv")
                    v = g[["x_mm", "y_mm"]].to_numpy(float)
                    near = seg_dist(tr[["x_mm", "y_mm"]].to_numpy(), v)
                    end = tr.iloc[-1]
                    rows.append(dict(controller=c, forward_pwm=f, rotate_limit=t, dynamics=dyn, route=name,
                                     terminal=bool(end.terminal), seconds=(tr.t_ms.iloc[-1] - tr.t_ms.iloc[0]) / 1000.0,
                                     reverse_s=float((tr.tree1_action == "REVERSE").sum() * 0.05),
                                     endpoint_mm=float(math.hypot(end.x_mm - v[-1][0], end.y_mm - v[-1][1])),
                                     end_heading_deg=math.degrees(math.atan2(math.sin(end.yaw_rad), math.cos(end.yaw_rad))),
                                     nearest_path_rmse_mm=float(np.sqrt(np.mean(near ** 2))), nearest_path_max_mm=float(near.max()),
                                     rotate_s=float((tr.tree1_action == "ROTATE").sum() * 0.05)))
    df = pd.DataFrame(rows)
    df["success"] = df.terminal & (df.endpoint_mm <= 5.0)
    df["unintended_reverse_s"] = np.where(df.route == "reverse", 0.0, df.reverse_s)
    df.to_csv(OUT / "team7_replay.csv", index=False, float_format="%.5f")
    # Reproduction check against the team's own table (direction fix = 'fixed' columns).
    ref = pd.read_csv(VAL / "team_28.csv")
    b = df[df.controller == "B"].merge(ref, left_on=["route", "forward_pwm", "rotate_limit", "dynamics"],
                                       right_on=["route", "forward_pwm", "rotate_limit", "dynamics"])
    a = df[df.controller == "A"].merge(ref, on=["route", "forward_pwm", "rotate_limit", "dynamics"])
    chk = dict(B_rows=len(b), B_rmse_maxdiff=float((b.nearest_path_rmse_mm - b.fixed_nearest_path_rmse_mm).abs().max()),
               B_time_maxdiff=float((b.seconds - b.fixed_seconds).abs().max()),
               A_rows=len(a), A_rmse_maxdiff=float((a.nearest_path_rmse_mm - a.baseline_nearest_path_rmse_mm).abs().max()),
               A_time_maxdiff=float((a.seconds - a.baseline_seconds).abs().max()))
    pd.Series(chk).to_csv(OUT / "reproduction_check.csv")
    print(chk)
    return df


if __name__ == "__main__":
    if sys.argv[1] == "run":
        jobs = [(c, ft, d) for c in CTRL for ft in COMBOS for d in DYNS]
        with ThreadPoolExecutor(2) as ex:
            list(ex.map(run_one, jobs))
        print("runs", len(jobs))
    else:
        df = metrics()
        foc = df[df.route.isin(["square", "s_curve", "crossing"]) & (df.dynamics == "ideal")]
        print(foc.pivot_table(index=["route", "forward_pwm", "rotate_limit"], columns="controller",
                              values=["nearest_path_rmse_mm", "seconds"]).round(2).to_string())
