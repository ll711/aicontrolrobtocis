#!/usr/bin/env python3
"""One-at-a-time sensitivity of the dead-zone compensation parameters (GD), 45/35/35,
on the dead-zone scenario routes (data/dz_routes.csv) under six dead-zone models.
The deployed values were fixed from the real-car data before this sweep; the sweep
shows sensitivity, it is not used to fit the validation sets (fresh 2/3, bench, team).
  python sweep_dz.py run [--part i/n] | score"""
import argparse, sys
from concurrent.futures import ThreadPoolExecutor
import pandas as pd
import dz_campaign as dz

DEPLOYED = {"stallCycles": 2, "stallStep": 3, "stallBoostMax": 12, "learnStep": 2, "learnMax": 10, "learnDecay": 40,
            "wheelAbortDecisions": 20, "settleResidualDeg": 15}
OAT = {"stallCycles": [1, 3], "stallStep": [2, 4, 5], "stallBoostMax": [8, 16], "learnStep": [1, 3], "learnMax": [0, 6, 14],
       "learnDecay": [20, 80, 160], "wheelAbortDecisions": [10, 40], "settleResidualDeg": [0, 10, 20]}
CONDS = ["dz_data", "dz_start30", "dz_sus25", "dz_asym", "dz_rev4", "dz_harsh"]
CAMP = "dz_sweep"


def prop(k, v):
    return (f"tree1.fb.{k}" if k == "settleResidualDeg" else f"tree2.dz.{k}"), v


def configs():
    out = {"deployed": dict(DEPLOYED)}
    for k, vals in OAT.items():
        for v in vals:
            out[f"oat_{k}_{v}"] = {**DEPLOYED, k: v}
    return out


def jobs():
    for name, c in configs().items():
        extra = dict(prop(k, v) for k, v in c.items())
        for cond in CONDS:
            yield ("GD", "45", cond, "calibrated", "dz", dz.EXP / "sim" / CAMP / name / "45" / cond / "calibrated", extra)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("phase"); ap.add_argument("--part", default="0/1"); a = ap.parse_args()
    if a.phase == "run":
        i, n = map(int, a.part.split("/")); js = list(jobs()); js = js[len(js) * i // n: len(js) * (i + 1) // n]
        with ThreadPoolExecutor(2) as ex:
            list(ex.map(dz.run_one, js))
        print("jobs", len(js))
    else:
        df = dz.metrics(CAMP)
        df = df.rename(columns={"group": "config"})
        t = dz.table(df, keys=("config",)).reset_index()
        t["J"] = 10 * (t.runs - t.passed) + t.xte_rmse + 0.05 * t.overshoot + 0.02 * t.time_s / 6 + 0.5 * t.toggle_hz + 0.1 * t.stuck_s / 6
        t.sort_values("J").to_csv(dz.EXP / "sim" / CAMP / "sweep_scores.csv", index=False, float_format="%.3f")
        pd.set_option("display.width", 250)
        print(t.sort_values("J")[["config", "runs", "passed", "stuck_s", "xte_rmse", "overshoot", "goal_err", "toggle_hz", "pulses",
                                  "rot_translation_mm", "time_s", "stall_aborts", "midstops", "timeouts", "J"]].round(2).to_string(index=False))
