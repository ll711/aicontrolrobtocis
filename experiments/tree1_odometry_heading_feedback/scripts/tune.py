#!/usr/bin/env python3
"""Coordinate-wise tuning of the heading-feedback parameters on the TUNING routes only.

Objective (fixed before tuning, lower is better), averaged over PWM 45/35 and 80/60 and
the three distinct dynamics ideal / calibrated / deadzone_harsh:
    J = 10 * (failures + safety releases) + mean nearest-segment RMS [mm] + 0.05 * mean time [s] + 0.05 * mean corner overshoot [deg]
A safety release (a held rotation that did not settle within the decision cap) counts like a failure.
The predict horizon is restricted to the 0.05-0.11 s range supported by the measured
command->yaw-rate latency (HEADING_RESPONSE_ANALYSIS.md). Validation routes are never scored here.
"""
import json, os, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import pandas as pd
sys.path.insert(0, str(Path(__file__).parent))
import sim_campaign as sc

os.environ["T1_ROUTES"] = "bench"
DYNS = ["ideal", "calibrated", "deadzone_harsh"]
BEST = {"tree1.fb.gateDeg": 40, "tree1.fb.exitDeg": 8, "tree1.fb.exitRateDegS": 30, "tree1.fb.predictS": 0.08,
        "tree1.fb.cornerPreviewM": 0.04, "tree1.fb.cornerMinScale": 0.6, "tree1.fb.lookaheadTimeS": 0.15,
        "tree1.fb.lookaheadMaxM": 0.04}
GRID = [
    {"tree1.fb.gateDeg": [25, 30, 40, 50, 60]},
    {"tree1.fb.exitDeg": [4, 8, 12], "tree1.fb.exitRateDegS": [15, 30, 60]},
    {"tree1.fb.predictS": [0.0, 0.05, 0.08, 0.11]},
    {"tree1.fb.cornerMinScale": [1.0, 0.8, 0.6, 0.45], "tree1.fb.cornerPreviewM": [0.03, 0.04, 0.06]},
    {"tree1.fb.lookaheadTimeS": [0.0, 0.1, 0.15, 0.2], "tree1.fb.lookaheadMaxM": [0.03, 0.04]},
]
LOG = sc.EXP / "sim" / "tuning"


def key(cfg):
    return "_".join(f"{k.split('.')[-1]}{v}" for k, v in sorted(cfg.items()))


def score(cfg):
    name = key(cfg)
    root = LOG / name
    done = root / "score.json"
    if done.exists():
        out = json.loads(done.read_text())
        out["J"] = 10 * (out["fails"] + out["releases"]) + out["rms"] + 0.05 * out["time"] + 0.05 * out["overshoot"]
        return out
    jobs = [("G", p, "nominal", d, root / "G" / p / "nominal" / d, {k: str(v) for k, v in cfg.items()})
            for p in ("45", "80") for d in DYNS]
    for j in jobs:
        sc.run_one(j)
    rows = []
    for j in jobs:
        f = j[4]; s = pd.read_csv(f / "summary.csv"); r = pd.read_csv(f / "routes.csv")
        for rec in s.to_dict("records"):
            if rec["scenario"] not in sc.TUNE:
                continue
            tr = pd.read_csv(f / f"{rec['scenario']}.csv")
            m = sc.run_metrics(tr, r[r.scenario == rec["scenario"]][["x_mm", "y_mm"]].to_numpy(), rec, sc.is_reverse(rec["scenario"]))
            rows.append(dict(pwm=j[1], dyn=j[3], **rec, **m))
    df = pd.DataFrame(rows)
    fails = int((~df.success).sum())
    out = dict(config=cfg, fails=fails, rms=df.nearest_rms_mm.mean(), time=df.seconds.mean(),
               overshoot=df.overshoot_mean_deg.mean(), heading_rmse=df.heading_rmse_deg.mean(),
               switches=int(df.action_switches.sum()), stalls=int(df.stall_events.sum()),
               releases=int(df.supervisor_release_decisions.sum()), runs=len(df))
    out["J"] = 10 * (fails + out["releases"]) + out["rms"] + 0.05 * out["time"] + 0.05 * out["overshoot"]
    root.mkdir(parents=True, exist_ok=True)
    done.write_text(json.dumps(out, default=float))
    return out


def main():
    stage = int(sys.argv[1]) if len(sys.argv) > 1 else -1
    best = dict(BEST)
    state = LOG / "best.json"
    if state.exists():
        best = json.loads(state.read_text())["best"]
    stages = range(len(GRID)) if stage < 0 else [stage]
    for st in stages:
        grid = GRID[st]
        keys = list(grid)
        combos = [{}]
        for k in keys:
            combos = [dict(c, **{k: v}) for c in combos for v in grid[k]]
        cfgs = [dict(best, **c) for c in combos]
        with ThreadPoolExecutor(max(1, (os.cpu_count() or 2) // 2)) as ex:
            res = list(ex.map(score, cfgs))
        res.sort(key=lambda r: r["J"])
        print(f"stage {st}: " + " | ".join(f"{ {k.split('.')[-1]: r['config'][k] for k in keys} } J={r['J']:.3f} fails={r['fails']} rms={r['rms']:.2f} t={r['time']:.1f} os={r['overshoot']:.1f} rel={r['releases']}" for r in res))
        best = res[0]["config"]
        hist = json.loads(state.read_text())["history"] if state.exists() else []
        hist.append(dict(stage=st, ranking=[dict(r) for r in res]))
        state.write_text(json.dumps(dict(best=best, history=hist), indent=1, default=float))
    print("best", best)


if __name__ == "__main__":
    main()
