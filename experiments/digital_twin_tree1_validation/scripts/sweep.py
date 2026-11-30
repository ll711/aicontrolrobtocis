#!/usr/bin/env python3
"""One-at-a-time parameter sweeps and a small joint grid for the Tree 1 supervisor.

Tuning routes only: the 11 bench TUNE routes + fresh set 1 (28 routes). The 7 team
routes, the 6 other bench routes, fresh set 2 and fresh set 3 are never used here.
Conditions: 'sensor' (encoder odometry) and 'combined' (data-based latency / reverse /
geometry / L-R gain), calibrated motor model, PWM 45/35 and 80/60.

  python sweep.py run   [--only NAME]
  python sweep.py score
"""
import argparse, itertools, sys
from concurrent.futures import ThreadPoolExecutor
import pandas as pd
import dt_campaign as dc

DEPLOYED = dict(gateDeg=40, exitDeg=8, exitRateDegS=30, predictS=0.11, cornerPreviewM=0.03, cornerMinScale=0.6,
                lookaheadTimeS=0.2, lookaheadMaxM=0.04, endZoneM=0.04, endMinScale=0.35, finalMaxDecisions=200)
OAT = dict(gateDeg=[25, 30, 35, 40, 50, 60], exitDeg=[4, 6, 8, 12, 16], exitRateDegS=[15, 30, 60, 1000],
           predictS=[0, 0.05, 0.08, 0.11, 0.15, 0.2], cornerMinScale=[0.3, 0.45, 0.6, 0.8, 1.0],
           cornerPreviewM=[0.015, 0.03, 0.05, 0.08], lookaheadTimeS=[0, 0.1, 0.2, 0.3],
           lookaheadMaxM=[0.03, 0.04, 0.06], endZoneM=[0, 0.02, 0.04, 0.06, 0.08], endMinScale=[0.2, 0.35, 0.5, 0.7])
JOINT = dict(gateDeg=[35, 40, 50], predictS=[0.08, 0.11, 0.15], cornerMinScale=[0.45, 0.6, 0.8])
CAMPAIGN = "sweep"
PWM, CONDS, DYNS, ROUTES = ["45", "80"], ["sensor", "combined"], ["calibrated"], ["bench", "fresh1"]


def configs(only=None):
    out = {"deployed": dict(DEPLOYED)}
    for k, vals in OAT.items():
        for v in vals:
            if v != DEPLOYED[k]:
                out[f"oat_{k}_{v}"] = {**DEPLOYED, k: v}
    for combo in itertools.product(*JOINT.values()):
        c = dict(zip(JOINT, combo))
        out["joint_" + "_".join(f"{k}{v}" for k, v in c.items())] = {**DEPLOYED, **c}
    return {k: v for k, v in out.items() if not only or k.startswith(only)}


def jobs(cfgs):
    for name, c in cfgs.items():
        extra = {f"tree1.fb.{k}": v for k, v in c.items()}
        for p in PWM:
            for cond in CONDS:
                for d in DYNS:
                    for r in ROUTES:
                        yield ("G", p, cond, d, r, dc.EXP / "sim" / CAMPAIGN / name / r / p / cond / d, extra)


def per_config(name):
    cache = dc.EXP / "sim" / CAMPAIGN / name / "runs.csv"
    if not cache.exists():
        dc.metrics(f"{CAMPAIGN}/{name}", save_enriched=False).to_csv(cache, index=False, float_format="%.4f")
    return name


def score(part="0/1", deadline=165):
    import time
    from multiprocessing import Pool
    t0 = time.time()
    root = dc.EXP / "sim" / CAMPAIGN
    names = sorted(p.name for p in root.iterdir() if p.is_dir())
    todo = [n for n in names if not (root / n / "runs.csv").exists()]
    with Pool(2) as pool:
        for _ in pool.imap_unordered(per_config, todo):
            if time.time() - t0 > deadline:
                pool.terminate(); print("partial; rerun score"); return
    rows = []
    for name in names:
        df = pd.read_csv(root / name / "runs.csv")
        df = df[(df.split == "tune") | df.scenario.str.startswith("team_fresh")]
        rows.append(dict(config=name, runs=len(df), fails=int((~df.success).sum()), fails_est=int((~df.success_est).sum()),
                         xte_rmse=df.xte_rmse_mm.mean(), xte_max=df.xte_max_mm.max(), head_rmse=df.heading_rmse_deg.mean(),
                         overshoot=df.turn_overshoot_deg.mean(), time_s=df.seconds.mean(), goal=df.goal_error_mm.mean(),
                         unint_rev=df.unintended_reverse_s.sum(), switches=df.state_switches.mean(),
                         releases=int(df.supervisor_release_decisions.sum())))
    t = pd.DataFrame(rows)
    # Objective (lower is better): completion first, then tracking, time and overshoot.
    t["J"] = 10 * t.fails + t.xte_rmse + 0.2 * t.time_s + 0.05 * t.overshoot + 10 * t.unint_rev
    t.sort_values("J").to_csv(root / "sweep_scores.csv", index=False, float_format="%.4f")
    print(t.sort_values("J").round(3).to_string(index=False))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("phase"); ap.add_argument("--only")
    ap.add_argument("--part", default="0/1", help="i/n: run the i-th of n slices of the job list")
    a = ap.parse_args()
    if a.phase == "run":
        i, n = map(int, a.part.split("/"))
        js = list(jobs(configs(a.only)))
        js = js[len(js) * i // n: len(js) * (i + 1) // n]
        with ThreadPoolExecutor(2) as ex:
            list(ex.map(dc.run_one, js))
        print("jobs", len(js))
    else:
        score()
