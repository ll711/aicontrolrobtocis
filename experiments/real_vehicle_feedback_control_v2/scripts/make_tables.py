#!/usr/bin/env python3
"""Tables for the real-vehicle feedback round from sim/<campaign>/all_runs.csv (+ per-run traces for the
PWM magnitude columns). Failed runs are listed separately in tables/T5_failed_runs.csv (none excluded)."""
from pathlib import Path
import pandas as pd
EXP = Path(__file__).resolve().parent.parent
T = EXP / "tables"; T.mkdir(exist_ok=True)


def pwm_stats(campaign):
    rows = []
    root = EXP / "sim" / campaign
    for summ in root.rglob("summary.csv"):
        rel = summ.parent.relative_to(root).parts
        for f in summ.parent.glob("*.csv"):
            if f.name in ("summary.csv", "routes.csv"):
                continue
            t = pd.read_csv(f, usecols=["left_cmd", "right_cmd", "action", "feasibility_status", "supervisor"])
            a = pd.concat([t.left_cmd.abs(), t.right_cmd.abs()], axis=1).max(axis=1)
            rot = t.action.eq("ROTATE")
            rows.append(dict(group=rel[0], pwm=str(rel[1]), cond=rel[2], scenario=f.stem, max_pwm=int(a.max()),
                             max_pwm_rotate=int(a[rot].max()) if rot.any() else 0,
                             above_nominal_s=float(((a > 45) | (rot & (a > 35))).sum() * 0.05),
                             lift_fallback_s=float(t.feasibility_status.eq(6).sum() * 0.05),
                             pivot_s=float(t.feasibility_status.eq(3).sum() * 0.05),
                             feas_rotations=int(t.supervisor.eq(7).sum())))
    return pd.DataFrame(rows)


def table(campaign):
    df = pd.read_csv(EXP / "sim" / campaign / "all_runs.csv")
    df["pwm"] = df.pwm.astype(str)
    p = pwm_stats(campaign)
    df = df.merge(p, on=["group", "pwm", "cond", "scenario"], how="left")
    g = df.groupby(["cond", "group"], sort=False).agg(
        runs=("success", "size"), passed=("success", "sum"), completion_pct=("success", lambda s: 100 * s.mean()),
        xte_rmse_mm=("xte_rmse_mm", "mean"), xte_max_mm=("xte_max_mm", "max"), overshoot_deg=("turn_overshoot_deg", "mean"),
        overshoot_max_deg=("turn_overshoot_max_deg", "max"), goal_err_mm=("goal_error_mm", "mean"),
        stall_s=("stuck_s", "sum"), stall_safe_stops=("reason", lambda s: int(s.str.contains("motor stall").sum())),
        timeouts=("reason", lambda s: int((s == "timeout").sum())), midstops=("reason", lambda s: int(s.str.contains("before").sum())),
        mode_switches=("state_switches", "sum"), unint_reverse_s=("unintended_reverse_s", "sum"),
        max_pwm=("max_pwm", "max"), max_pwm_rotate=("max_pwm_rotate", "max"), above_nominal_s=("above_nominal_s", "sum"),
        lift_fallback_s=("lift_fallback_s", "sum"), pivot_s=("pivot_s", "sum"), feas_rotations=("feas_rotations", "sum"),
        time_s=("seconds", "sum")).reset_index()
    return df, g


def md(df, path, title):
    with open(path, "w", encoding="utf-8") as f:
        f.write(f"# {title}\n\n")
        cols = list(df.columns)
        f.write("| " + " | ".join(cols) + " |\n|" + "---|" * len(cols) + "\n")
        for r in df.itertuples(index=False):
            f.write("| " + " | ".join(f"{v:.2f}" if isinstance(v, float) else str(v) for v in r) + " |\n")


fails = []
for camp, title in [("main_rv", "T1 rv routes (scenario A/B reconstructions, start-heading, corners, S, crossing, hairpin, reverse)"),
                    ("main_dz", "T2 dead-zone routes of the previous round"),
                    ("main_all", "T3 bench + team routes"),
                    ("whatif_rv", "T4a WHAT-IF stallBoostMax 19 (NOT deployed; requires ladder calibration + approval), rv routes"),
                    ("whatif_all", "T4b WHAT-IF stallBoostMax 19 (NOT deployed), bench + team routes")]:
    df, g = table(camp)
    g.to_csv(T / f"{camp}.csv", index=False, float_format="%.3f")
    md(g, T / f"{camp}.md", title)
    f = df[~df.success.astype(bool)][["group", "cond", "scenario", "reason", "seconds", "goal_error_mm", "max_pwm"]].copy()
    f.insert(0, "campaign", camp); fails.append(f)
F = pd.concat(fails, ignore_index=True)
F.to_csv(T / "T5_failed_runs.csv", index=False, float_format="%.3f")
print("failed runs", len(F))
