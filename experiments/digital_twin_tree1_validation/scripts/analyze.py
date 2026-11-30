#!/usr/bin/env python3
"""Builds every report table (CSV + Markdown) from the final campaigns.
Reads ../sim/final_*, ../sim/sweep, ../sim/team7_replay, ../regression/benchmark340.
Writes ../tables/*.csv and ../tables/*.md."""
from pathlib import Path
import numpy as np
import pandas as pd
import dt_campaign as dc

EXP = dc.EXP
SIM = EXP / "sim"
TAB = EXP / "tables"; TAB.mkdir(exist_ok=True)
COLS = dict(passed="passed", runs="runs", completion_pct="completion %", xte_rmse="CTE RMSE mm", xte_prog_rmse="CTE RMSE (progress) mm",
            xte_max="max lateral mm", head_rmse="heading RMSE deg", head_max="max heading err deg", overshoot="overshoot mean deg",
            overshoot_max="overshoot max deg", settle_s="turn settle s", unint_rev_s="unintended reverse s", time_s="total time s",
            goal_err="end error mm", remaining="remaining path mm", stalls="stall events", switches="state switches",
            step_ms="compute ms/decision", step_ms_max="compute ms max")


def md(df, name, floatfmt=2):
    df.round(floatfmt).to_csv(TAB / f"{name}.csv", index=False)
    d = df.round(floatfmt).astype(str)
    lines = ["| " + " | ".join(d.columns) + " |", "|" + "---|" * len(d.columns)]
    lines += ["| " + " | ".join(r) + " |" for r in d.values]
    (TAB / f"{name}.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return df


def group_table(df, keys):
    t = dc.table(df, keys=keys).reset_index()
    return t.rename(columns=COLS)


def main():
    m = pd.read_csv(SIM / "final_main/all_runs.csv")
    base = m[m.dyn.isin(["ideal", "calibrated"])]
    # T1: all groups, encoder-odometry controller (sensor), per PWM and motor model
    md(group_table(base[base.cond == "sensor"], ("pwm", "dyn", "group")), "T1_main_sensor")
    md(group_table(base[base.cond == "truth"], ("pwm", "dyn", "group")), "T1b_main_truth")
    md(group_table(base[base.cond == "sensor"], ("pwm", "group")), "T1c_main_sensor_pooled")
    md(group_table(m[m.dyn.str.startswith("deadzone")], ("dyn", "pwm", "group")), "T7_deadzone")
    # T2: per-route (team routes) sensor runs
    t = base[(base.cond == "sensor") & base.scenario.str.startswith("team_")]
    p = t.pivot_table(index=["scenario", "pwm", "dyn"], columns="group",
                      values=["xte_rmse_mm", "seconds"], aggfunc="mean").round(2)
    p.columns = [f"{a}_{b}" for a, b in p.columns]
    md(p.reset_index(), "T2_team_routes_sensor")
    # T2b: team replay through Controller_c (definitions of team_28.csv)
    tr = pd.read_csv(SIM / "team7_replay/team7_replay.csv")
    md(tr.pivot_table(index=["route", "forward_pwm", "rotate_limit", "dynamics"], columns="controller",
                      values=["nearest_path_rmse_mm", "seconds", "success"], aggfunc="first").pipe(
        lambda x: x.set_axis([f"{a}_{b}" for a, b in x.columns], axis=1)).reset_index(), "T2b_team28_replay")
    g = tr.groupby(["controller", "forward_pwm", "rotate_limit", "dynamics"]).agg(
        passed=("success", "sum"), runs=("success", "size"), rmse=("nearest_path_rmse_mm", "mean"),
        max_lat=("nearest_path_max_mm", "max"), time_s=("seconds", "sum"), unint_rev_s=("unintended_reverse_s", "sum"),
        end_err=("endpoint_mm", "mean")).reset_index()
    md(g, "T2c_team28_summary")
    focus = tr[tr.route.isin(["square", "s_curve", "crossing"]) & (tr.forward_pwm == 80) & (tr.rotate_limit == 60) & (tr.dynamics == "ideal")]
    md(focus[["route", "controller", "nearest_path_rmse_mm", "nearest_path_max_mm", "seconds", "unintended_reverse_s", "endpoint_mm", "success"]]
       .sort_values(["route", "controller"]), "T2d_focus_80_60_ideal")
    # T3: turn phases
    tu = pd.read_csv(SIM / "final_main/all_turns.csv")
    tu = tu[(tu.cond == "sensor") & tu.dyn.isin(["ideal", "calibrated"])]
    ph = tu.groupby(["pwm", "dyn", "group"]).agg(
        corners=("vertex", "size"), pre_speed_ratio=("pre_speed_ratio", "mean"), pre_rotate=("pre_rotate", "sum"),
        turn_time_s=("turn_time_s", "mean"), incomplete=("turn_completed", lambda s: int((~s.astype(bool)).sum())),
        overshoot_deg=("overshoot_deg", "mean"), overshoot_max=("overshoot_deg", "max"), dir_flips=("dir_flips", "sum"),
        stall_samples=("turn_stall_samples", "sum"), forward_entry_err_deg=("forward_entry_err_deg", "mean"),
        post_residual_rms_deg=("post_residual_rms_deg", "mean"), post_oscillations=("post_osc", "sum"),
        post_correction_frac=("post_correction_frac", "mean"), post_low_base=("post_low_base_samples", "sum")).reset_index()
    md(ph, "T3_turn_phases")
    # T4: ablation
    a = pd.read_csv(SIM / "final_ablation/all_runs.csv")
    r = pd.read_csv(SIM / "final_robust/all_runs.csv")
    ab = pd.concat([base[(base.cond == "sensor") & base.group.isin(list("ABCDEFG") + ["G1"])],
                    r[(r.cond == "combined") & r.group.isin(["B", "G", "G1"])], a])
    md(group_table(ab, ("cond", "pwm", "group")), "T4_ablation")
    # T5: robustness
    md(group_table(r, ("cond", "pwm", "group")), "T5_robustness")
    rp = r.pivot_table(index="cond", columns=["pwm", "group"], values=["success", "success_est"], aggfunc="sum")
    rp.columns = [f"{a}_{b}_{c}" for a, b, c in rp.columns]
    md(rp.reset_index(), "T5b_robust_completion")
    # T6: untouched validation routes
    for s in ("fresh2", "fresh3"):
        f = pd.read_csv(SIM / f"final_{s}/all_runs.csv")
        md(group_table(f, ("pwm", "cond", "group")), f"T6_{s}")
    # T8: sweep
    sw = pd.read_csv(SIM / "sweep/sweep_scores.csv")
    md(sw, "T8_sweep_scores", 3)
    # T9: benchmark 340
    b = pd.read_csv(EXP / "regression/benchmark340/controller_summary.csv")
    md(b, "T9_benchmark340")
    print("tables written to", TAB)


if __name__ == "__main__":
    main()
