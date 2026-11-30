#!/usr/bin/env python3
"""Tables (../tables) and figures (../figures) for the dead-zone compensation study."""
import json
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import dz_campaign as dz

EXP = dz.EXP; SIM = EXP / "sim"; TAB = EXP / "tables"; FIG = EXP / "figures"; DATA = EXP / "data"
TAB.mkdir(exist_ok=True); FIG.mkdir(exist_ok=True)
C = {"B": "#f47230", "G": "#257de0", "GD": "#00b894"}
LS = {"B": ":", "G": "--", "GD": "-"}
NAME = {"B": "B direction fix", "G": "G heading feedback", "GD": "G + dead-zone compensation"}
GREY, INK, INK2 = "#9c9c9c", "#191919", "#666666"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": GREY, "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2,
                     "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.6, "axes.spines.top": False,
                     "axes.spines.right": False, "lines.linewidth": 1.8})
COLS = ["passed", "runs", "stuck_events", "stuck_s", "enc_stalls", "xte_rmse", "xte_max", "overshoot", "overshoot_max", "settle_s",
        "switches", "goal_err", "goal_err_max", "toggle_hz", "pulses", "unint_rev_s", "rot_translation_mm", "rot_single_wheel_s",
        "time_s", "timeouts", "midstops", "stall_aborts"]


def md(df, name, nd=2):
    df = df.round(nd); df.to_csv(TAB / f"{name}.csv", index=False)
    s = df.astype(str)
    (TAB / f"{name}.md").write_text("\n".join(["| " + " | ".join(s.columns) + " |", "|" + "---|" * len(s.columns)] +
                                              ["| " + " | ".join(r) + " |" for r in s.values]) + "\n", encoding="utf-8")


def runs(camp, groups=None):
    d = pd.read_csv(SIM / camp / "all_runs.csv")
    return d[d.group.isin(groups)] if groups else d


def save(fig, name):
    fig.tight_layout(); fig.savefig(FIG / name, dpi=150); plt.close(fig); print("wrote", name)


def tables():
    main = pd.concat([runs("base_dz2", ["B", "G"]), runs("dz_v3", ["GD"])])
    md(dz.table(main, keys=("cond", "pwm", "group")).reset_index()[["cond", "pwm", "group"] + COLS], "T2_dz_routes_by_condition")
    md(dz.table(main, keys=("pwm", "group")).reset_index()[["pwm", "group"] + COLS], "T2b_dz_routes_pooled")
    abl = pd.concat([main, runs("dz_ablation")])
    md(dz.table(abl, keys=("pwm", "group")).reset_index()[["pwm", "group"] + COLS], "T6_ablation")
    md(dz.table(runs("dz_all"), keys=("cond", "pwm", "group")).reset_index()[["cond", "pwm", "group"] + COLS], "T3_all_routes_by_condition")
    md(dz.table(runs("dz_all"), keys=("pwm", "group")).reset_index()[["pwm", "group"] + COLS], "T3b_all_routes_pooled")
    for f in ("dz_fresh2", "dz_fresh3"):
        md(dz.table(runs(f), keys=("pwm", "group")).reset_index()[["pwm", "group"] + COLS], f"T4_{f}")
        md(dz.table(runs(f), keys=("cond", "pwm", "group")).reset_index()[["cond", "pwm", "group"] + COLS], f"T4_{f}_by_condition")
    md(dz.table(runs("nodz_regression"), keys=("pwm", "cond", "dyn", "group")).reset_index()[["pwm", "cond", "dyn", "group"] + COLS], "T5_no_deadzone_regression")
    md(dz.table(runs("nodz_regression"), keys=("pwm", "group")).reset_index()[["pwm", "group"] + COLS], "T5b_no_deadzone_pooled")
    md(pd.read_csv(SIM / "dz_sweep/sweep_scores.csv"), "T7_sensitivity_sweep", 3)
    md(pd.read_csv(EXP / "regression/benchmark340/comparison_with_previous_round.csv"), "T8_benchmark340", 3)
    md(pd.read_csv(SIM / "team7_replay/team28_summary.csv"), "T9_team28")
    t7 = pd.read_csv(SIM / "team7_replay/team7_replay.csv")
    md(t7[t7.route.isin(["square", "s_curve", "crossing"]) & (t7.forward_pwm == 80) & (t7.rotate_limit == 60)]
       [["route", "dynamics", "controller", "nearest_path_rmse_mm", "nearest_path_max_mm", "seconds", "unintended_reverse_s", "endpoint_mm", "success"]]
       .sort_values(["route", "dynamics", "controller"]), "T9b_focus_routes_80_60")


def fig_identification():
    s = pd.read_csv(DATA / "start_events.csv"); s = s[s.source == "controldata_20ms"]
    su = pd.read_csv(DATA / "sustain_by_pwm.csv"); sp = pd.read_csv(DATA / "speed_by_pwm.csv")
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.3))
    for k, (w, col) in enumerate([("left", "#257de0"), ("right", "#f47230")]):
        v = s[(s.wheel == w) & s.started].pwm_at_motion.sort_values().to_numpy()
        ax[0].step(v, np.arange(1, len(v) + 1) / len(v) * 100, where="post", color=col, ls="-" if k == 0 else ":", label=f"{w} wheel (n={len(v)})")
        g = su[(su.source == "controldata_20ms") & (su.wheel == w) & (su.direction == "forward") & (su["size"] >= 20)]
        ax[1].plot(g.pwm, 100 * g["sum"] / g["size"], marker="o", color=col, ls="-" if k == 0 else ":", label=f"{w}, forward (controldata)")
        for d, mk in (("forward", "o"), ("reverse", "s")):
            q = sp[(sp.source == "routes_56ms") & (sp.wheel == w) & (sp.direction == d) & (sp["size"] >= 5)]
            ax[2].scatter(q.pwm, q["median"], color=col, marker=mk, s=24, label=f"{w} {d} (route logs)")
        q = sp[(sp.source == "controldata_20ms") & (sp.wheel == w) & (sp["size"] >= 20)]
        ax[2].plot(q.pwm, q["median"], color=col, lw=1, ls="-" if k == 0 else ":", label=f"{w} forward (controldata)")
    ax[0].set_xlabel("PWM at first encoder motion (start from rest)"); ax[0].set_ylabel("cumulative share of starts [%]")
    ax[0].set_title("Start from rest (forward, 20 ms logs)"); ax[0].legend(fontsize=8)
    ax[1].set_xlabel("held PWM while already turning"); ax[1].set_ylabel("still turning next 60 ms [%]"); ax[1].set_ylim(90, 100.5)
    ax[1].set_title("Sustain while turning (forward)"); ax[1].legend(fontsize=8)
    ax[2].set_xlabel("|PWM|"); ax[2].set_ylabel("median wheel speed [mm/s]"); ax[2].set_title("PWM -> wheel speed")
    ax[2].legend(fontsize=7)
    save(fig, "D1_deadzone_identification.png")


def trace(camp, g, pwm, cond, route):
    return pd.read_csv(SIM / camp / g / str(pwm) / cond / "calibrated" / f"team_{route}.csv")


def fig_case(route, cond, name, title, pwm=45, zoom=None):
    src = {"B": "base_dz2", "G": "base_dz2", "GD": "dz_v3"}
    fig = plt.figure(figsize=(14, 8.5)); gs = fig.add_gridspec(3, 2, width_ratios=[1, 1.6])
    axt = fig.add_subplot(gs[:, 0])
    v = pd.read_csv(DATA / "dz_routes.csv"); v = v[v.route == route]
    axt.plot(v.x_mm, v.y_mm, color=GREY, lw=6, alpha=0.35, label="route")
    for k, g in enumerate(["B", "G", "GD"]):
        t = trace(src[g], g, pwm, cond, route)
        s = pd.read_csv(SIM / src[g] / g / str(pwm) / cond / "calibrated" / "summary.csv").set_index("scenario").loc["team_" + route]
        res = "done" if s.success else str(s.reason)[:28]
        axt.plot(t.x_mm, t.y_mm, color=C[g], ls=LS[g], label=f"{NAME[g]}: {s.seconds:.1f} s, {res}")
        a = fig.add_subplot(gs[k, 1])
        a.plot(t.t_ms / 1000, t.left_pwm, color="#257de0", lw=1.2, label="left PWM")
        a.plot(t.t_ms / 1000, t.right_pwm, color="#f47230", lw=1.2, ls=":", label="right PWM")
        st = (t.left_stuck + t.right_stuck).to_numpy() > 0
        a.fill_between(t.t_ms / 1000, -45, 45, where=st, step="mid", color="#ec4647", alpha=0.12, lw=0, label="a driven wheel is stuck")
        a.set_ylabel(f"{g} command [PWM]"); a.set_xlim(0, min(t.t_ms.iloc[-1] / 1000, 30)); a.legend(fontsize=7, loc="upper right")
    a.set_xlabel("time [s]")
    axt.set_aspect("equal"); axt.legend(fontsize=7, loc="best"); axt.set_title(title, fontsize=8)
    if zoom: axt.set_xlim(*zoom[0]); axt.set_ylim(*zoom[1])
    save(fig, name)


def fig_conditions():
    m = pd.concat([runs("base_dz2", ["B", "G"]), runs("dz_v3", ["GD"])])
    order = ["dz_data", "dz_notail", "dz_start26", "dz_start30", "dz_start34", "dz_sus25", "dz_rev4", "dz_asym", "dz_delay", "dz_heavytail", "dz_slowbreak", "dz_harsh"]
    fig, ax = plt.subplots(2, 2, figsize=(14, 7.5), sharey="row")
    for j, pwm in enumerate([45, 80]):
        d = m[m.pwm == pwm]
        comp = d.groupby(["cond", "group"]).success.mean().unstack().reindex(order) * 100
        stuck = d.groupby(["cond", "group"]).stuck_s.sum().unstack().reindex(order)
        x = np.arange(len(order))
        for k, g in enumerate(["B", "G", "GD"]):
            ax[0, j].bar(x + (k - 1) * 0.27, comp[g], width=0.25, color=C[g], label=NAME[g])
            ax[1, j].bar(x + (k - 1) * 0.27, stuck[g] + 0.1, width=0.25, color=C[g])
        ax[0, j].set_title(f"{pwm} PWM, 15 dead-zone scenario routes per bar"); ax[0, j].set_ylabel("completion [%]")
        ax[1, j].set_yscale("log"); ax[1, j].set_ylabel("cumulative stuck wheel time [s] (log)")
        ax[1, j].set_xticks(x); ax[1, j].set_xticklabels(order, rotation=50, fontsize=8); ax[0, j].set_xticks(x); ax[0, j].set_xticklabels([])
    ax[0, 0].legend(fontsize=8)
    save(fig, "D4_conditions_completion_stuck.png")


def fig_ablation():
    t = pd.read_csv(TAB / "T6_ablation.csv")
    order = ["B", "B_dz", "G", "GD", "GD_nolearn", "GD_oldboost", "GD_nosync", "GD_noabort", "GD_noresidual"]
    fig, ax = plt.subplots(1, 4, figsize=(16, 4))
    for a, (col, lab) in zip(ax, [("passed", "completed runs (of 180)"), ("stuck_s", "stuck wheel time [s]"), ("pulses", "1-decision PWM pulses"),
                                   ("rot_translation_mm", "centre travel while ROTATE [mm]")]):
        for k, pwm in enumerate([45, 80]):
            d = t[t.pwm == pwm].set_index("group").reindex(order)
            a.bar(np.arange(len(order)) + (k - 0.5) * 0.4, d[col], width=0.38, color=["#257de0", "#f47230"][k], label=f"{pwm} PWM")
        a.set_xticks(np.arange(len(order))); a.set_xticklabels(order, rotation=60, fontsize=8); a.set_title(lab, fontsize=9)
        if col == "stuck_s": a.set_yscale("log")
    ax[0].legend(fontsize=8)
    save(fig, "D5_ablation.png")


def fig_sensitivity():
    s = pd.read_csv(SIM / "dz_sweep/sweep_scores.csv")
    dep = s[s.config == "deployed"].iloc[0]
    params = {"stallCycles": 2, "stallStep": 3, "stallBoostMax": 12, "learnStep": 2, "learnMax": 10, "learnDecay": 40,
              "wheelAbortDecisions": 20, "settleResidualDeg": 15}
    fig, ax = plt.subplots(2, 4, figsize=(15, 6))
    for a, (p, v0) in zip(ax.flat, params.items()):
        rows = [(v0, dep.passed, dep.toggle_hz, dep.stuck_s)]
        for _, r in s[s.config.str.startswith(f"oat_{p}_")].iterrows():
            rows.append((float(r.config.rsplit("_", 1)[1]), r.passed, r.toggle_hz, r.stuck_s))
        d = pd.DataFrame(rows, columns=["v", "passed", "hz", "stuck"]).sort_values("v")
        a.plot(d.v, d.passed, marker="o", color="#00b894", label="completed (of 90)")
        a.axvline(v0, color=GREY, ls="--", lw=1); a.set_title(p, fontsize=9); a.set_ylim(70, 91)
        for _, r in d.iterrows():
            a.annotate(f"{r.stuck:.0f}s", (r.v, r.passed), textcoords="offset points", xytext=(0, -12), fontsize=7, color=INK2, ha="center")
    ax[0, 0].legend(fontsize=7)
    fig.suptitle("GD one-at-a-time sensitivity, 45/35/35, 15 dead-zone routes x 6 dead-zone models (labels: cumulative stuck time). Dashed: deployed", fontsize=9)
    save(fig, "D6_sensitivity.png")


if __name__ == "__main__":
    tables()
    fig_identification()
    fig_case("dz_final_corner_25", "dz_sus25", "D2_final_corner_stall.png",
             "Last corner 25 mm before the goal\nsustain dead zone 25/27 (assumed), 45/35 (zoom on the corner)", zoom=((140, 225), (-20, 45)))
    fig_case("dz_turn90", "dz_start30", "D3_rotation_single_wheel.png",
             "90 deg corner, start dead zone 30/32 (assumed, inside the data tail), 45/35")
    fig_case("dz_uturn", "dz_data", "D7_rotation_end_pulses.png", "U-turn, data-median dead zone, 45/35: rotation-end PWM pulses")
    fig_conditions(); fig_ablation(); fig_sensitivity()
