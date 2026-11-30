#!/usr/bin/env python3
"""Figures for the Digital Twin Tree 1 validation (reads ../sim and ../tables, writes ../figures)."""
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

EXP = Path(__file__).resolve().parents[1]
SIM, TAB, FIG = EXP / "sim", EXP / "tables", EXP / "figures"
FIG.mkdir(exist_ok=True)
# Reference palette, fixed slot order; identity is also carried by line style and labels.
C = {"A": "#257de0", "B": "#f47230", "G": "#00b894", "G1": "#f2a600"}
LS = {"A": "--", "B": ":", "G": "-", "G1": "-."}
NAME = {"A": "A original Tree1", "B": "B direction fix", "G1": "G1 previous supervisor", "G": "G latest supervisor"}
GREY, INK, INK2 = "#9c9c9c", "#191919", "#666666"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": GREY, "axes.labelcolor": INK, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.6,
                     "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 1.8})
ROUTES = pd.read_csv(EXP.parents[1] / "Path_Reproduction_方向修正/validation/route_vertices.csv")


def save(fig, name):
    fig.tight_layout(); fig.savefig(FIG / name, dpi=150); plt.close(fig); print("wrote", name)


def trace(group, pwm, cond, dyn, route, camp="final_main"):
    return pd.read_csv(SIM / camp / group / str(pwm) / cond / dyn / f"{route}.csv")


def f1_trajectories(pwm=80, dyn="ideal"):
    fig, ax = plt.subplots(1, 3, figsize=(14, 4.6))
    for a, r in zip(ax, ["square", "s_curve", "crossing"]):
        v = ROUTES[ROUTES.route == r]
        a.plot(v.x_mm, v.y_mm, color=GREY, lw=6, alpha=0.35, label="route")
        for g in ["B", "G1", "G"]:
            t = trace(g, pwm, "sensor", dyn, "team_" + r)
            a.plot(t.x_mm, t.y_mm, color=C[g], ls=LS[g], label=f"{NAME[g]} ({t.t_ms.iloc[-1] / 1000:.1f} s)")
        a.set_aspect("equal"); a.set_title(f"team '{r}', {pwm}/{60 if pwm == 80 else 35} PWM, {dyn} motors")
        a.set_xlabel("x [mm]"); a.set_ylabel("y [mm]"); a.legend(fontsize=7, loc="best")
    save(fig, f"F1_trajectories_{pwm}_{dyn}.png")


def f2_heading_and_pwm(route="square", pwm=80, dyn="ideal"):
    fig, ax = plt.subplots(4, 1, figsize=(12, 9), sharex=True)
    for g in ["B", "G1", "G"]:
        t = trace(g, pwm, "sensor", dyn, "team_" + route)
        ax[0].plot(t.t_ms / 1000, t.path_heading_err_deg, color=C[g], ls=LS[g], label=NAME[g])
        ax[1].plot(t.t_ms / 1000, t.xte_nearest_mm, color=C[g], ls=LS[g], label=NAME[g])
    ax[0].set_ylabel("heading error to path [deg]"); ax[0].legend(fontsize=8)
    ax[1].set_ylabel("cross-track error [mm]")
    for k, g in enumerate(["B", "G"]):
        t = trace(g, pwm, "sensor", dyn, "team_" + route)
        ax[2 + k].plot(t.t_ms / 1000, t.left_pwm, color=C["A"], label="left PWM")
        ax[2 + k].plot(t.t_ms / 1000, t.right_pwm, color=C["B"], ls=":", label="right PWM")
        ax[2 + k].set_ylabel(f"{g}: command [PWM]"); ax[2 + k].legend(fontsize=8, loc="upper right")
    ax[0].set_title(f"team '{route}', {pwm} PWM, {dyn} motors, encoder-odometry controller")
    ax[-1].set_xlabel("time [s]")
    save(fig, f"F2_heading_cte_pwm_{route}_{pwm}_{dyn}.png")


def f3_turn_response():
    fig, ax = plt.subplots(2, 2, figsize=(12, 6.5), sharex="col")
    for j, (pwm, dyn) in enumerate([(45, "calibrated"), (80, "calibrated")]):
        for g in ["B", "G1", "G"]:
            t = trace(g, pwm, "sensor", dyn, "right_angle")
            ax[0, j].plot(t.t_ms / 1000, np.degrees(np.unwrap(t.yaw)), color=C[g], ls=LS[g], label=NAME[g])
            ax[1, j].plot(t.t_ms / 1000, np.degrees(t.w_true_rad_s), color=C[g], ls=LS[g], label=NAME[g])
        ax[0, j].axhline(90, color=GREY, lw=1, ls="--"); ax[0, j].set_ylabel("true yaw [deg] (target 90)")
        ax[1, j].set_ylabel("true yaw rate [deg/s]"); ax[1, j].set_xlabel("time [s]")
        ax[0, j].set_title(f"90 deg corner 'right_angle', {pwm} PWM, {dyn} motors"); ax[0, j].legend(fontsize=8)
    save(fig, "F3_turn_response.png")


def f4_state_timeline(route="team_crossing", pwm=45, dyn="ideal"):
    fig, ax = plt.subplots(3, 1, figsize=(12, 4.8), sharex=True)
    col = {"FORWARD": "#00b894", "ROTATE": "#257de0", "REVERSE": "#ec4647", "STOP": "#191919"}
    for a, g in zip(ax, ["B", "G1", "G"]):
        t = trace(g, pwm, "sensor", dyn, route)
        for act, c in col.items():
            m = (t.action == act).to_numpy()
            a.fill_between(t.t_ms / 1000, 0, 1, where=m, step="mid", color=c, alpha=0.85, lw=0, label=act)
        sup = t.supervisor.to_numpy()
        a.plot(t.t_ms / 1000, 1.05 + 0.08 * sup, color=INK2, lw=1, drawstyle="steps-mid")
        a.set_yticks([]); a.set_ylabel(g, rotation=0, labelpad=20)
        a.set_title(f"{NAME[g]}: {t.t_ms.iloc[-1] / 1000:.1f} s, {int((t.action.values[1:] != t.action.values[:-1]).sum())} state switches", fontsize=8, loc="left")
    ax[0].legend(ncol=4, fontsize=7, loc="upper right", bbox_to_anchor=(1, 1.6))
    ax[-1].set_xlabel("time [s]   (grey step line: supervisor state 0 none, 1 gate, 2 hold, 3 settled, 4 released, 5 coast, 6 final timeout)")
    save(fig, f"F4_state_timeline_{route}_{pwm}_{dyn}.png")


def f5_sensitivity():
    s = pd.read_csv(SIM / "sweep/sweep_scores.csv")
    dep = s[s.config == "deployed"].iloc[0]
    params = ["gateDeg", "exitDeg", "exitRateDegS", "predictS", "cornerMinScale", "cornerPreviewM", "lookaheadTimeS", "lookaheadMaxM", "endZoneM", "endMinScale"]
    deployed = dict(gateDeg=40, exitDeg=8, exitRateDegS=30, predictS=0.11, cornerMinScale=0.6, cornerPreviewM=0.03,
                    lookaheadTimeS=0.2, lookaheadMaxM=0.04, endZoneM=0.04, endMinScale=0.35)
    fig, ax = plt.subplots(2, 5, figsize=(15, 5.6))
    for a, p in zip(ax.flat, params):
        rows = [(deployed[p], dep.fails, dep.xte_rmse)]
        for _, r in s[s.config.str.startswith(f"oat_{p}_")].iterrows():
            rows.append((float(r.config.rsplit("_", 1)[1]), r.fails, r.xte_rmse))
        d = pd.DataFrame(rows, columns=["v", "fails", "rmse"]).sort_values("v")
        a.plot(d.v, d.fails, color=C["B"], marker="o", ls=":", label="failed runs /156")
        a.plot(d.v, d.rmse, color=C["G"], marker="s", label="CTE RMSE mm")
        a.axvline(deployed[p], color=GREY, ls="--", lw=1)
        a.set_title(p, fontsize=9); a.set_ylim(bottom=0)
    ax[0, 0].legend(fontsize=7)
    fig.suptitle("One-at-a-time sensitivity on the tuning routes (11 bench + 28 fresh-1; sensor + combined; calibrated; 45/35 and 80/60). Dashed: sweep reference value", fontsize=9)
    save(fig, "F5_sensitivity.png")


def f6_robustness():
    r = pd.read_csv(SIM / "final_robust/all_runs.csv")
    m = pd.read_csv(SIM / "final_main/all_runs.csv")
    r = pd.concat([r, m[(m.cond == "sensor") & m.dyn.isin(["ideal", "calibrated"]) & m.group.isin(["B", "G1", "G"])]])
    order = ["sensor", "noise1", "noise3", "bias3", "drift", "fbdelay1", "actdelay", "asym", "revmirror", "encgeom", "encwheel", "slip", "glitch", "dropout", "combined", "combined_stress"]
    fig, ax = plt.subplots(1, 2, figsize=(13, 6), sharey=True)
    for a, pwm in zip(ax, [45, 80]):
        d = r[r.pwm == pwm].groupby(["cond", "group"]).success.mean().unstack().reindex(order) * 100
        y = np.arange(len(order))
        for k, g in enumerate(["B", "G1", "G"]):
            a.barh(y + (k - 1) * 0.27, d[g], height=0.25, color=C[g], label=NAME[g], edgecolor="white", linewidth=1)
        a.set_yticks(y); a.set_yticklabels(order); a.invert_yaxis(); a.set_xlim(0, 100)
        a.set_xlabel("completion (true pose within 5 mm) [%]"); a.set_title(f"{pwm} PWM, ideal + calibrated motors, 48 runs per bar")
    ax[0].legend(fontsize=8, loc="lower left")
    save(fig, "F6_robustness_completion.png")


def f7_ablation():
    t = pd.read_csv(TAB / "T4_ablation.csv")
    order = ["A", "B", "C", "D", "E", "F", "G", "G1", "B_gate", "B_pred", "B_hold", "B_corner", "B_end", "B_look", "B_odo", "B_watch",
             "G_noend", "G_nocorner", "G_nolook", "G_nopred", "G_noodo", "G_nowatch"]
    fig, ax = plt.subplots(2, 2, figsize=(14, 7.5), sharex=True)
    for j, cond in enumerate(["sensor", "combined"]):
        for i, (col, lab) in enumerate([("CTE RMSE mm", "CTE RMSE [mm]"), ("completion %", "completion [%]")]):
            a = ax[i, j]
            for k, pwm in enumerate([45, 80]):
                d = t[(t.cond == cond) & (t.pwm == pwm)].set_index("group").reindex(order)
                x = np.arange(len(order))
                a.bar(x + (k - 0.5) * 0.4, d[col], width=0.38, color=[C["A"], C["B"]][k], label=f"{pwm} PWM", edgecolor="white", linewidth=1)
            a.set_ylabel(lab); a.set_title(f"condition '{cond}'")
            a.set_xticks(np.arange(len(order))); a.set_xticklabels(order, rotation=60, fontsize=8)
    ax[0, 0].legend(fontsize=8)
    save(fig, "F7_ablation.png")


def f8_team28():
    tr = pd.read_csv(SIM / "team7_replay/team7_replay.csv")
    tr = tr[tr.dynamics == "ideal"]
    fig, ax = plt.subplots(2, 4, figsize=(15, 6.5), sharey="row")
    for j, (f, q) in enumerate([(45, 35), (60, 45), (80, 45), (80, 60)]):
        d = tr[(tr.forward_pwm == f) & (tr.rotate_limit == q)]
        routes = list(dict.fromkeys(d.route))
        x = np.arange(len(routes))
        for k, g in enumerate(["A", "B", "G1", "G"]):
            e = d[d.controller == g].set_index("route").reindex(routes)
            ax[0, j].bar(x + (k - 1.5) * 0.2, e.nearest_path_rmse_mm, width=0.19, color=C[g], label=NAME[g])
            ax[1, j].bar(x + (k - 1.5) * 0.2, e.seconds, width=0.19, color=C[g])
        ax[0, j].set_title(f"{f}/{q} PWM, ideal motors"); ax[1, j].set_xticks(x); ax[1, j].set_xticklabels(routes, rotation=45, fontsize=8)
        ax[0, j].set_xticks(x); ax[0, j].set_xticklabels([])
    ax[0, 0].set_ylabel("nearest-path RMSE [mm]"); ax[1, 0].set_ylabel("first action to STOP [s]"); ax[0, 0].legend(fontsize=7)
    save(fig, "F8_team28_replay.png")


if __name__ == "__main__":
    f1_trajectories(80, "ideal"); f1_trajectories(45, "calibrated")
    f2_heading_and_pwm("square", 80, "ideal"); f2_heading_and_pwm("crossing", 45, "ideal")
    f3_turn_response(); f4_state_timeline("team_crossing", 45, "ideal"); f4_state_timeline("team_s_curve", 80, "calibrated")
    f5_sensitivity(); f6_robustness(); f7_ablation(); f8_team28()
