#!/usr/bin/env python3
"""Figures for the Tree 1 heading-feedback study (reads the CSVs produced by the
analysis and campaign scripts; writes PNGs to ../figures)."""
import json
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

EXP = Path(__file__).resolve().parents[1]
FIG = EXP / "figures"; FIG.mkdir(exist_ok=True)
SIM = EXP / "sim"
# Reference palette slots 1-3 (validated all-pairs); identity also carried by line style + labels.
C = {"A": "#257de0", "B": "#f47230", "G": "#00b894"}
LS = {"A": "--", "B": ":", "G": "-"}
NAME = {"A": "A original (127c76f)", "B": "B direction lock", "G": "G heading feedback (final)"}
GREY, INK, INK2 = "#9c9c9c", "#191919", "#666666"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": GREY, "axes.labelcolor": INK, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.6,
                     "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 2})


def save(fig, name):
    fig.tight_layout(); fig.savefig(FIG / name, dpi=150); plt.close(fig); print("wrote", name)


# ---------------- F1: physical runs - heading error and the spin/pivot plateau ----------------
def f1():
    fig, ax = plt.subplots(3, 2, figsize=(13, 7.5), sharex="col")
    cls_col = {"spin_opposite": "#ee7fac", "pivot_one_wheel": "#f2a600"}
    for j, r in enumerate(["square", "s_curve"]):
        d = pd.read_csv(EXP / f"data/clean/physical_{r}.csv")
        for k, (lab, col) in enumerate(cls_col.items()):
            m = d.command_class == lab
            for a in ax[:, j]:
                for t0, t1 in zip(d.t_s[m & ~m.shift(1, fill_value=False)], d.t_s[m & ~m.shift(-1, fill_value=False)]):
                    a.axvspan(t0, t1 + 0.056, color=col, alpha=0.18, lw=0)
        ax[0, j].plot(d.t_s, d.heading_error_deg, color=INK)
        for y in (30, -30):
            ax[0, j].axhline(y, color=GREY, lw=1, ls="--")
        ax[0, j].set_title(f"Physical '{r}' (127c76f firmware, 45/35): Tree1 heading error, open-loop replay")
        ax[0, j].set_ylabel("heading error [deg]")
        ax[1, j].plot(d.t_s, d.left_pwm, color=C["A"], label="left PWM")
        ax[1, j].plot(d.t_s, d.right_pwm, color=C["B"], ls=":", label="right PWM")
        ax[1, j].set_ylabel("command [PWM]"); ax[1, j].legend(loc="upper right", fontsize=8)
        ax[2, j].plot(d.t_s, np.degrees(d.omega_fw_rad_s), color=INK)
        ax[2, j].set_ylabel("yaw rate [deg/s]"); ax[2, j].set_xlabel("time from start [s]")
        acts = d.replay_action.values
        ax[0, j].text(0.01, 0.96, f"Tree1 action: FORWARD {np.mean(acts == 'FORWARD') * 100:.0f}% of samples", transform=ax[0, j].transAxes, color=INK2, va="top")
    ax[0, 0].text(0.99, 0.80, "pink: wheels opposite (spin)   amber: one wheel 0 (pivot)", transform=ax[0, 0].transAxes, ha="right", va="top", color=INK2, fontsize=8)
    save(fig, "F1_physical_heading_plateau.png")


# ---------------- F2: motor map ----------------
def f2():
    s = pd.read_csv(EXP / "data/derived/motor_speed_by_pwm.csv")
    fits = pd.read_csv(EXP / "data/derived/motor_map_controldata.csv").set_index("wheel")
    fig, ax = plt.subplots(figsize=(6.5, 4))
    for w, col, ls in (("left", C["A"], "-"), ("right", C["B"], ":")):
        g = s[(s.wheel == w) & (s["count"] >= 20)]
        ax.plot(g.pwm, g["median"], "o", color=col, ms=4)
        x = np.array([0, 90]); k, c0 = fits.loc[w, "gain_mm_s_per_pwm"], fits.loc[w, "intercept_mm_s"]
        ax.plot(x, k * x + c0, ls=ls, color=col, lw=1.5)
        ax.text(88, k * 88 + c0, f"{w}: {k:.2f} mm/s per PWM", color=col, ha="right", va="bottom")
    ax.axvspan(int(min(fits.moving_pwm_min)), int(max(fits.moving_pwm_max)), color=GREY, alpha=0.12, lw=0)
    ax.text(34, 20, "measured PWM range", ha="center", color=INK2)
    for p in (45, 80):
        ax.axvline(p, color=GREY, lw=1, ls="--"); ax.text(p + 1, 10, f"FORWARD_PWM {p}", rotation=90, color=INK2, va="bottom")
    ax.set_xlabel("steady wheel command [PWM]"); ax.set_ylabel("wheel speed, encoder scale [mm/s]")
    ax.set_title("Real motor map (controldata, 100 ms steady windows); 80 PWM is extrapolated")
    ax.set_xlim(0, 92); ax.set_ylim(0, 350)
    save(fig, "F2_motor_map.png")


# ---------------- F3: trajectories on the three focus routes ----------------
def traj(ax, group, pwm, dyn, route, cond="nominal", camp="ablation"):
    t = pd.read_csv(SIM / camp / group / str(pwm) / cond / dyn / f"{route}.csv")
    ax.plot(t.x_mm, t.y_mm, color=C[group], ls=LS[group], lw=1.8 if group != "G" else 2.2)
    return t


def f3():
    routes = ["team_square", "team_s_curve", "team_crossing"]
    fig, ax = plt.subplots(2, 3, figsize=(13, 8))
    for i, pwm in enumerate((45, 80)):
        for j, r in enumerate(routes):
            a = ax[i, j]
            rt = pd.read_csv(SIM / "ablation/A" / str(pwm) / "nominal/calibrated/routes.csv")
            v = rt[rt.scenario == r]
            a.plot(v.x_mm, v.y_mm, color=GREY, lw=6, alpha=0.35, solid_capstyle="round")
            al = pd.read_csv(SIM / "ablation/all_runs.csv")
            for g in ("A", "B", "G"):
                traj(a, g, pwm, "calibrated", r)
                m = al[(al.group == g) & (al.pwm == pwm) & (al.cond == "nominal") & (al.dyn == "calibrated") & (al.scenario == r)].iloc[0]
                a.plot([], [], color=C[g], ls=LS[g], label=f"{g}: RMS {m.nearest_rms_mm:.1f} mm, {m.seconds:.1f} s{'' if m.success else ', FAIL'}")
            a.set_aspect("equal"); a.set_title(f"{r.replace('team_', 'team ')}  -  {pwm}/{ {45: 35, 80: 60}[pwm]} PWM, calibrated motors")
            a.legend(fontsize=7.5, loc="best"); a.set_xlabel("x [mm]"); a.set_ylabel("y [mm]")
    fig.suptitle("Closed-loop DigitalTwin trajectories (grey = planned route). A dashed, B dotted, G solid", color=INK)
    save(fig, "F3_trajectories_focus_routes.png")


# ---------------- F4: heading, error, rate, PWM and state on the team square ----------------
def f4(pwm=45, dyn="calibrated", route="team_square"):
    fig, ax = plt.subplots(5, 2, figsize=(13, 10), sharex="col")
    states = {"FORWARD": 0, "ROTATE": 1, "REVERSE": 2, "STOP": 3}
    for j, g in enumerate(("B", "G")):
        t = pd.read_csv(SIM / "ablation" / g / str(pwm) / "nominal" / dyn / f"{route}.csv")
        ts = t.t_ms / 1000
        yaw = np.degrees(np.unwrap(t.yaw))
        # Clockwise Tree1 error before any shaping. B logs it directly; G logs the shaped
        # command (zero while coasting), so rebuild it from the prediction: e = e_pred + w*tau.
        e_cw = t.angle_rad.to_numpy() if g == "B" else (t.predicted_rad + t.rate_cw_rad_s * 0.11 * t.rate_valid).to_numpy()
        e_cw = np.where(t.action == "STOP", 0.0, e_cw)
        ax[0, j].plot(ts, yaw, color=C[g], ls=LS[g], label="measured heading (odometry)")
        ax[0, j].plot(ts, yaw - np.degrees(e_cw), color=INK, lw=1, ls="--", label="target heading (Tree1)")
        ax[0, j].set_title(f"{NAME[g]} - {route}, {pwm} PWM, {dyn}")
        ax[0, j].set_ylabel("heading [deg, CCW]"); ax[0, j].legend(fontsize=7.5)
        ax[1, j].plot(ts, -np.degrees(e_cw), color=C[g], ls=LS[g])
        ax[1, j].axhline(0, color=GREY, lw=1); ax[1, j].set_ylabel("heading error [deg, CCW]")
        ax[2, j].plot(ts, -np.degrees(t.rate_cw_rad_s) if g == "G" else np.r_[0, np.degrees(np.diff(np.unwrap(t.yaw))) / 0.05],
                      color=C[g], ls=LS[g]); ax[2, j].set_ylabel("yaw rate [deg/s]")
        ax[3, j].plot(ts, t.left_pwm, color=C["A"], label="left"); ax[3, j].plot(ts, t.right_pwm, color=C["B"], ls=":", label="right")
        ax[3, j].set_ylabel("PWM"); ax[3, j].legend(fontsize=7.5)
        ax[4, j].step(ts, t.action.map(states), where="post", color=C[g])
        ax[4, j].set_yticks(list(states.values())); ax[4, j].set_yticklabels(list(states)); ax[4, j].set_xlabel("time [s]")
        sw = int((t.action.values[1:] != t.action.values[:-1]).sum())
        ax[4, j].text(0.99, 0.9, f"{sw} action changes, {t.t_ms.iloc[-1] / 1000:.1f} s", transform=ax[4, j].transAxes, ha="right", va="top", color=INK2)
    save(fig, f"F4_heading_rate_pwm_state_{route}_{pwm}.png")


# ---------------- F5: ablation ladder ----------------
def f5():
    import sys; sys.path.insert(0, str(Path(__file__).parent)); import sim_campaign as sc
    d = pd.read_csv(SIM / "ablation/all_runs.csv")
    x = d[(d.cond == "nominal") & d.dyn.isin(["ideal", "calibrated", "deadzone_harsh"])]
    order = ["A", "B", "C", "D", "E", "F", "G"]
    t = sc.table(x, ("group", "pwm")).reset_index()
    metrics = [("rms_mm", "tracking RMS [mm]"), ("settle_s", "corner settle time [s]"), ("stalls", "stall events"), ("time_s", "total time [s]")]
    fig, ax = plt.subplots(1, 4, figsize=(14, 3.6))
    w = 0.38
    for k, (m, lab) in enumerate(metrics):
        for i, (pwm, col, hatch) in enumerate(((45, C["A"], ""), (80, C["B"], "//"))):
            v = t[t.pwm == pwm].set_index("group").loc[order, m]
            p = t[t.pwm == pwm].set_index("group").loc[order, "passed"]
            xs = np.arange(len(order)) + (i - 0.5) * w
            ax[k].bar(xs, v, w * 0.92, color=col, hatch=hatch, edgecolor="white", label=f"{pwm} PWM")
        ax[k].set_xticks(range(len(order))); ax[k].set_xticklabels(order); ax[k].set_title(lab)
    ax[0].legend(fontsize=8)
    fig.suptitle("Cumulative ablation A->G (24 routes x ideal/calibrated/harsh dead zone; 72 runs per bar)", color=INK)
    save(fig, "F5_ablation_ladder.png")


# ---------------- F6: robustness and odometry geometry ----------------
def f6():
    r = pd.read_csv(SIM / "robust/robust_table.csv")
    conds = ["nominal", "counts", "jitter", "asym", "delay1", "delay2", "noise", "noise3"]
    fig, ax = plt.subplots(1, 3, figsize=(15, 3.8))
    for k, pwm in enumerate((45, 80)):
        for i, g in enumerate(("B", "G")):
            v = r[(r.pwm == pwm) & (r.group == g)].set_index("cond").loc[conds, "passed"]
            ax[k].bar(np.arange(len(conds)) + (i - 0.5) * 0.38, v, 0.35, color=C[g], label=NAME[g])
        ax[k].axhline(72, color=GREY, lw=1, ls="--"); ax[k].set_xticks(range(len(conds))); ax[k].set_xticklabels(conds, rotation=30)
        ax[k].set_title(f"robustness, {pwm} PWM: runs passed (of 72)"); ax[k].set_ylim(0, 80)
    ax[0].legend(fontsize=8, loc="lower left")
    d = pd.read_csv(SIM / "ablation/all_runs.csv"); g = d[d.cond == "geometry"]
    order = ["A", "B", "G_noodo", "B_odo", "C", "E", "G"]
    p = g.groupby("group").agg(true=("success", "sum"), est=("success_est", "sum")).loc[order]
    xs = np.arange(len(order))
    ax[2].bar(xs - 0.2, p.est, 0.38, color=GREY, label="controller believes it reached the end")
    ax[2].bar(xs + 0.2, p.true, 0.38, color=C["G"], label="true pose within 5 mm")
    ax[2].set_xticks(xs); ax[2].set_xticklabels(["A", "B", "G w/o\nodo cal", "B +\nodo cal", "C", "E", "G"], fontsize=8)
    ax[2].set_title("real-robot geometry (r 16.85, B 86.89 mm): of 144"); ax[2].legend(fontsize=7.5, loc="center left")
    save(fig, "F6_robustness_and_geometry.png")


if __name__ == "__main__":
    f1(); f2(); f3(); f4(45); f4(80); f5(); f6()


# ---------------- F7: realistic condition (measured-like reverse speed + one decision of latency) ----------------
def f7():
    import sys; sys.path.insert(0, str(Path(__file__).parent)); import sim_campaign as sc
    sets = [("bench + team\n(24 routes)", "revmodel"), ("fresh set 1\n(28 routes)", "revmodel_fresh"), ("fresh set 2, untouched\n(28 routes)", "fresh2")]
    fig, ax = plt.subplots(1, 2, figsize=(13, 4))
    for k, (metric, lab) in enumerate((("passed_frac", "runs passed [%]"), ("rms_mm", "tracking RMS [mm]"))):
        xs, labels = [], []
        for i, (name, camp) in enumerate(sets):
            d = pd.read_csv(SIM / camp / "all_runs.csv"); d = d[d.cond == "revmirror_delay1"]
            t = sc.table(d, ("pwm", "group")).reset_index()
            for j, pwm in enumerate((45, 80)):
                for g_i, g in enumerate(("B", "G")):
                    row = t[(t.pwm == pwm) & (t.group == g)].iloc[0]
                    v = 100 * row.passed / row.runs if metric == "passed_frac" else row.rms_mm
                    x = i * 5 + j * 2.2 + g_i * 0.9
                    ax[k].bar(x, v, 0.85, color=C[g], hatch="" if pwm == 45 else "//", edgecolor="white")
                    ax[k].text(x, v, f"{v:.0f}" if metric == "passed_frac" else f"{v:.1f}", ha="center", va="bottom", fontsize=7, color=INK2)
                ax[k].text(i * 5 + j * 2.2 + 0.45, -0.08, f"{pwm} PWM", transform=ax[k].get_xaxis_transform(), ha="center", fontsize=8, color=INK2)
            ax[k].text(i * 5 + 1.55, -0.2, name, transform=ax[k].get_xaxis_transform(), ha="center", fontsize=8)
        ax[k].set_xticks([]); ax[k].set_title(lab)
    from matplotlib.patches import Patch
    ax[0].legend(handles=[Patch(facecolor=C["B"], label=NAME["B"]), Patch(facecolor=C["G"], label=NAME["G"]),
                          Patch(facecolor="white", edgecolor=GREY, hatch="//", label="hatched: 80/60 PWM")], fontsize=8, loc="lower left")
    fig.suptitle("Most realistic simulation: reverse speed mirrored from the measured forward map (x0.9) + 1 decision of feedback latency;\ncalibrated / harsh dead-zone / ideal motors pooled. Solid = 45/35 PWM, hatched = 80/60 PWM", color=INK, fontsize=9)
    fig.subplots_adjust(bottom=0.22, top=0.80)
    fig.savefig(FIG / "F7_realistic_condition.png", dpi=150); plt.close(fig); print("wrote F7_realistic_condition.png")
