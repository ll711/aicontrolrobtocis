"""Figures for TREE2_PHYSICAL_FAILURE_ANALYSIS.md (static PNG for the report).
Fixed categorical order (reference palette): blue, orange, aqua, yellow, magenta, green."""
import json
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "simulation-results/tree2-stall-fix"
FIG = ROOT / "docs/figures/tree2_physical"
C = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17"]
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
RUNS = {"physical-1795627750891": "Run 80/45 (reported as 'PWM 80')", "physical-1795627938649": "Run 80/60 (reported as 'PWM 60')"}
plt.rcParams.update({"font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.grid": True, "grid.color": GRID, "grid.linewidth": .6,
                     "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False, "lines.linewidth": 2})


def shade_actions(ax, t, action):
    colors = {"ROTATE": "#f0f0f0", "FORWARD": None}
    start = 0
    for i in range(1, len(action) + 1):
        if i == len(action) or action[i] != action[start]:
            if action[start] == "ROTATE":
                ax.axvspan(t[start] - .025, t[i - 1] + .025, color="#e8e8e8", lw=0, zorder=0)
            start = i


def physical_timeseries():
    FIG.mkdir(parents=True, exist_ok=True)
    meta = json.loads((OUT / "physical/physical_runs.json").read_text())
    fig, axes = plt.subplots(4, 2, figsize=(12, 10), sharex="col")
    for col, (stem, title) in enumerate(RUNS.items()):
        d = pd.read_csv(OUT / f"physical/{stem}_branch_trace.csv")
        t = (d.t_ms - d.t_ms.iloc[0]) / 1000; act = d.action.to_numpy()
        f = meta[stem + ".csv"]; stall = (f["stall_start_ms"] - d.t_ms.iloc[0]) / 1000
        ax = axes[0, col]; shade_actions(ax, t.to_numpy(), act)
        ax.step(t, d.logged_left, where="post", color=C[0], label="left PWM (logged)")
        ax.step(t, d.logged_right, where="post", color=C[1], label="right PWM (logged)")
        ax.plot(t, d.left_pred, ls="none", marker="o", ms=3, mfc="none", color=C[0], label="left, replayed code")
        ax.plot(t, d.right_pred, ls="none", marker="o", ms=3, mfc="none", color=C[1], label="right, replayed code")
        ax.axhspan(-20, 20, color=C[0], alpha=.06, lw=0); ax.axhspan(-23, 23, color=C[1], alpha=.06, lw=0)
        ax.set_ylabel("PWM"); ax.set_title(title, color=INK, loc="left", fontsize=10)
        ax.axvline(stall, color=INK2, ls="--", lw=1); ax.text(stall, ax.get_ylim()[1] * .9, " encoders frozen", color=INK2, fontsize=8)
        if col == 0: ax.legend(ncol=2, fontsize=7, loc="lower left")
        ax = axes[1, col]; shade_actions(ax, t.to_numpy(), act)
        ax.plot(t, d.yaw_deg, color=C[0], label="body yaw (odometry)")
        ax.plot(t, -d.delta_theta_deg, color=C[1], label="Tree1 heading error to target (CCW +)")
        ax.axhline(76.56, color=INK2, lw=1, ls=":"); ax.text(t.iloc[1], 78, "ROTATE threshold 76.56 deg", color=INK2, fontsize=7)
        ax.set_ylabel("deg"); 
        if col == 0: ax.legend(fontsize=7, loc="center right")
        ax = axes[2, col]; shade_actions(ax, t.to_numpy(), act)
        ax.plot(t, d.yaw_rate_deg_s, color=C[0]); ax.set_ylabel("yaw rate, deg/s")
        ax = axes[3, col]; shade_actions(ax, t.to_numpy(), act)
        ax.step(t, d.dl, where="post", color=C[0], label="left encoder delta / 50 ms")
        ax.step(t, d.dr, where="post", color=C[1], label="right encoder delta / 50 ms")
        ax.set_ylabel("counts / 50 ms"); ax.set_xlabel("time since START (s); grey = Tree1 ROTATE")
        if col == 0: ax.legend(fontsize=7)
        for r in range(4): axes[r, col].set_xlim(0, min(t.iloc[-1], 4.0))
    fig.tight_layout(); fig.savefig(FIG / "fig1_physical_timeseries_zoom.png", dpi=150); plt.close(fig)
    # full-duration overview
    fig, axes = plt.subplots(2, 2, figsize=(12, 5), sharex="col")
    for col, (stem, title) in enumerate(RUNS.items()):
        d = pd.read_csv(OUT / f"physical/{stem}_branch_trace.csv"); t = (d.t_ms - d.t_ms.iloc[0]) / 1000
        axes[0, col].step(t, d.logged_left, where="post", color=C[0], label="left PWM")
        axes[0, col].step(t, d.logged_right, where="post", color=C[1], label="right PWM")
        axes[0, col].set_title(title, loc="left", fontsize=10, color=INK); axes[0, col].set_ylabel("PWM")
        axes[1, col].plot(t, d.encoder_left - d.encoder_left.iloc[0], color=C[0], label="left encoder")
        axes[1, col].plot(t, d.encoder_right - d.encoder_right.iloc[0], color=C[1], label="right encoder")
        axes[1, col].set_ylabel("counts since START"); axes[1, col].set_xlabel("time since START (s)")
        if col == 0: axes[0, col].legend(fontsize=7); axes[1, col].legend(fontsize=7)
    fig.tight_layout(); fig.savefig(FIG / "fig2_physical_full_run.png", dpi=150); plt.close(fig)


def open_loop():
    fig, axes = plt.subplots(1, 2, figsize=(12, 3.8))
    for col, (stem, title) in enumerate(RUNS.items()):
        ax = axes[col]
        for i, dyn in enumerate(["ideal", "calibrated", "deadzone"]):
            d = pd.read_csv(OUT / f"physical/open_loop_replay/{stem}_{dyn}.csv"); t = (d.t_ms - d.t_ms.iloc[0]) / 1000
            if i == 0: ax.plot(t, np.degrees(d.logged_yaw_rad), color=INK, label="physical robot (logged)")
            ax.plot(t, np.degrees(d.model_yaw_rad), color=C[i], ls="-" if i < 2 else "--",
                    label={"ideal": "ideal model", "calibrated": "calibrated model", "deadzone": "dead-zone model 20/23"}[dyn])
        ax.set_ylim(-10, 200); ax.set_ylabel("yaw (deg)"); ax.set_xlabel("time since START (s)")
        ax.set_title(title + ": same logged PWM, open loop", loc="left", fontsize=10, color=INK)
        if col == 0: ax.legend(fontsize=7)
    fig.tight_layout(); fig.savefig(FIG / "fig3_open_loop_model_vs_physical.png", dpi=150); plt.close(fig)


def sim_compare(config="physical_80_45", scenario="right_angle"):
    dyns = ["ideal", "calibrated", "deadzone_reported_20_23"]
    groups = ["A_original", "B_original_plus_constraint"]
    fig, axes = plt.subplots(4, 3, figsize=(13, 11))
    for col, dyn in enumerate(dyns):
        for gi, g in enumerate(groups):
            p = OUT / f"ablation/rollouts/{config}/{dyn}/{g}/{scenario}.csv"
            d = pd.read_csv(p); t = d.t_ms / 1000; lab = "A original" if gi == 0 else "B + feasibility"
            axes[0, col].plot(d.x_mm, d.y_mm, color=C[gi], label=lab)
            axes[1, col].step(t, d.left_pwm, where="post", color=C[gi], label=lab + " left")
            axes[1, col].step(t, d.right_pwm, where="post", color=C[gi], ls="--", label=lab + " right")
            axes[2, col].plot(t, d.left_mm_s, color=C[gi], label=lab + " left")
            axes[2, col].plot(t, d.right_mm_s, color=C[gi], ls="--", label=lab + " right")
            axes[3, col].plot(t, np.degrees(d.yaw), color=C[gi], label=lab)
        axes[0, col].plot([0, 200, 200], [0, 0, 180], color=INK2, lw=1, ls=":", label="route")
        axes[0, col].set_aspect("equal"); axes[0, col].set_title(dyn.replace("deadzone_reported_20_23", "dead zone 20/23"), loc="left", fontsize=10, color=INK)
        axes[0, col].set_xlabel("x (mm)"); axes[0, col].set_ylabel("y (mm)")
        for r, y in zip(range(1, 4), ["PWM", "wheel speed (mm/s)", "yaw (deg)"]):
            axes[r, col].set_xlim(0, 12); axes[r, col].set_ylabel(y)
        axes[3, col].set_xlabel("time (s)")
        if col == 0:
            for r in range(4): axes[r, col].legend(fontsize=6)
    fig.suptitle(f"right_angle route, firmware parameters {config}: A original vs B + feasibility", x=0.01, ha="left", fontsize=11, color=INK)
    fig.tight_layout(); fig.savefig(FIG / f"fig4_sim_{scenario}_{config}.png", dpi=150); plt.close(fig)


def ablation_bars():
    s = pd.read_csv(OUT / "ablation/group_summary.csv")
    for config in s.config.unique():
        g = s[s.config == config]
        dyns = list(dict.fromkeys(g.dynamics)); groups = list(dict.fromkeys(g.group))
        fig, ax = plt.subplots(figsize=(12, 3.8)); w = .8 / len(groups); x = np.arange(len(dyns))
        for i, grp in enumerate(groups):
            vals = [int(g[(g.dynamics == d) & (g.group == grp)].passed.iloc[0]) for d in dyns]
            bars = ax.bar(x + (i - (len(groups) - 1) / 2) * w, vals, w * .9, color=C[i], label=grp.replace("_", " "))
        ax.set_xticks(x, dyns); ax.set_ylabel("routes passed (of 17, strict 5 mm)"); ax.set_ylim(0, 17)
        ax.set_title(f"Ablation, firmware parameters {config}", loc="left", fontsize=10, color=INK)
        ax.legend(ncol=3, fontsize=7, loc="upper right"); ax.grid(axis="x", visible=False)
        fig.tight_layout(); fig.savefig(FIG / f"fig5_ablation_{config}.png", dpi=150); plt.close(fig)


if __name__ == "__main__":
    physical_timeseries(); open_loop(); sim_compare("physical_80_45"); sim_compare("repo_45_35"); ablation_bars()
    print("figures in", FIG)
