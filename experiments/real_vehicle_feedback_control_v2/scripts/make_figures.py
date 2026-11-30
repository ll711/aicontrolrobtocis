#!/usr/bin/env python3
"""Figures for the real-vehicle feedback round (PNG, English labels)."""
from pathlib import Path
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd
EXP = Path(__file__).resolve().parent.parent; FIG = EXP / "figures"; FIG.mkdir(exist_ok=True)
RUN = EXP / "data/parsed/run_20261130_183645_245_17453251620597246546"
C = {"B": "#7f7f7f", "G": "#56B4E9", "GDZ": "#E69F00", "GDZV2": "#009E73", "left": "#0072B2", "right": "#D55E00"}
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 1.6})
d = pd.read_csv(RUN / "debug.csv")


def real_panel(sel, title, name):
    x = d[sel].copy(); t = (x.host_ms - x.host_ms.iloc[0]) / 1000
    fig, ax = plt.subplots(3, 1, figsize=(7.2, 6.2), sharex=True)
    ax[0].step(t, x.final_left, where="post", color=C["left"], label="final PWM left")
    ax[0].step(t, x.final_right, where="post", color=C["right"], label="final PWM right")
    ax[0].step(t, x.pre_left, where="post", color=C["left"], ls=":", lw=1.1, label="Tree2 nominal left")
    ax[0].step(t, x.pre_right, where="post", color=C["right"], ls=":", lw=1.1, label="Tree2 nominal right")
    ax[0].set_ylabel("PWM"); ax[0].legend(ncol=2, fontsize=7, frameon=False); ax[0].set_title(title)
    ax[1].step(t, x.enc_delta_left, where="post", color=C["left"], label="left")
    ax[1].step(t, x.enc_delta_right, where="post", color=C["right"], label="right")
    ax[1].set_ylabel("encoder counts\nper decision"); ax[1].legend(fontsize=7, frameon=False)
    ax[2].plot(t, x.heading_error_cw_deg, color="#333333", marker=".", ms=3)
    ax[2].axhline(40, color="#999999", lw=0.8, ls="--"); ax[2].axhline(-40, color="#999999", lw=0.8, ls="--")
    ax[2].set_ylabel("heading error\n(cw deg)"); ax[2].set_xlabel("time since START (s)")
    for s in x.feasibility.unique():
        pass
    fig.tight_layout(); fig.savefig(FIG / name, dpi=150); plt.close(fig)


real_panel(d.host_ms < 200000, "Scenario A (ground, 2026-11-30): ROTATE from rest, both wheels never move", "F1_real_scenario_A.png")
real_panel(d.host_ms > 200000, "Scenario B (ground): 180 mm square, corner pivot stalls below the 40 deg gate", "F2_real_scenario_B.png")

# B path from telemetry
tel = pd.read_csv(RUN / "telemetry.csv"); tb = tel[(tel.host_ms > 217900) & (tel.host_ms < 222000)]
fig, ax = plt.subplots(figsize=(4.6, 4.2))
sq = [(0, 0), (180, 0), (180, 180), (0, 180), (0, 0)]
ax.plot(*zip(*sq), color="#bbbbbb", lw=1.2, label="route (reconstructed: 5 vertices, 720 mm)")
ax.plot(tb.x_mm, tb.y_mm, color=C["right"], lw=2, label="ground odometry")
ax.plot(tb.x_mm.iloc[-1], tb.y_mm.iloc[-1], "x", color="black", ms=8, label="motor-stall safe stop")
ax.set_aspect("equal"); ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)"); ax.legend(fontsize=7, frameon=False, loc="center")
fig.tight_layout(); fig.savefig(FIG / "F3_real_scenario_B_path.png", dpi=150); plt.close(fig)

# completion by condition (bench+team)
g = pd.read_csv(EXP / "tables/main_all.csv"); g = g[g.group.isin(["B", "G", "GDZ", "GDZV2"])]
conds = list(dict.fromkeys(g.cond)); groups = ["B", "G", "GDZ", "GDZV2"]
fig, ax = plt.subplots(figsize=(7.6, 3.4)); w = 0.2
for k, gr in enumerate(groups):
    v = [float(g[(g.cond == c) & (g.group == gr)].completion_pct.iloc[0]) for c in conds]
    ax.bar([i + (k - 1.5) * w for i in range(len(conds))], v, w * 0.92, color=C[gr], label=gr)
ax.set_xticks(range(len(conds))); ax.set_xticklabels(conds, fontsize=8); ax.set_ylabel("completion (%)")
ax.set_ylim(0, 105); ax.legend(ncol=4, fontsize=8, frameon=False, loc="upper right")
ax.set_title("Bench + team routes (24 per bar), PWM 45/35, counts odometry, SIM-ONLY wheel model")
fig.tight_layout(); fig.savefig(FIG / "F4_completion_by_condition.png", dpi=150); plt.close(fig)

# sim reproduction of B: GDZ under previous DT vs session interval, and V2
fig, ax = plt.subplots(figsize=(5.2, 4.4))
ax.plot(*zip(*sq), color="#bbbbbb", lw=1.2)
for camp, grp, cond, col, lab in [("main_rv", "GDZ", "dz_data", C["G"], "G-DZ, previous DT (recovers)"),
                                  ("main_rv", "GDZ", "s1130_low", C["GDZ"], "G-DZ, 2026-11-30 interval (stall stop)"),
                                  ("main_rv", "GDZV2", "s1130_low", C["GDZV2"], "G-DZ-V2, 2026-11-30 interval (stall stop)"),
                                  ("main_rv", "GDZV2", "pivot_only", "#CC79A7", "G-DZ-V2, pivot-only load (completes)")]:
    t = pd.read_csv(EXP / f"sim/{camp}/{grp}/45/{cond}/calibrated/team_rv_B_square180.csv")
    ax.plot(t.x_mm, t.y_mm, color=col, lw=1.6, label=lab)
    ax.plot(t.x_mm.iloc[-1], t.y_mm.iloc[-1], "o", color=col, ms=4)
ax.set_aspect("equal"); ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)"); ax.legend(fontsize=7, frameon=False, loc="center")
ax.set_title("Scenario B reproduced in the Digital Twin", fontsize=9)
fig.tight_layout(); fig.savefig(FIG / "F5_sim_scenario_B.png", dpi=150); plt.close(fig)

# ablation (bench+team)
a = pd.read_csv(EXP / "tables/main_all.csv")
ab = ["GDZ", "V2_nomove", "V2_nofallback", "V2_noceiling", "V2_nofeas", "GDZV2"]
fig, ax = plt.subplots(figsize=(7.6, 3.2)); w = 0.13
pal = ["#E69F00", "#999999", "#CC79A7", "#56B4E9", "#F0E442", "#009E73"]
for k, gr in enumerate(ab):
    v = [float(a[(a.cond == c) & (a.group == gr)].passed.iloc[0]) if ((a.cond == c) & (a.group == gr)).any() else 0 for c in conds]
    ax.bar([i + (k - 2.5) * w for i in range(len(conds))], v, w * 0.92, color=pal[k], label=gr)
ax.set_xticks(range(len(conds))); ax.set_xticklabels(conds, fontsize=8); ax.set_ylabel("passed (of 24)")
ax.legend(ncol=6, fontsize=7, frameon=False, loc="upper right"); ax.set_ylim(0, 27)
fig.tight_layout(); fig.savefig(FIG / "F6_ablation.png", dpi=150); plt.close(fig)
print(sorted(p.name for p in FIG.glob("*.png")))
