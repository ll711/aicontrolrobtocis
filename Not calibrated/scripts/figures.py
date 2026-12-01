#!/usr/bin/env python3
"""Figures: trajectories, error curves and metric comparisons (PNG, English labels)."""
from pathlib import Path
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import metrics as M

ROOT = M.ROOT; FIG = ROOT / "figures"; FIG.mkdir(exist_ok=True)
C = {"phys_cal": "#222222", "phys_unc": "#999999", "uncalibrated": "#D55E00", "calibrated": "#0072B2", "route": "#cccccc"}
plt.rcParams.update({"font.size": 8.5, "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 1.5})
NAMES = list(M.SCEN)
LAB = [M.SCEN[n].replace(" ", "\n") for n in NAMES]
xs = np.arange(len(NAMES))


def physical_xy(name, ref):
    w, _ = M.physical(name)
    return M.odometry(w.encoder_left.to_numpy(float), w.encoder_right.to_numpy(float), w.x_mm[0], w.y_mm[0], w.yaw_rad[0], *M.GEOM[ref])


def trajectories(cond, title, fname):
    fig, axs = plt.subplots(2, 4, figsize=(13, 6.4)); axs = axs.ravel()
    for k, name in enumerate(NAMES):
        ax = axs[k]; v = M.route(name)
        ax.plot(v[:, 0], v[:, 1], color=C["route"], lw=4, label="reference route")
        for ref, col, ls, lab in (("calibrated", C["phys_cal"], "-", "physical, counts x 16.85/86.888"),
                                  ("uncalibrated", C["phys_unc"], "--", "physical, logged pose (16/90)")):
            x, y, _ = physical_xy(name, ref)
            ax.plot(x, y, color=col, lw=1.4, ls=ls, label=lab)
        for twin in ("uncalibrated", "calibrated"):
            t = pd.read_csv(ROOT / f"results/raw/closed_loop/{twin}/{cond}/team_{name}.csv")
            ax.plot(t.x_mm, t.y_mm, color=C[twin], lw=1.4, label=f"{twin} twin")
        ax.set_title(M.SCEN[name]); ax.set_aspect("equal", adjustable="datalim")
    axs[-1].axis("off"); h, l = axs[0].get_legend_handles_labels(); axs[-1].legend(h, l, loc="center", frameon=False)
    fig.suptitle(title, fontsize=10); fig.tight_layout(); fig.savefig(FIG / fname, dpi=150); plt.close(fig)


trajectories("fw1126", "Ideal environment: physical runs of 2026-11-26 vs both twins (firmware estimator 16/90)", "F1_trajectories_three_way.png")
trajectories("phys_fw1126", "PHYSICAL environment: physical runs of 2026-11-26 vs both twins (firmware estimator 16/90)",
             "F5_trajectories_three_way_physical_env.png")

# 2. replay error curves (open loop, same logged commands): ideal motor map vs physical environment
S = np.load(ROOT / "results/comparison/replay_series.npy", allow_pickle=True).item()
fig, axs = plt.subplots(2, 7, figsize=(15, 4.8))
for k, name in enumerate(NAMES):
    x, y, th = physical_xy(name, "calibrated")
    for rdir, ls in (("replay", ":"), ("replay_phys_data", "-")):
        for twin in ("uncalibrated", "calibrated"):
            s = S[f"{rdir}|{twin}|{name}"]; n = min(len(x), len(s["x"]))
            e = np.hypot(s["x"][:n] - x[:n], s["y"][:n] - y[:n]); he = np.degrees(M.wrap(s["th"][:n] - th[:n]))
            lab = f"{twin}, {'physical env.' if rdir != 'replay' else 'motor map only'}"
            axs[0, k].plot(s["t"][:n] / 1000, e, color=C[twin], ls=ls, label=lab)
            axs[1, k].plot(s["t"][:n] / 1000, he, color=C[twin], ls=ls)
    axs[0, k].set_title(M.SCEN[name], fontsize=8.5); axs[1, k].set_xlabel("time (s)")
axs[0, 0].set_ylabel("position error (mm)"); axs[1, 0].set_ylabel("heading error (deg)"); axs[0, 0].legend(frameon=False, fontsize=6.5)
fig.suptitle("Open-loop replay of the physical PWM commands: twin minus physical (counts x calibrated geometry)", fontsize=10)
fig.tight_layout(); fig.savefig(FIG / "F2_replay_error_curves.png", dpi=150); plt.close(fig)

# 3. metric comparison bars (physical environment) + hand-push reference
R = pd.read_csv(ROOT / "results/metrics/replay_prediction.csv"); R = R[R.replay == "replay_phys_data"]
CLv = pd.read_csv(ROOT / "results/comparison/closed_loop_vs_physical_phys_fw1126.csv")
HP = pd.read_csv(ROOT / "results/metrics/hand_push_odometry_validation.csv")
fig, axs = plt.subplots(1, 4, figsize=(15, 3.6)); w = 0.38
for i, twin in enumerate(("uncalibrated", "calibrated")):
    r = R[R.twin == twin].set_index("route").loc[NAMES]
    axs[0].bar(xs + (i - 0.5) * w, r.count_error_left_pct.abs() / 2 + r.count_error_right_pct.abs() / 2, w, color=C[twin], label=twin)
    axs[1].bar(xs + (i - 0.5) * w, r.final_heading_err_vs_calibrated_deg.abs(), w, color=C[twin])
    c = CLv[CLv.source == f"{twin} twin"].set_index("scenario").loc[[M.SCEN[n] for n in NAMES]]
    axs[2].bar(xs + (i - 0.5) * w, c.end_gap_vs_phys_calibrated_mm, w, color=C[twin])
for ax, t in zip(axs[:3], ("Physical env. replay: |wheel count error| (%)\n(geometry-free measurement)",
                          "Physical env. replay: |final heading error| (deg)\nvs counts x calibrated geometry",
                          "Physical env. closed loop (firmware 16/90): end gap\nto physical end, counts x calibrated geometry (mm)")):
    ax.set_xticks(xs); ax.set_xticklabels(LAB, fontsize=7); ax.set_title(t, fontsize=8.5)
axs[0].legend(frameon=False)
groups = ["straight_100", "straight_200", "turn_180"]
for i, twin in enumerate(("uncalibrated", "calibrated")):
    v = [float(HP[(HP.twin == twin) & (HP.dataset == g)].rmse.iloc[0]) for g in groups]
    axs[3].bar(np.arange(3) + (i - 0.5) * w, v, w, color=C[twin])
axs[3].set_xticks(range(3)); axs[3].set_xticklabels(["100 mm\n(mm)", "200 mm\n(mm)", "180 deg turn\n(deg)"], fontsize=7)
axs[3].set_title("Hand-pushed trials vs ruler / paper axis\nodometry RMSE (external reference)", fontsize=8.5)
fig.tight_layout(); fig.savefig(FIG / "F3_metric_comparison.png", dpi=150); plt.close(fig)

# 4. closed-loop path metrics: both twins in both environments next to the physical readings
T = pd.read_csv(ROOT / "results/comparison/three_way_path_metrics.csv")
srcs = [("Physical robot (counts x calibrated geometry)", C["phys_cal"], None), ("Physical robot (counts x uncalibrated geometry = logged pose)", C["phys_unc"], None),
        ("Uncalibrated twin, ideal env., native", C["uncalibrated"], "//"), ("Calibrated twin, ideal env., native", C["calibrated"], "//"),
        ("Uncalibrated twin, physical env., native", C["uncalibrated"], None), ("Calibrated twin, physical env., native", C["calibrated"], None)]
fig, axs = plt.subplots(1, 3, figsize=(14, 3.8)); w = 0.14
for ax, col, t in zip(axs, ("rmse_mm", "final_position_error_mm", "completion_time_s"), ("cross-track RMSE (mm)", "final position error (mm)", "completion time (s)")):
    for i, (s, c, hatch) in enumerate(srcs):
        v = T[T.source == s].set_index("scenario").loc[[M.SCEN[n] for n in NAMES]][col]
        ax.bar(xs + (i - 2.5) * w, v, w, color=c, hatch=hatch, edgecolor="white", label=s.replace("Physical robot", "physical"))
    ax.set_xticks(xs); ax.set_xticklabels(LAB, fontsize=7); ax.set_title(t, fontsize=9)
axs[0].legend(frameon=False, fontsize=6)
fig.tight_layout(); fig.savefig(FIG / "F4_path_metrics.png", dpi=150); plt.close(fig)

# 6. ideal vs physical environment: end gap to the physical robot (firmware 16/90)
fig, ax = plt.subplots(figsize=(8, 3.4)); w = 0.2
for i, (cond, twin, hatch) in enumerate((("fw1126", "uncalibrated", "//"), ("fw1126", "calibrated", "//"),
                                          ("phys_fw1126", "uncalibrated", None), ("phys_fw1126", "calibrated", None))):
    c = pd.read_csv(ROOT / f"results/comparison/closed_loop_vs_physical_{cond}.csv")
    c = c[c.source == f"{twin} twin"].set_index("scenario").loc[[M.SCEN[n] for n in NAMES]]
    ax.bar(xs + (i - 1.5) * w, c.end_gap_vs_phys_calibrated_mm, w, color=C[twin], hatch=hatch, edgecolor="white",
           label=f"{twin}, {'ideal' if cond == 'fw1126' else 'physical'} env.")
ax.set_xticks(xs); ax.set_xticklabels(LAB, fontsize=7); ax.set_ylabel("end gap to physical robot (mm)")
ax.legend(frameon=False, fontsize=7); ax.set_title("Closed loop with the 2026-11-26 firmware estimator: ideal vs physical environment", fontsize=9)
fig.tight_layout(); fig.savefig(FIG / "F6_end_gap_ideal_vs_physical_env.png", dpi=150); plt.close(fig)
print(sorted(p.name for p in FIG.glob("*.png")))
