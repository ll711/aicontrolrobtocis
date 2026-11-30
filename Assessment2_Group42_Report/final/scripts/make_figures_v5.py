"""Figures for the Group 42 whole-project report (column width, 300 dpi).

usage: python make_figures_v4.py <RoboticsScienceAndSystems-main> <seven_route_logs_dir> <analysis_dir> <out_dir>
Reads only raw logs / archived CSVs; writes PNGs to <out_dir>.
"""
import json, math, os, sys
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
from matplotlib import font_manager as fm
for _f in ("lmsans10-regular.otf", "lmsans10-bold.otf", "lmsans10-oblique.otf"):
    _p = os.path.join("/usr/share/texmf/fonts/opentype/public/lm", _f)
    if os.path.exists(_p):
        fm.fontManager.addfont(_p)

REPO, LOGS, ANA, OUT = sys.argv[1:5]
os.makedirs(OUT, exist_ok=True)
INK, INK2, GRID = "#1a1a1a", "#666666", "#e6e6e6"
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
plt.rcParams.update({
    "font.family": ["Latin Modern Sans", "DejaVu Sans"], "mathtext.fontset": "dejavusans", "font.size": 7, "axes.titlesize": 7.2, "axes.labelsize": 7,
    "xtick.labelsize": 6.3, "ytick.labelsize": 6.3, "axes.edgecolor": INK2, "axes.labelcolor": INK,
    "xtick.color": INK2, "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.5, "legend.frameon": False,
    "legend.fontsize": 6.3, "lines.linewidth": 1.3,
})
COLW = 3.32  # inches, one column

# ------------------------------------------------------------------ Figure 1: seven routes
traj = json.load(open(f"{ANA}/seven_route_traj.json"))
met = {m["route"]: m for m in json.load(open(f"{ANA}/seven_route_metrics.json"))}
order = ["straight", "reverse", "left_angle", "rotate_start", "closed_square", "s_curve", "crossing"]
label = {"straight": "1 Straight", "reverse": "2 Reverse", "left_angle": "3 Left angle",
         "rotate_start": "4 Rotate start", "closed_square": "5 Square",
         "s_curve": "6 S-curve", "crossing": "7 Crossing"}
fig, axes = plt.subplots(2, 4, figsize=(COLW, 1.95))
axes = axes.ravel()
for i, k in enumerate(order):
    ax = axes[i]
    sim, real = np.array(traj[k]["sim"]), np.array(traj[k]["real"])
    ax.plot(sim[:, 0], sim[:, 1], color=BLUE, lw=1.6, solid_capstyle="round")
    ax.plot(real[:, 0], real[:, 1], color=INK, lw=0.9, ls=(0, (3, 1.6)))
    ax.plot(*sim[1], marker="o", ms=3.2, mfc="white", mec=INK, mew=0.8, zorder=5)
    span = max(np.ptp(np.r_[sim[:, 0], real[:, 0]]), np.ptp(np.r_[sim[:, 1], real[:, 1]]), 60)
    L = 0.27 * span
    for (x, y, h), col in ((met[k]["sim_end"], BLUE), (met[k]["real_end"], INK)):
        x0, y0 = (sim[-1] if col == BLUE else real[-1])
        tip = (x0 + L * math.cos(math.radians(h)), y0 + L * math.sin(math.radians(h)))
        ax.plot(*tip, alpha=0)                      # keep the arrow tip inside the panel limits
        ax.annotate("", xy=tip, xytext=(x0, y0), annotation_clip=False,
                    arrowprops=dict(arrowstyle="-|>", color=col, lw=1.0, mutation_scale=7), zorder=6)
    ax.set_aspect("equal", adjustable="datalim")
    ax.margins(0.18)
    ax.set_xticks([]); ax.set_yticks([]); ax.grid(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_visible(False)
    d = met[k]["heading_diff_deg"]
    ax.set_title(label[k], loc="left", pad=7.0, fontsize=6.0, color=INK)
    ax.text(0, 1.0, f"Δψ = {d:+.0f}°".replace("-", "−"), transform=ax.transAxes, fontsize=5.6,
            color=ORANGE if abs(d) > 30 else INK2, va="bottom")
axes[7].axis("off")
h = [plt.Line2D([], [], color=BLUE, lw=1.6, label="Digital twin"),
     plt.Line2D([], [], color=INK, lw=0.9, ls=(0, (3, 1.6)), label="Robot (odometry)"),
     plt.Line2D([], [], color=INK2, marker="o", mfc="white", ls="", ms=3.2, label="Start"),
     FancyArrowPatch((0, 0), (1, 0), arrowstyle="-|>", color=INK2, label="Final heading")]
axes[7].legend(handles=h[:3] + [plt.Line2D([], [], color=INK2, marker=r"$\rightarrow$", ls="", ms=7, label="Final heading")],
               loc="center left", bbox_to_anchor=(-0.15, 0.45), fontsize=5.6, handlelength=1.6, labelspacing=0.35)
fig.tight_layout(pad=0.2, h_pad=0.3, w_pad=0.3)
fig.savefig(f"{OUT}/fig1_seven_routes.png", dpi=300)
plt.close(fig)

# ------------------------------------------------------------------ Figure 2: implementation diagram
fig, ax = plt.subplots(figsize=(COLW, 1.85))
ax.set_xlim(0, 100); ax.set_ylim(0, 62); ax.axis("off")
def box(x, y, w, h, txt, fc="#ffffff", ec=INK2, fs=5.7):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.25,rounding_size=1.2", fc=fc, ec=ec, lw=0.6))
    ax.text(x + w / 2, y + h / 2, txt, ha="center", va="center", fontsize=fs, color=INK, linespacing=1.15)
def arr(p0, p1, col=INK2, ls="-", rad=0.0):
    ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle="-|>", mutation_scale=6, color=col, lw=0.7, ls=ls,
                                 connectionstyle=f"arc3,rad={rad}"))
XL, XR, W = 5, 55, 40
ax.text(XL + W / 2, 59, "Robot: StampC3 (C++) + 32U4", fontsize=6.3, fontweight="bold", color=INK, ha="center", va="center")
ax.text(XR + W / 2, 59, "Digital twin: Processing (Java)", fontsize=6.3, fontweight="bold", color=BLUE, ha="center", va="center")
shared = "#eef3fb"
box(XL, 44, W, 10, "Tree1 every 50 ms: FORWARD,\nROTATE, REVERSE or STOP", shared)
box(XR, 44, W, 10, "Same Tree1 and Tree2\n(Java port, same weights)", shared)
box(XL, 30, W, 10, "Tree2: ΔPWM = R − L, plus\nminimum-drive rules (v1/v2)", shared)
box(XR, 30, W, 10, "Motor model: ideal | fitted\n22–41 PWM | fit + dead band", "#fff4ec")
box(XL, 16, W, 10, "Motors and wheel encoders\n(358.3 counts per rev)")
box(XR, 16, W, 10, "Kinematics, 10 ms step\n(no inertia, no slip)")
box(XL, 2, W, 10, "Odometry, r = 16 mm,\nb = 90 mm, 10 ms")
box(XR, 2, W, 10, "Same odometry\nequations")
for x in (XL + W / 2, XR + W / 2):
    arr((x, 44), (x, 40.6)); arr((x, 30), (x, 26.6)); arr((x, 16), (x, 12.6))
arr((XL - 0.6, 7), (XL - 0.6, 49), rad=-0.45)
arr((XR + W + 0.6, 7), (XR + W + 0.6, 49), rad=0.45)
arr((XL + W + 0.6, 35), (XR - 0.6, 35), col=ORANGE, ls="--")
ax.text(50, 41.8, "logged PWM\n(replay)", fontsize=5.0, color=ORANGE, ha="center", va="center", linespacing=1.0)
fig.tight_layout(pad=0.1)
fig.savefig(f"{OUT}/fig2_implementation.png", dpi=300)
plt.close(fig)

# ------------------------------------------------------------------ Figure 3: motor speed model vs independent runs
chk = json.load(open(f"{ANA}/speed_odometry_checks.json"))
def cal(p, left, mode):
    g, b, lo, hi = ((3.8411934515949979, -29.623763378566704, 22, 41) if left else
                    (3.6021909445710736, -23.596223709593474, 25, 41))
    p = np.asarray(p, float)
    out = np.where(p < 0, 1.25 * p, np.where(p > hi, p * (g * hi + b) / hi, np.where(p < lo, p * (g * lo + b) / lo, g * p + b)))
    return out
fig, ax = plt.subplots(figsize=(COLW, 2.05))
ax.axvspan(22, 41, color="#f3f3f3", lw=0, zorder=0)
ax.text(31.5, 165, "fit support\n22–41 PWM", ha="center", fontsize=5.8, color=INK2)
for side, mk in (("left", "o"), ("right", "s")):
    b = pd.read_csv(f"{REPO}/simulation-results/dynamics-calibration/identification/{side}_pwm_bins.csv")
    b = b[b["size"] >= 30]
    ax.scatter(b.pwm_bin, b["median"], s=5, marker=mk, color="#b5b5b5", lw=0, zorder=2)
p = np.linspace(-45, 90, 271)
ax.plot(p, 1.25 * p, color=BLUE, lw=1.4, label="Ideal model (1.25 mm/s per PWM)")
ax.plot(p, (cal(p, True, "") + cal(p, False, "")) / 2, color=ORANGE, lw=1.4, ls="--",
        label="Fitted model as deployed (mean of wheels)")
ev = [("straight_26nov", "26 Nov straight"), ("reverse_26nov", "26 Nov reverse"),
      ("stallA_approach_25nov", "25 Nov run A"), ("stallB_approach_25nov", "25 Nov run B")]
for key, lab in ev:
    for w, mk in (("L", "o"), ("R", "s")):
        d = chk[key][w]
        ax.scatter(d["median_pwm"], d["measured_mm_s"], s=16, marker=mk, facecolor="white", edgecolor=INK, lw=0.9, zorder=4)
ax.annotate("reverse: model −44,\nmeasured −100 mm/s", xy=(-35, -100), xytext=(-30, 95), fontsize=5.8, color=INK,
            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.5))
ax.annotate("80 PWM: ideal 100,\nfit 236–256, measured\n269–278 mm/s", xy=(80, 272), xytext=(5, 250), fontsize=5.8, color=INK,
            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.5))
h, l = ax.get_legend_handles_labels()
h += [plt.Line2D([], [], color="#b5b5b5", marker="o", ls="", ms=3),
      plt.Line2D([], [], color=INK, marker="o", mfc="white", ls="", ms=4)]
l += ["Calibration data, 17–19 Nov (bin medians)", "Independent runs (○ left, □ right wheel)"]
ax.legend(h, l, loc="lower right", fontsize=5.6, handlelength=1.8, borderaxespad=0.2)
ax.set_xlabel("Wheel command (PWM)")
ax.set_ylabel("Wheel speed (mm/s)")
ax.set_xlim(-45, 90); ax.set_ylim(-190, 310)
ax.axhline(0, color=INK2, lw=0.5); ax.axvline(0, color=INK2, lw=0.5)
fig.tight_layout(pad=0.2)
fig.savefig(f"{OUT}/fig3_motor_speed.png", dpi=300)
plt.close(fig)

# ------------------------------------------------------------------ Figure 4: post-turn stall replay
RUNS = [("1795627750891", "Run A (rotate limit 45)", 1.15), ("1795627938649", "Run B (rotate limit 60)", 1.156)]
MODELS = [("ideal", "Ideal", BLUE, "-"), ("calibrated", "Fitted", ORANGE, "--"), ("deadzone", "Fitted + dead band 20/23", AQUA, "-.")]
fig, axes = plt.subplots(1, 2, figsize=(COLW, 1.7), sharey=True)
for c, (rid, title, onset) in enumerate(RUNS):
    d = pd.read_csv(f"{REPO}/hardware_tests/tree2_physical_runs/physical-{rid}.csv")
    t0 = d[d.signal == 1].t_ms.iloc[0]
    ax = axes[c]
    for key, lab, col, ls in MODELS:
        r = pd.read_csv(f"{REPO}/simulation-results/tree2-stall-fix/physical/open_loop_replay/physical-{rid}_{key}.csv")
        r["t"] = (r.t_ms - t0) / 1000
        w = r[r.t <= 3.0]
        ax.plot(w.t, np.degrees(np.unwrap(w.model_yaw_rad)), color=col, ls=ls, lw=1.3)
    w = r[r.t <= 3.0]
    ax.plot(w.t, np.degrees(np.unwrap(w.logged_yaw_rad)), color=INK, lw=2.0)
    ax.axvline(onset, color=INK2, lw=0.6, ls=(0, (1, 2)))
    ax.text(onset + 0.05, 92, "last count\nchange", fontsize=5.5, color=INK2, va="top")
    ax.set_title(title, loc="left", pad=2)
    ax.set_xlim(0, 3); ax.set_ylim(-10, 100)
    if c == 0:
        ax.set_ylabel("Heading (°, CCW +)")
fig.supxlabel("Time from first active sample (s)", fontsize=7, y=0.12)
h = [plt.Line2D([], [], color=INK, lw=2.0, label="Robot odometry")] + \
    [plt.Line2D([], [], color=c_, ls=s_, lw=1.3, label=l_) for _, l_, c_, s_ in MODELS]
fig.legend(handles=h, loc="lower center", ncol=4, fontsize=5.5, handlelength=1.8, columnspacing=0.8, bbox_to_anchor=(0.5, -0.02))
fig.tight_layout(rect=(0, 0.13, 1, 1), pad=0.2, w_pad=0.6)
fig.savefig(f"{OUT}/fig4_stall_replay.png", dpi=300)
plt.close(fig)
print("figures written to", OUT)
