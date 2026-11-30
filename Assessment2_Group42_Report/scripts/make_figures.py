"""Figures for the SEMTM0043 Group 42 scientific report.

Run from a folder containing a link or copy named `repo` that points at
RoboticsScienceAndSystems-main (read-only use; nothing is written there):
    python make_figures.py [repo_dir] [out_dir]

Inputs (unchanged project files):
  hardware_tests/tree2_physical_runs/physical-1795627750891.csv   (Run A)
  hardware_tests/tree2_physical_runs/physical-1795627938649.csv   (Run B)
  simulation-results/tree2-stall-fix/physical/open_loop_replay/physical-<id>_{ideal,calibrated,deadzone}.csv
Time zero = first telemetry sample with signal == 1 (START).
"""
import sys, os
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

REPO = sys.argv[1] if len(sys.argv) > 1 else "repo"
OUT = sys.argv[2] if len(sys.argv) > 2 else "figures"
os.makedirs(OUT, exist_ok=True)

INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"   # validated categorical slots 1-3
ROT_FILL, STALL_FILL = "#ececec", "#f6f6f6"
plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 7.5, "axes.titlesize": 8,
    "axes.labelsize": 7.5, "xtick.labelsize": 7, "ytick.labelsize": 7,
    "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2,
    "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
    "legend.frameon": False, "legend.fontsize": 7, "lines.linewidth": 1.6,
})

RUNS = [("1795627750891", "Run A: forward 80 / rotate limit 45", 1.15),
        ("1795627938649", "Run B: forward 80 / rotate limit 60", 1.156)]
MM_PER_COUNT = 2 * np.pi * 16 / 358.3


def load(rid):
    d = pd.read_csv(f"{REPO}/hardware_tests/tree2_physical_runs/physical-{rid}.csv")
    d["dl"], d["dr"] = d.encoder_left.diff(), d.encoder_right.diff()
    s = d[d.signal == 1].copy()
    t0 = s.t_ms.iloc[0]
    s["t"] = (s.t_ms - t0) / 1000
    rot = s[(s.left_pwm == -s.right_pwm) & (s.left_pwm.abs().isin([45, 60]))]
    return s, t0, (rot.t.iloc[0] - 0.05, rot.t.iloc[-1])


# ---------------------------------------------------------------- Figure 2
fig, axes = plt.subplots(2, 2, figsize=(6.7, 3.15), sharex=True,
                         gridspec_kw={"height_ratios": [1.15, 1]})
for c, (rid, title, onset) in enumerate(RUNS):
    s, t0, (r0, r1) = load(rid)
    w = s[(s.t >= 0.45) & (s.t <= 2.05)]
    t_end = s.t.iloc[-1]
    for row in range(2):
        ax = axes[row, c]
        ax.axvspan(r0, r1, color=ROT_FILL, zorder=0, lw=0)
        ax.axvspan(onset, 2.05, color=STALL_FILL, zorder=0, lw=0, hatch="////", ec="#d9d9d9")
        ax.axhline(0, color=INK2, lw=0.6)
    ax = axes[0, c]
    for y in (20, 23):
        ax.axhline(y, color=INK2, lw=0.7, ls=(0, (1, 2)))
    ax.text(1.12, 25.5, "reported dead band 20 / 23 (unverified)", color=INK2, fontsize=6.2, va="bottom")
    ax.plot(w.t, w.left_pwm, color=BLUE, marker="o", ms=2.6, label="left PWM")
    ax.plot(w.t, w.right_pwm, color=ORANGE, ls="--", marker="s", ms=2.4, label="right PWM")
    lo = s[(s.t > r1)]
    cmd = lo.groupby(["left_pwm", "right_pwm"]).size().idxmax()
    ax.annotate(f"({cmd[0]}, {cmd[1]}) held\nuntil t = {t_end:.2f} s", xy=(1.6, cmd[1]), xytext=(1.5, 55),
                fontsize=6.5, color=INK, arrowprops=dict(arrowstyle="-", color=INK2, lw=0.6))
    ax.text((r0 + r1) / 2, 92, "ROTATE", ha="center", fontsize=6.3, color=INK2)
    rot_v = int(abs(s.loc[(s.t > r0) & (s.t <= r1), "left_pwm"]).max())
    ax.text(r1 + 0.02, -rot_v - 3, "left", color=INK, fontsize=6.5, va="top")
    ax.text(r1 + 0.02, rot_v + 3, "right", color=INK, fontsize=6.5, va="bottom")
    ax.set_ylim(-75, 100)
    ax.set_title(title, loc="left", color=INK)
    if c == 0:
        ax.set_ylabel("PWM command")
    ax = axes[1, c]
    ax.plot(w.t, w.dl, color=BLUE, marker="o", ms=2.6, label="left")
    ax.plot(w.t, w.dr, color=ORANGE, ls="--", marker="s", ms=2.4, label="right")
    ax.text(onset + 0.03, 32, f"no count change for\n{len(s[s.t > onset])} samples ({t_end - onset:.1f} s)",
            fontsize=6.5, color=INK, va="top")
    ax.set_ylim(-40, 60)
    ax.set_xlabel("time since START (s)")
    if c == 0:
        ax.set_ylabel("counts per 50 ms")
    ax.set_xlim(0.45, 2.05)
fig.align_ylabels(axes[:, 0])
handles = [plt.Line2D([], [], color=BLUE, marker="o", ms=3, label="left wheel"),
           plt.Line2D([], [], color=ORANGE, ls="--", marker="s", ms=3, label="right wheel"),
           plt.Rectangle((0, 0), 1, 1, fc=ROT_FILL, label="Tree1 ROTATE (4 samples)"),
           plt.Rectangle((0, 0), 1, 1, fc=STALL_FILL, ec="#d9d9d9", label="stall (both counts constant)")]
fig.legend(handles=handles, loc="lower center", ncol=4, bbox_to_anchor=(0.5, -0.005))
fig.tight_layout(rect=(0, 0.06, 1, 1), h_pad=0.4, w_pad=1.0)
fig.savefig(f"{OUT}/fig2_physical_pwm_encoder.png", dpi=300)
plt.close(fig)

# ---------------------------------------------------------------- Figure 3
MODELS = [("ideal", "ideal (1.25 mm/s per PWM)", BLUE, "-"),
          ("calibrated", "calibrated (static forward fit)", ORANGE, "--"),
          ("deadzone", "calibrated + dead band 20/23", AQUA, "-.")]
SHORT = {"ideal": "ideal", "calibrated": "calibrated", "deadzone": "dead band", "physical": "physical"}
fig, axes = plt.subplots(1, 2, figsize=(6.7, 2.6), sharey=True)
for c, (rid, title, onset) in enumerate(RUNS):
    s, t0, (r0, r1) = load(rid)
    ax = axes[c]
    ax.axvspan(r0, r1, color=ROT_FILL, zorder=0, lw=0)
    ax.axvline(onset, color=INK2, lw=0.7, ls=(0, (1, 2)))
    ax.text(onset + 0.04, 56, "stall onset", fontsize=6.0, color=INK2, rotation=90, va="bottom")
    ends, finals = {}, {}
    for key, lab, col, ls in MODELS:
        r = pd.read_csv(f"{REPO}/simulation-results/tree2-stall-fix/physical/open_loop_replay/physical-{rid}_{key}.csv")
        r["t"] = (r.t_ms - t0) / 1000
        w = r[r.t <= 3.0]
        ax.plot(w.t, np.degrees(w.model_yaw_rad), color=col, ls=ls, lw=1.5)
        finals[key] = np.degrees(r.model_yaw_rad.iloc[-1])
        ends[key] = np.degrees(w.model_yaw_rad.iloc[-1])
    r = pd.read_csv(f"{REPO}/simulation-results/tree2-stall-fix/physical/open_loop_replay/physical-{rid}_ideal.csv")
    r["t"] = (r.t_ms - t0) / 1000
    w = r[r.t <= 3.0]
    ax.plot(w.t, np.degrees(w.logged_yaw_rad), color=INK, lw=2.2)
    ends["physical"] = np.degrees(w.logged_yaw_rad.iloc[-1])
    # end labels with a minimum vertical gap (simple repel)
    order = sorted(ends, key=lambda k: ends[k])
    ys, last = {}, -1e9
    for k in order:
        y = max(ends[k], last + 9.0); ys[k] = y; last = y
    for k in order:
        ax.text(3.04, ys[k], SHORT[k], fontsize=6.4, color=INK, va="center",
                fontweight="bold" if k == "physical" else "normal")
    t_end = r.t.iloc[-1]
    ax.text(0.97, 0.97, f"end of record (t = {t_end:.1f} s)\nphysical {np.degrees(r.logged_yaw_rad.iloc[-1]):.1f}°  "
            f"ideal {finals['ideal']:.1f}°\ncalibrated {finals['calibrated']:.1f}°  dead band {finals['deadzone']:.1f}°",
            transform=ax.transAxes, fontsize=6.2, color=INK, va="top", ha="right",
            bbox=dict(fc="white", ec=GRID, lw=0.6, pad=2.5))
    ax.set_xlim(0, 3.0)
    ax.set_ylim(-10, 150)
    ax.set_title(title, loc="left", color=INK)
    ax.set_xlabel("time since START (s)")
    if c == 0:
        ax.set_ylabel("odometry heading (deg, CCW +)")
handles = [plt.Line2D([], [], color=INK, lw=2.2, label="physical (firmware odometry)")] + \
          [plt.Line2D([], [], color=col, ls=ls, lw=1.5, label=lab) for _, lab, col, ls in MODELS]
fig.legend(handles=handles, loc="lower center", ncol=2, bbox_to_anchor=(0.5, -0.01))
fig.tight_layout(rect=(0, 0.13, 0.96, 1), w_pad=3.0)
fig.savefig(f"{OUT}/fig3_heading_open_loop_replay.png", dpi=300)
plt.close(fig)

# ---------------------------------------------------------------- Figure 1 (pipeline)
fig, ax = plt.subplots(figsize=(6.7, 1.75))
ax.set_xlim(0, 100); ax.set_ylim(0, 26); ax.axis("off")
GROUP_FC, COURSE_FC = "#e3eefb", "#f2f2f2"
W, H = 14.0, 9.5
def box(x, y, txt, fc, w=W, h=H):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.2,rounding_size=0.8", fc=fc, ec=INK2, lw=0.6))
    ax.text(x + w / 2, y + h / 2, txt, ha="center", va="center", fontsize=5.2, color=INK, linespacing=1.2)
def arrow(p0, p1, rad=0.0):
    ax.add_patch(FancyArrowPatch(p0, p1, connectionstyle=f"arc3,rad={rad}", arrowstyle="-|>",
                                 mutation_scale=6, color=INK2, lw=0.7, shrinkA=1, shrinkB=1))
top = 15.0
xs = [0.5, 16.5, 32.5, 48.5, 64.5]
txts = ["Route\n(editor + TCP\nupload)", "1 mm resampling,\nmonotone progress,\n20 mm look-ahead",
        "Tree1 (frozen HAT)\nselects action:\nFWD/ROT/REV/STOP", "Tree2: 12-leaf CART\nΔ = R − L (PWM)\nbase = F·cosδ·k·s",
        "allocation\nL = base − Δ/2\nR = base + Δ/2"]
for x, t in zip(xs, txts):
    box(x, top, t, GROUP_FC)
for a, b in zip(xs[:-1], xs[1:]):
    arrow((a + W + 0.3, top + H / 2), (b - 0.3, top + H / 2))
box(83, top, "real robot:\nI²C → 32U4\nmiddleware → motors", COURSE_FC, w=16)
box(83, 2.0, "Digital Twin motor\nmodel: ideal, calib-\nrated or dead band", GROUP_FC, w=16)
arrow((78.8, top + H / 2), (82.7, top + H / 2))
arrow((78.8, top + 1.5), (86, 2.0 + H + 0.3), rad=0.0)
box(37, 2.0, "encoders → odometry (x, y, θ)\nr = 16 mm, track 90 mm, 358.3 counts/rev\n10 ms update; decisions every 50 ms",
    COURSE_FC, w=36)
arrow((82.7, 2.0 + H / 2), (73.4, 2.0 + H / 2))
arrow((94, top - 0.3), (73.4, 2.0 + H - 1.2), rad=0.12)
arrow((36.6, 2.0 + H / 2), (23.5, top - 0.3), rad=-0.2)
ax.add_patch(plt.Rectangle((1, 7.2), 2.0, 2.0, fc=COURSE_FC, ec=INK2, lw=0.5))
ax.text(3.8, 8.2, "course-provided template", fontsize=5.3, va="center", color=INK)
ax.add_patch(plt.Rectangle((1, 3.6), 2.0, 2.0, fc=GROUP_FC, ec=INK2, lw=0.5))
ax.text(3.8, 4.6, "group-developed / modified", fontsize=5.3, va="center", color=INK)
fig.savefig(f"{OUT}/fig1_pipeline.png", dpi=300, bbox_inches="tight", pad_inches=0.02)
plt.close(fig)
print("figures written to", OUT)
