"""Before/after figures and right-angle animations for the post-fix path validation.
Original controller = blue, feasibility controller = orange (fixed categorical order);
left wheel solid, right wheel dashed. Usage:
  plot_tree2_postfix.py routes --config A_45_35 [--dynamics ideal]
  plot_tree2_postfix.py summary
  plot_tree2_postfix.py animate --config A_45_35 --dynamics deadzone_20_23 --scenario right_angle
"""
import argparse, sys
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import animation, gridspec

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from tree2_postfix_metrics import markers  # noqa: E402

OUT = ROOT / "simulation-results/tree2-postfix-path-validation"
FIG = OUT / "figures"
COL = {"original": "#257de0", "feasibility": "#f47230", "fix_v1": "#f47230", "fix_v2": "#00b894"}
LAB = {"original": "original (layer off)", "feasibility": "feasibility layer on", "fix_v1": "fix v1 (forward lift/pivot)",
       "fix_v2": "fix v2 (+ reverse, spin)"}
CTLS = ("original", "feasibility")
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
ACTIONS = ["STOP", "FORWARD", "ROTATE", "REVERSE"]
STATUS = {0: "n/a", 1: "UNCHANGED", 2: "LIFT", 3: "PIVOT", 4: "IDLE", 5: "SPIN"}
plt.rcParams.update({"font.size": 8, "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.grid": True, "grid.color": GRID, "grid.linewidth": .6,
                     "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False,
                     "lines.linewidth": 1.6})


def load(cfg, dyn, ctl, scenario):
    f = OUT / "rollouts" / cfg / dyn / ctl
    trace = pd.read_csv(f / f"{scenario}.csv")
    routes = pd.read_csv(f / "routes.csv"); route = routes[routes.scenario.eq(scenario)][["x_mm", "y_mm"]].to_numpy()
    summ = pd.read_csv(f / "summary.csv").set_index("scenario").loc[scenario]
    return trace, route, summ


def route_figure(cfg, dyn, scenario, metrics):
    fig = plt.figure(figsize=(15, 9.5))
    gs = gridspec.GridSpec(6, 2, width_ratios=[1.05, 1.6], hspace=.45, wspace=.18)
    ax_xy = fig.add_subplot(gs[:, 0])
    axes = [fig.add_subplot(gs[i, 1]) for i in range(6)]
    for ax in axes[1:]: ax.sharex(axes[0])
    ends = {c: load(cfg, dyn, c, scenario)[0].t_ms.iloc[-1] / 1000 for c in CTLS}
    finite = [e for e in ends.values() if e < 299]
    tmax = min(30.0, (max(finite) + 5.0) if finite else 30.0); clipped = max(ends.values()) > tmax
    drawn_route = False; lines = []
    offs = {c: (k - (len(CTLS) - 1) / 2) * 0.12 for k, c in enumerate(CTLS)}
    for ctl in CTLS:
        tr, route, summ = load(cfg, dyn, ctl, scenario)
        c = COL[ctl]; t = tr.t_ms / 1000
        if not drawn_route:
            ax_xy.plot(route[:, 0], route[:, 1], color=INK2, lw=1.2, ls=":", label="target route")
            ax_xy.plot(route[-1, 0], route[-1, 1], marker="*", ms=12, color=INK, ls="none", label="goal")
            drawn_route = True
        res = "PASS" if summ.success else summ.reason
        ax_xy.plot(tr.x_mm, tr.y_mm, color=c, label=f"{LAB[ctl]}: {res}, {summ.seconds:.1f} s, end {summ.goal_error_mm:.1f} mm")
        mk = markers(tr, tr)
        ax_xy.plot(tr.x_mm[mk["turn_onset"]], tr.y_mm[mk["turn_onset"]], "^", color=c, ms=7, mfc="white", mew=1.5)
        ax_xy.plot(tr.x_mm[mk["rotate_to_forward"]], tr.y_mm[mk["rotate_to_forward"]], "s", color=c, ms=6, mfc="white", mew=1.5)
        i = mk["max_deviation"]; ax_xy.plot(tr.x_mm[i], tr.y_mm[i], "X", color=c, ms=10, mec=INK, mew=.6)
        ax_xy.plot(tr.x_mm.iloc[-1], tr.y_mm.iloc[-1], "o", color=c, ms=8, mec=INK, mew=.8)
        ax_xy.annotate(f"max {abs(tr.signed_cross_mm[i]):.1f} mm", (tr.x_mm[i], tr.y_mm[i]), xytext=(6, -12 if ctl == "original" else 6),
                       textcoords="offset points", fontsize=7, color=c)
        axes[0].step(t, tr.left_pwm, where="post", color=c); axes[0].step(t, tr.right_pwm, where="post", color=c, ls="--")
        axes[1].plot(t, np.degrees(tr.yaw), color=c); axes[1].plot(t, -np.degrees(tr.angle_rad), color=c, ls="--", lw=1)
        dl = tr.left_count.diff().fillna(0); dr = tr.right_count.diff().fillna(0)
        axes[2].step(t, dl, where="post", color=c); axes[2].step(t, dr, where="post", color=c, ls="--")
        axes[3].plot(t, tr.signed_cross_mm, color=c)
        off = offs[ctl]
        axes[4].step(t, tr.action.map({a: i for i, a in enumerate(ACTIONS)}) + off, where="post", color=c)
        axes[5].step(t, tr.feasibility_status + off, where="post", color=c)
        if ctl == CTLS[-1]:
            b = np.maximum(tr.boost_left, tr.boost_right)
            if b.max() > 0:
                ax2 = axes[5].twinx(); ax2.step(t, b, where="post", color="#f2a600"); ax2.set_ylabel("stall boost", color="#f2a600")
        lines.append(ctl)
    # marker legend (shape only)
    for m, l in (("^", "turn onset (|heading err| > 15 deg)"), ("s", "ROTATE -> FORWARD"), ("X", "max lateral deviation"), ("o", "final stop")):
        ax_xy.plot([], [], m, color=INK2, mfc="white" if m in "^s" else INK2, label=l)
    ax_xy.set_aspect("equal", adjustable="datalim"); ax_xy.set_xlabel("x (mm)"); ax_xy.set_ylabel("y (mm)")
    ax_xy.legend(fontsize=7, loc="best")
    ax_xy.set_title(f"{scenario} | PWM set {cfg} | dynamics {dyn}", loc="left", fontsize=10, color=INK)
    m = metrics.set_index("controller")
    txt = "\n".join(f"{c}: RMSE {m.loc[c,'tracking_rmse_mm']:.1f} mm, max lat {m.loc[c,'max_lateral_deviation_mm']:.1f} mm, "
                    f"overshoot {m.loc[c,'heading_overshoot_deg']:.1f} deg, osc {int(m.loc[c,'post_turn_oscillations'])}, "
                    f"stall {m.loc[c,'stall_s']:.1f} s, R<->F {int(m.loc[c,'rotate_forward_transitions'])}, L<->P {int(m.loc[c,'lift_pivot_switches'])}"
                    for c in CTLS)
    ax_xy.text(0.0, -0.13, txt, transform=ax_xy.transAxes, fontsize=7, color=INK, va="top")
    axes[0].axhspan(-20, 20, color=COL["original"], alpha=.05, lw=0); axes[0].axhspan(-23, 23, color=COL["feasibility"], alpha=.05, lw=0)
    for ax, y in zip(axes, ["PWM (L solid, R dashed)", "yaw (solid) / Tree1 err CCW (dashed), deg", "encoder counts / 50 ms",
                            "signed lateral error (mm)", "Tree1 state", "feasibility status"]):
        ax.set_ylabel(y, fontsize=7)
    axes[4].set_yticks(range(4), ACTIONS); axes[5].set_yticks(range(6), [STATUS[i] for i in range(6)])
    axes[0].set_xlim(0, tmax); axes[5].set_xlabel("time (s)" + (f"  (first {tmax:.0f} s shown; longer run continues to {max(ends.values()):.0f} s, full trace in CSV)" if clipped else ""))
    for c in CTLS: axes[0].plot([], [], color=COL[c], label=LAB[c])
    axes[0].legend(ncol=len(CTLS), fontsize=7, loc="upper right")
    out = FIG / cfg / dyn; out.mkdir(parents=True, exist_ok=True)
    fig.savefig(out / f"{scenario}.png", dpi=85, bbox_inches="tight"); plt.close(fig)


def routes(a):
    met = pd.read_csv(OUT / "all_runs_metrics.csv")
    n = 0
    for dyn in sorted(met.dynamics.unique()):
        if a.dynamics and dyn != a.dynamics: continue
        for sc in met.scenario.unique():
            if a.scenario and sc != a.scenario: continue
            route_figure(a.config, dyn, sc, met[(met.config == a.config) & (met.dynamics == dyn) & (met.scenario == sc)]); n += 1
    print("figures", n)


def summary(a):
    g = pd.read_csv(OUT / "group_summary.csv")
    cfgs = list(dict.fromkeys(g.config)); dyns = list(dict.fromkeys(g.dynamics))
    fig, axes = plt.subplots(1, len(cfgs), figsize=(16, 3.6), sharey=True)
    for ax, cfg in zip(axes, cfgs):
        x = np.arange(len(dyns)); w = .38
        w = .8 / len(CTLS)
        for i, ctl in enumerate(CTLS):
            v = [int(g[(g.config == cfg) & (g.dynamics == d) & (g.controller == ctl)].passed.iloc[0]) for d in dyns]
            ax.bar(x + (i - (len(CTLS) - 1) / 2) * w, v, w * .92, color=COL[ctl], label=LAB[ctl])
        ax.set_xticks(x, [d.replace("deadzone_", "dz ") for d in dyns], rotation=25, ha="right")
        ax.set_title(f"PWM set {cfg}", loc="left", fontsize=10, color=INK); ax.set_ylim(0, 17); ax.grid(axis="x", visible=False)
    axes[0].set_ylabel("routes passed of 17 (strict 5 mm)"); axes[0].legend(fontsize=7, loc="upper left")
    FIG.mkdir(parents=True, exist_ok=True); fig.tight_layout(); fig.savefig(FIG / "summary_pass_counts.png", dpi=130); plt.close(fig)
    # accuracy vs completion
    fig, axes = plt.subplots(1, 3, figsize=(15, 3.8))
    for k, (col, lab) in enumerate((("tracking_rmse_mm_median", "median tracking RMSE (mm)"), ("max_lateral_mm", "max lateral deviation (mm)"),
                                     ("rotate_forward_switches", "ROTATE<->FORWARD switches (17 routes)"))):
        ax = axes[k]
        for i, ctl in enumerate(CTLS):
            for j, cfg in enumerate(cfgs):
                s = g[(g.config == cfg) & (g.controller == ctl)]
                ax.plot(s.passed, s[col], marker="osD^"[j], ls="none", ms=7, color=COL[ctl], mfc=COL[ctl] if i else "white",
                        label=f"{ctl[:4]} {cfg}" if k == 0 else None)
        ax.set_xlabel("routes passed of 17"); ax.set_ylabel(lab)
    axes[0].legend(fontsize=6, ncol=2); fig.tight_layout(); fig.savefig(FIG / "summary_tradeoffs.png", dpi=130); plt.close(fig)
    print("summary figures written")


def robot_patch(ax, color):
    body, = ax.plot([], [], color=color, lw=2); head, = ax.plot([], [], color=color, lw=2.5)
    trail, = ax.plot([], [], color=color, lw=1.2, alpha=.8)
    return body, head, trail


def animate(a):
    data = {ctl: load(a.config, a.dynamics, ctl, a.scenario) for ctl in CTLS}
    tmax = min(max(d[0].t_ms.iloc[-1] for d in data.values()) / 1000, a.seconds)
    fig, axes = plt.subplots(1, len(CTLS), figsize=(5.5 * len(CTLS), 5.6))
    route = data["original"][1]; arts = {}
    for ax, ctl in zip(axes, data):
        ax.plot(route[:, 0], route[:, 1], color=INK2, ls=":", lw=1.2); ax.plot(route[-1, 0], route[-1, 1], "*", color=INK, ms=12)
        ax.set_xlim(route[:, 0].min() - 40, route[:, 0].max() + 60); ax.set_ylim(route[:, 1].min() - 40, route[:, 1].max() + 40)
        ax.set_aspect("equal"); ax.set_title(LAB[ctl], loc="left", color=COL[ctl], fontsize=11)
        arts[ctl] = robot_patch(ax, COL[ctl]) + (ax.text(0.02, 0.97, "", transform=ax.transAxes, va="top", fontsize=8, family="monospace", color=INK),)
    fig.suptitle(f"{a.scenario}, PWM set {a.config}, dynamics {a.dynamics} (simulation, 50 ms frames)", x=.01, ha="left", fontsize=10)
    th = np.linspace(0, 2 * np.pi, 40); r = 50

    def frame(k):
        out = []
        for ctl, (tr, _, summ) in data.items():
            i = min(k, len(tr) - 1); row = tr.iloc[i]
            body, head, trail, txt = arts[ctl]
            body.set_data(row.x_mm + r / 2 * np.cos(th), row.y_mm + r / 2 * np.sin(th))
            head.set_data([row.x_mm, row.x_mm + r * .7 * np.cos(row.yaw)], [row.y_mm, row.y_mm + r * .7 * np.sin(row.yaw)])
            trail.set_data(tr.x_mm[:i + 1], tr.y_mm[:i + 1])
            stalled = row.running == 1 and row.left_mm_s == 0 and row.right_mm_s == 0 and (row.left_pwm or row.right_pwm)
            txt.set_text(f"t {row.t_ms/1000:5.2f} s  {row.action:<7}\nPWM L {int(row.left_pwm):4d}  R {int(row.right_pwm):4d}\n"
                         f"layer {STATUS.get(int(row.feasibility_status), '?'):<9}\nerr {-np.degrees(row.angle_rad):6.1f} deg\n"
                         + ("WHEELS STALLED" if stalled else "") + ("\nFINISHED: " + ("PASS" if summ.success else summ.reason) if i == len(tr) - 1 else ""))
            out += [body, head, trail, txt]
        return out
    n = int(tmax / 0.05) + 1
    anim = animation.FuncAnimation(fig, frame, frames=range(0, n, 2), blit=True)
    out = FIG / "animations"; out.mkdir(parents=True, exist_ok=True)
    name = f"{a.scenario}_{a.config}_{a.dynamics}"
    anim.save(out / f"{name}.gif", writer=animation.PillowWriter(fps=10), dpi=70)
    anim.save(out / f"{name}.mp4", writer=animation.FFMpegWriter(fps=10), dpi=100)
    plt.close(fig); print("animation", name)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("what", choices=["routes", "summary", "animate"])
    ap.add_argument("--config", default="A_45_35"); ap.add_argument("--dynamics"); ap.add_argument("--scenario", default=None)
    ap.add_argument("--seconds", type=float, default=12)
    ap.add_argument("--v2", action="store_true", help="read simulation-results/tree2-v2-reverse-spin-validation")
    a = ap.parse_args()
    if a.v2:
        OUT = ROOT / "simulation-results/tree2-v2-reverse-spin-validation"; FIG = OUT / "figures"
        CTLS = ("original", "fix_v1", "fix_v2")
    if a.what == "animate" and not a.scenario: a.scenario = "right_angle"
    {"routes": routes, "summary": summary, "animate": animate}[a.what](a)
