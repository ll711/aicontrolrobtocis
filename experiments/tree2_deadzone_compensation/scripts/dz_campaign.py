#!/usr/bin/env python3
"""Dead-zone campaigns: B (direction fix) vs G (heading-feedback supervisor, frozen copy of the
Digital Twin round) vs GD (G + dead-zone compensation) on the extended SIM-ONLY wheel model
(tests/offline_sim/FeedbackRollouts.java, dz.model=on). The controller reads integer encoder
odometry (est=counts); success = Tree1 terminal AND true pose within 5 mm (unchanged).

  python dz_campaign.py run     --campaign NAME --groups B,G,GD --pwm 45 --cond dz_data,... --routes dz|all
  python dz_campaign.py metrics --campaign NAME
"""
import argparse, os, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
sys.path.insert(0, str(EXP.parent / "digital_twin_tree1_validation/scripts"))
import dt_campaign as dc  # noqa: E402

dc.ROUTESETS["dz"] = EXP / "data/dz_routes.csv"
dc.PWM["45"] = (45, 35)
dc.PWM["80"] = (80, 60)
DZOFF = {"tree2.dz": "false", "tree1.fb.settleResidualDeg": 0}  # GD with every compensation part disabled (must equal G)
dc.GROUPS.update({
    "B": ("head", {"variant": "DIRECTION_FIX", "tree2.dz": "false"}, False),
    "G": ("headG", {"variant": "LATEST"}, True),          # frozen copy of the previous round's sources
    "GD": ("head", {"variant": "LATEST"}, True),          # current sources: G + dead-zone compensation (defaults)
    "GD_off": ("head", {"variant": "LATEST", **DZOFF}, True),
    # single-module ablations of GD
    "GD_noresidual": ("head", {"variant": "LATEST", "tree1.fb.settleResidualDeg": 0}, True),
    "GD_nolearn": ("head", {"variant": "LATEST", "tree2.dz.learnMax": 0}, True),
    "GD_nosync": ("head", {"variant": "LATEST", "tree2.dz.syncSpin": "false"}, True),
    "GD_noabort": ("head", {"variant": "LATEST", "tree2.dz.abortDecisions": 0, "tree2.dz.wheelAbortDecisions": 0}, True),
    "GD_oldboost": ("head", {"variant": "LATEST", "tree2.dz.stallCycles": 3, "tree2.dz.stallStep": 2, "tree2.dz.stallBoostMax": 10}, True),
    "B_dz": ("head", {"variant": "DIRECTION_FIX"}, False),   # direction fix + Tree2 compensation only (no Tree1 supervisor)
})
SENSOR = {"est": "counts", "dz.model": "on"}
DATA = {}  # FeedbackRollouts WheelDZ defaults = data medians (start L23/R25, sustain L20/R23, tails 7/15 %, 30 ms, tau 25 ms)
dc.COND.update({
    "dz_data":      ({**SENSOR}, "data medians + data break-away tail (sim model; sustain below 22/25 unobserved)"),
    "dz_notail":    ({**SENSOR, "dz.left.tailProb": 0, "dz.right.tailProb": 0}, "data medians, no break-away tail"),
    "dz_start26":   ({**SENSOR, "dz.left.fwd.start": 26, "dz.right.fwd.start": 27}, "start at the Tree2 start floors 26/27"),
    "dz_start30":   ({**SENSOR, "dz.left.fwd.start": 30, "dz.right.fwd.start": 32}, "harsh start 30/32 (inside the observed tail max 34/35)"),
    "dz_start34":   ({**SENSOR, "dz.left.fwd.start": 34, "dz.right.fwd.start": 35, "dz.tailMax": 1}, "start at the largest observed break-away 34/35"),
    "dz_sus25":     ({**SENSOR, "dz.left.fwd.sustain": 25, "dz.right.fwd.sustain": 27, "dz.left.fwd.start": 26, "dz.right.fwd.start": 28}, "sustain 25/27 above the Tree2 sustain floors (assumption)"),
    "dz_rev4":      ({**SENSOR, "dz.left.rev.start": 27, "dz.right.rev.start": 29, "dz.left.rev.sustain": 24, "dz.right.rev.sustain": 27}, "reverse thresholds +4 (assumption; reverse only bounded by data)"),
    "dz_asym":      ({**SENSOR, "dz.right.fwd.start": 29, "dz.right.fwd.sustain": 27, "pert.leftGain": 1.059}, "right wheel +4 PWM thresholds, L/R gain 3.96/3.74"),
    "dz_delay":     ({**SENSOR, "pert.actuationDelayMs": 50}, "data medians + 50 ms actuation delay"),
    "dz_heavytail": ({**SENSOR, "dz.left.tailProb": 0.3, "dz.right.tailProb": 0.3}, "break-away tail probability 30 %"),
    "dz_slowbreak": ({**SENSOR, "dz.breakawayMs": 60, "dz.tauMs": 50}, "break-away 60 ms, tau 50 ms (slower than data)"),
    "dz_harsh":     ({**SENSOR, "dz.left.fwd.start": 30, "dz.right.fwd.start": 32, "dz.left.fwd.sustain": 25, "dz.right.fwd.sustain": 27,
                      "dz.left.rev.start": 32, "dz.right.rev.start": 34, "dz.left.rev.sustain": 26, "dz.right.rev.sustain": 28,
                      "dz.left.tailProb": 0.15, "dz.right.tailProb": 0.2, "pert.actuationDelayMs": 50}, "everything harsh at once (assumption)"),
})
run_one = dc.run_one


def dz_metrics(tr, rec, dt=0.05):
    """Dead-zone specific metrics from one per-decision trace."""
    m = {}
    act = tr.action.to_numpy()
    T = max(len(tr) * dt, dt)
    for w in ("left", "right"):
        st = tr[f"{w}_stuck"].to_numpy().astype(bool) if f"{w}_stuck" in tr else np.zeros(len(tr), bool)
        m[f"stuck_events_{w}"] = int((st & ~np.r_[False, st[:-1]]).sum())
        u = tr[f"{w}_pwm"].to_numpy()
        z = np.sign(u)
        m[f"toggles_{w}"] = int((z[1:] != z[:-1]).sum())
        pulse = (z[1:-1] != 0) & (z[:-2] == 0) & (z[2:] == 0)
        m[f"pulses_{w}"] = int(pulse.sum())
    m["stuck_events"] = m["stuck_events_left"] + m["stuck_events_right"]
    m["stuck_s"] = (rec.get("stuck_ms_left", 0) + rec.get("stuck_ms_right", 0)) / 1000.0
    m["pwm_toggle_hz"] = (m["toggles_left"] + m["toggles_right"]) / 2 / T
    m["pwm_pulses"] = m["pulses_left"] + m["pulses_right"]
    # stalls seen by the controller: commanded nonzero, encoder did not move over the next decision
    st_enc = 0
    for w in ("left", "right"):
        c = tr[f"{w}_count"].to_numpy(); u = tr[f"{w}_pwm"].to_numpy()
        blocked = (u[:-1] != 0) & (np.diff(c) == 0)
        st_enc += int((blocked & ~np.r_[False, blocked[:-1]]).sum())
    m["encoder_stall_events"] = st_enc
    rot = act == "ROTATE"
    xy = tr[["x_mm", "y_mm"]].to_numpy()
    step = np.r_[0, np.hypot(*np.diff(xy, axis=0).T)]
    m["rotate_translation_mm"] = float(step[np.r_[False, rot[:-1]]].sum())
    if "left_stuck" in tr:
        one = rot & ((tr.left_pwm != 0) & (tr.right_pwm != 0)).to_numpy() & (tr.left_stuck.to_numpy() != tr.right_stuck.to_numpy())
        m["rotate_single_wheel_s"] = float(one.sum() * dt)
    return m


def metrics(campaign, save=False):
    root = EXP / "sim" / campaign
    rows, trows = [], []
    for summ in sorted(root.rglob("summary.csv")):
        folder = summ.parent; rel = folder.relative_to(root).parts
        s = pd.read_csv(summ); r = pd.read_csv(folder / "routes.csv")
        for rec in s.to_dict("records"):
            name = rec["scenario"]; tr = pd.read_csv(folder / f"{name}.csv")
            if len(tr) == 0:
                continue
            verts = r[r.scenario == name][["x_mm", "y_mm"]].to_numpy()
            m, etr, turns = dc.run_metrics(tr, verts, rec, dc.is_reverse(name) or "reverse" in name)
            m.update(dz_metrics(tr, rec))
            if save:
                etr.to_csv(folder / f"{name}.csv", index=False, float_format="%.6f")
            meta = dict(group=rel[0], pwm=rel[1], cond=rel[2], dyn=rel[3])
            rows.append(dict(**meta, **rec, **m))
            for t in turns:
                trows.append(dict(**meta, scenario=name, **t))
    df = pd.DataFrame(rows)
    df.to_csv(root / "all_runs.csv", index=False, float_format="%.4f")
    pd.DataFrame(trows).to_csv(root / "all_turns.csv", index=False, float_format="%.4f")
    return df


def table(df, keys=("cond", "pwm", "group")):
    g = df.groupby(list(keys), sort=False)
    return g.agg(runs=("success", "size"), passed=("success", "sum"), completion_pct=("success", lambda s: 100 * s.mean()),
                 stuck_events=("stuck_events", "sum"), stuck_s=("stuck_s", "sum"), enc_stalls=("encoder_stall_events", "sum"),
                 xte_rmse=("xte_rmse_mm", "mean"), xte_max=("xte_max_mm", "max"), overshoot=("turn_overshoot_deg", "mean"),
                 overshoot_max=("turn_overshoot_max_deg", "max"), settle_s=("turn_turn_time_s", "mean"),
                 switches=("state_switches", "sum"), goal_err=("goal_error_mm", "mean"), goal_err_max=("goal_error_mm", "max"),
                 toggle_hz=("pwm_toggle_hz", "mean"), pulses=("pwm_pulses", "sum"), unint_rev_s=("unintended_reverse_s", "sum"),
                 rot_translation_mm=("rotate_translation_mm", "sum"), rot_single_wheel_s=("rotate_single_wheel_s", "sum"),
                 time_s=("seconds", "sum"), timeouts=("reason", lambda s: int((s == "timeout").sum())),
                 midstops=("reason", lambda s: int(s.str.contains("before").sum())),
                 stall_aborts=("reason", lambda s: int(s.str.contains("motor stall").sum())), safe_stops=("safe_stop", "sum"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("phase", choices=["run", "metrics", "summary"])
    ap.add_argument("--campaign", required=True); ap.add_argument("--groups", default="B,G,GD")
    ap.add_argument("--pwm", default="45"); ap.add_argument("--cond", default="dz_data"); ap.add_argument("--dyn", default="calibrated")
    ap.add_argument("--routes", default="dz"); ap.add_argument("--extra", default=""); ap.add_argument("--tag", default="")
    ap.add_argument("--save", action="store_true")
    a = ap.parse_args()
    root = EXP / "sim" / a.campaign
    if a.phase == "run":
        extra = dict(kv.split("=", 1) for kv in a.extra.split(",") if kv)
        jobs = [(g, p, c, d, a.routes, root / (g + a.tag) / p / c / d, extra) for g in a.groups.split(",")
                for p in a.pwm.split(",") for c in a.cond.split(",") for d in a.dyn.split(",")]
        with ThreadPoolExecutor(2) as ex:
            list(ex.map(run_one, jobs))
        print("runs", len(jobs))
    elif a.phase == "metrics":
        print("rows", len(metrics(a.campaign, a.save)))
    else:
        df = pd.read_csv(root / "all_runs.csv")
        t = table(df).reset_index(); t.to_csv(root / "summary_by_group.csv", index=False, float_format="%.3f")
        pd.set_option("display.width", 250)
        print(t.round(2).to_string(index=False))


if __name__ == "__main__":
    main()
