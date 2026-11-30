#!/usr/bin/env python3
"""Digital Twin closed-loop campaigns for the Tree 1 validation round.

  python dt_campaign.py run       --campaign NAME --groups A,B,G --pwm 45,80 --cond sensor --dyn ideal,calibrated [--routes team|bench|all|fresh3] [--extra k=v,...]
  python dt_campaign.py metrics   --campaign NAME
  python dt_campaign.py summary   --campaign NAME

Runs tests/offline_sim/FeedbackRollouts.java (real DigitalTwin motor/odometry classes,
10 ms physics, 50 ms decisions, 300 s timeout). Success = controller stopped + Tree1
terminal + TRUE pose within 5 mm of the endpoint (tolerance unchanged).
Every condition except 'truth' gives the controller only the encoder-odometry estimate
(est=counts, the firmware algorithm); 'truth' exists for historical comparability.
Nothing here talks to hardware.
"""
import argparse, math, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
REPO = EXP.parents[1]
SK = Path(os.environ.get("T1_SKETCHES", str(Path.home() / "work/t1/sk")))
ROUTESETS = {
    # The team's existing validation routes (byte-identical copy in 里程计全部数据_20261126(1)/07_team_simulation/).
    "team": REPO / "Path_Reproduction_方向修正/validation/route_vertices.csv",
    "fresh1": REPO / "experiments/tree1_odometry_heading_feedback/data/derived/fresh_routes.csv",
    "fresh2": REPO / "experiments/tree1_odometry_heading_feedback/data/derived/fresh2_routes.csv",
    "fresh3": EXP / "data/fresh3_routes.csv",
}
PWM = {"45": (45, 35), "80": (80, 60)}
DYN = {"ideal": ("ideal", {}), "calibrated": ("calibrated", {}),
       "deadzone_evidence": ("deadzone", {"stiction.left.sustain": 22, "stiction.left.start": 24, "stiction.right.sustain": 25, "stiction.right.start": 26}),
       "deadzone_harsh": ("deadzone", {"stiction.left.sustain": 25, "stiction.left.start": 30, "stiction.right.sustain": 27, "stiction.right.start": 32})}
CAL = {"est.radius": 16.85, "est.separation": 86.888}
# Supervisor modules (deployed values = TREE1_FB_* macros); groups switch them on cumulatively.
OFF = {"tree1.feedback": "true", "tree1.fb.gateDeg": 0, "tree1.fb.exitDeg": 0, "tree1.fb.exitRateDegS": 0,
       "tree1.fb.hysteresis": "false", "tree1.fb.predictS": 0, "tree1.fb.maxRotateDecisions": 0,
       "tree1.fb.cornerMinScale": 1, "tree1.fb.lookaheadTimeS": 0, "tree1.fb.endZoneM": 0,
       "tree1.fb.finalMaxDecisions": 0}
GATE = {"tree1.fb.gateDeg": 40}
PRED = {"tree1.fb.predictS": 0.11}
HYST = {"tree1.fb.hysteresis": "true", "tree1.fb.exitDeg": 8, "tree1.fb.exitRateDegS": 30, "tree1.fb.maxRotateDecisions": 100}
CORNER = {"tree1.fb.cornerPreviewM": 0.03, "tree1.fb.cornerMinScale": 0.6}
LOOK = {"tree1.fb.lookaheadTimeS": 0.2, "tree1.fb.lookaheadMaxM": 0.04}
END = {"tree1.fb.endZoneM": 0.08, "tree1.fb.endMinScale": 0.35}
WATCH = {"tree1.fb.finalMaxDecisions": 200}
GROUPS = {  # name: (sketch, JVM properties, uses calibrated odometry geometry in the firmware)
    "A": ("base127", {}, False),                                     # original Tree1, real 127c76f sources
    "B": ("head", {"variant": "DIRECTION_FIX"}, False),              # direction-lock fix
    "C": ("head", {**OFF, **GATE}, True),                            # + heading-error feedback (gate) + odometry calibration
    "D": ("head", {**OFF, **GATE, **PRED}, True),                    # + heading-rate feedback
    "E": ("head", {**OFF, **GATE, **PRED, **HYST}, True),            # + state switching (hold/settle/committed target)
    "F": ("head", {**OFF, **GATE, **PRED, **HYST, **CORNER, **END}, True),  # + adaptive speed (corner + endpoint demand)
    "G": ("head", {"variant": "LATEST"}, True),                      # latest complete controller (+ dynamic lookahead, watchdog)
    "G1": ("headv1", {"variant": "LATEST"}, True),                   # previous round's deployed supervisor (for comparison)
    "B_end": ("head", {**OFF, **END}, False), "B_watch": ("head", {**OFF, **WATCH}, False),
    "G_noend": ("head", {"variant": "LATEST", "tree1.fb.endZoneM": 0}, True),
    "G_nowatch": ("head", {"variant": "LATEST", "tree1.fb.finalMaxDecisions": 0}, True),
    "G_nocorner": ("head", {"variant": "LATEST", "tree1.fb.cornerMinScale": 1}, True),
    "G_nolook": ("head", {"variant": "LATEST", "tree1.fb.lookaheadTimeS": 0}, True),
    "G_nopred": ("head", {"variant": "LATEST", "tree1.fb.predictS": 0}, True),
    "G_noodo": ("head", {"variant": "LATEST"}, False),
    "B_gate": ("head", {**OFF, **GATE}, False), "B_pred": ("head", {**OFF, **PRED}, False),
    "B_hold": ("head", {**OFF, **GATE, **HYST}, False), "B_corner": ("head", {**OFF, **CORNER}, False),
    "B_look": ("head", {**OFF, **LOOK}, False), "B_odo": ("head", {"variant": "DIRECTION_FIX"}, True),
}
# Conditions. src: 'data' = parameter taken from the real-car records, 'assumption' = sensitivity only.
SENSOR = {"est": "counts"}
REAL_GEOM = {"truth.radius": 16.85, "truth.separation": 86.888}
COND = {
    "truth":     ({}, "historical: controller reads the simulated true pose (comparability only)"),
    "sensor":    (SENSOR, "data: integer encoder odometry as on the firmware (0.28 mm/count)"),
    "noise1":    ({**SENSOR, "pert.yawNoiseDeg": 1.0, "pert.xyNoiseMm": 0.5}, "assumption: heading noise 1 deg, position 0.5 mm"),
    "noise3":    ({**SENSOR, "pert.yawNoiseDeg": 3.0, "pert.xyNoiseMm": 1.0}, "assumption: heading noise 3 deg, position 1 mm"),
    "bias3":     ({**SENSOR, "pert.yawBiasDeg": 3.0}, "assumption: constant heading offset 3 deg"),
    "drift":     ({**SENSOR, "pert.yawDriftDegS": 0.5}, "assumption: heading drift 0.5 deg/s"),
    "fbdelay1":  ({**SENSOR, "pert.delayDecisions": 1}, "assumption: pose feedback one decision late"),
    "encgeom":   ({**SENSOR, **REAL_GEOM}, "data: true geometry r16.85/B86.888 (paper/ruler calibration); estimator per group"),
    "encwheel":  ({**SENSOR, "est.leftScale": 1.02}, "assumption: left encoder distance +2 %"),
    "asym":      ({**SENSOR, "pert.leftGain": 1.059}, "data: left/right speed gain ratio 3.96/3.74 (controldata)"),
    "actdelay":  ({**SENSOR, "pert.actuationDelayMs": 50}, "data: command->yaw-rate lag 40-60 ms"),
    "revmirror": ({**SENSOR, "pert.reverseMirror": 0.9}, "data: reverse speed ~0.9 x forward at 35 PWM (route logs)"),
    "slip":      ({**SENSOR, "pert.slipProb": 0.2, "pert.slipMax": 0.3}, "assumption: random tyre slip"),
    "glitch":    ({**SENSOR, "pert.glitchProb": 0.02, "pert.glitchDeg": 30}, "assumption: 2 % single-decision 30 deg heading spikes"),
    "dropout":   ({**SENSOR, "pert.dropoutProb": 0.002}, "assumption: encoder read failure 0.2 % per decision (firmware safe stop)"),
    "combined":  ({**SENSOR, **REAL_GEOM, "pert.reverseMirror": 0.9, "pert.actuationDelayMs": 50, "pert.leftGain": 1.059},
                  "data-based combination: real geometry + reverse 0.9 + 50 ms actuation lag + L/R gain"),
    "combined_stress": ({**SENSOR, **REAL_GEOM, "pert.reverseMirror": 0.9, "pert.actuationDelayMs": 50, "pert.leftGain": 1.059,
                         "pert.yawNoiseDeg": 1.0, "pert.xyNoiseMm": 0.5, "pert.slipProb": 0.2, "pert.slipMax": 0.3, "pert.yawDriftDegS": 0.5},
                        "data combination + assumed noise, slip and drift"),
}
TUNE = ["right_angle", "closed_square", "s_curve", "cw_90", "cw_75", "ccw_75", "zigzag_turns",
        "turn_then_straight", "rotate_start_90", "small_plus_5", "duplicates"]


def is_reverse(name):
    return name in ("reverse", "team_reverse") or "_rev_" in name


def jprops(d):
    return [f"-D{k}={v}" for k, v in d.items()]


def run_one(job):
    group, pwm, cond, dyn, routes, out, extra = job
    sketch, props, odo = GROUPS[group]
    mode, dprops = DYN[dyn]
    cprops = dict(COND[cond][0])
    if "truth.radius" in cprops and odo:
        cprops.update(CAL)
    out.mkdir(parents=True, exist_ok=True)
    P, Q = PWM[pwm]
    rset = "bench" if routes == "bench" else ("all" if routes == "all" else "team")
    team = ROUTESETS["team" if routes in ("bench", "all", "team") else routes]
    cmd = ["java", *jprops(dprops), *jprops(props), *jprops(cprops), *jprops(extra),
           f"-Dteam.routes={team}", f"-Droutes={rset}",
           "-cp", str(SK / sketch), "FeedbackRollouts", f"ablation:1:1:2:{P}:{Q}", mode, str(out)]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(" ".join(cmd) + "\n" + r.stderr[-2000:])
    return r.stdout.strip()


# ---------------------------------------------------------------- metrics
def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def polyline(v):
    v = np.asarray(v, float)
    keep = [0] + [i for i in range(1, len(v)) if np.hypot(*(v[i] - v[i - 1])) > 1e-9]
    v = v[keep]
    return v, np.r_[0, np.cumsum(np.hypot(*np.diff(v, axis=0).T))]


def point_at(v, arc, s):
    s = np.clip(s, 0, arc[-1])
    k = np.clip(np.searchsorted(arc, s, side="right") - 1, 0, len(v) - 2)
    f = (s - arc[k]) / np.maximum(arc[k + 1] - arc[k], 1e-12)
    return v[k] + (v[k + 1] - v[k]) * f[:, None], k


def seg_dist(p, v):
    best = np.full(len(p), np.inf)
    for a, b in zip(v[:-1], v[1:]):
        ab = b - a; t = np.clip(((p - a) @ ab) / max(ab @ ab, 1e-12), 0, 1)
        best = np.minimum(best, np.hypot(*(p - (a + t[:, None] * ab)).T))
    return best


def enrich(tr, verts, rev):
    """Per-cycle derived columns: cross-track (nearest segment and ordered progress), path heading error."""
    v, arc = polyline(verts)
    p = tr[["x_mm", "y_mm"]].to_numpy()
    onpath, k = point_at(v, arc, tr.progress.to_numpy().astype(float))
    seg = np.arctan2(*(np.diff(v, axis=0)[:, ::-1].T))
    want = seg[k] + (np.pi if rev else 0)
    tr = tr.copy()
    tr["xte_nearest_mm"] = seg_dist(p, v)
    tr["xte_progress_mm"] = np.hypot(*(p - onpath).T)
    tr["path_heading_err_deg"] = np.degrees(wrap(tr.yaw.to_numpy() - want))
    tr["target_heading_err_true_deg"] = np.degrees(wrap(tr.target_heading_ccw.to_numpy() - tr.yaw.to_numpy()))
    tr["target_heading_err_sensor_deg"] = np.degrees(wrap(tr.target_heading_ccw.to_numpy() - tr.est_yaw.to_numpy()))
    tr["sensor_heading_err_deg"] = np.degrees(wrap(tr.est_yaw.to_numpy() - tr.yaw.to_numpy()))
    tr["segment"] = k
    return tr, v, arc, seg


def turn_phases(tr, v, arc, seg, rev, dt=0.05):
    """Corner-by-corner phase metrics (true pose)."""
    out = []
    moving = (tr.left_pwm != 0) | (tr.right_pwm != 0)
    straight_v = tr.v_true_mm_s[moving & (tr.path_heading_err_deg.abs() < 5) & (tr.action != "ROTATE")]
    v_ref = float(straight_v.median()) if len(straight_v) else np.nan
    prog = tr.progress.to_numpy().astype(float)
    for k in range(1, len(v) - 1):
        turn = math.degrees(wrap(seg[k] - seg[k - 1]))
        if abs(turn) < 20:
            continue
        s_k = arc[k]
        want = seg[k] + (np.pi if rev else 0)
        e = np.degrees(wrap(tr.yaw.to_numpy() - want))
        pre = (prog >= s_k - 60) & (prog <= s_k - 15)
        idx_start = np.flatnonzero(prog >= s_k - 15)
        if len(idx_start) == 0:
            continue
        i0 = idx_start[0]
        done = np.flatnonzero((np.arange(len(tr)) >= i0) & (np.abs(e) <= 10))
        i1 = done[0] if len(done) else len(tr) - 1
        nxt = arc[k + 1] - 60 if k + 1 < len(v) - 1 else arc[-1]
        post_idx = np.flatnonzero((np.arange(len(tr)) >= i1) & (prog <= min(s_k + 120, nxt)))
        w = tr.w_true_rad_s.to_numpy()[i0:i1 + 1]
        spin = w[np.abs(w) > math.radians(10)]
        flips = int((np.sign(spin[1:]) != np.sign(spin[:-1])).sum()) if len(spin) > 1 else 0
        cl = tr.left_count.to_numpy(); cr = tr.right_count.to_numpy(); ul = tr.left_pwm.to_numpy(); ur = tr.right_pwm.to_numpy()
        stall = int(sum(1 for i in range(max(i0, 1), i1 + 1) if (ul[i - 1] != 0 and cl[i] == cl[i - 1]) or (ur[i - 1] != 0 and cr[i] == cr[i - 1])))
        acts = tr.action.to_numpy()
        fwd_after = [i for i in range(i0, len(tr)) if acts[i] in ("FORWARD", "REVERSE") and (i == 0 or acts[i - 1] == "ROTATE")]
        entry = fwd_after[0] if fwd_after and fwd_after[0] <= i1 + 40 else None
        pe = e[post_idx] if len(post_idx) else np.array([0.0])
        s0 = np.sign(e[i0]) or 1.0
        # overshoot = largest excursion past the new segment heading on the opposite side,
        # from the start of the turn until the end of the post-turn window
        end = (post_idx[-1] + 1) if len(post_idx) else i1 + 1
        over = float(max(0.0, (-s0 * e[i0:max(end, i0 + 1)]).max()))
        psig = np.sign(pe[np.abs(pe) > 2])
        post_fwd = [i for i in post_idx if acts[i] in ("FORWARD", "REVERSE")]
        corr = [i for i in post_fwd if abs(e[i]) > 2]
        corr_frac = float(np.mean([tr.left_pwm.iloc[i] != tr.right_pwm.iloc[i] for i in corr])) if corr else np.nan
        low = int(sum(1 for i in post_fwd if ul[i] > 0 and ur[i] > 0 and abs(tr.v_true_mm_s.iloc[i]) < 10))
        out.append(dict(vertex=k, turn_deg=turn,
                        pre_speed_ratio=float(tr.v_true_mm_s[pre].abs().mean() / v_ref) if pre.any() and v_ref > 0 else np.nan,
                        pre_rotate=int((acts[pre] == "ROTATE").sum()) if pre.any() else 0,
                        turn_time_s=(i1 - i0) * dt, turn_completed=bool(len(done)), overshoot_deg=over,
                        dir_flips=flips, turn_stall_samples=stall,
                        forward_entry_err_deg=float(abs(e[entry])) if entry is not None else np.nan,
                        post_residual_rms_deg=float(np.sqrt(np.mean(pe ** 2))),
                        post_osc=int((psig[1:] != psig[:-1]).sum()) if len(psig) > 1 else 0,
                        post_correction_frac=corr_frac, post_low_base_samples=low))
    return out


def run_metrics(tr, verts, rec, rev, dt=0.05):
    tr, v, arc, seg = enrich(tr, verts, rev)
    moving = ((tr.left_pwm != 0) | (tr.right_pwm != 0)).to_numpy()
    mv = moving if moving.any() else np.ones(len(tr), bool)
    act = tr.action.to_numpy()
    m = dict(xte_rmse_mm=float(np.sqrt(np.mean(tr.xte_nearest_mm[mv] ** 2))), xte_max_mm=float(tr.xte_nearest_mm[mv].max()),
             xte_progress_rmse_mm=float(np.sqrt(np.mean(tr.xte_progress_mm[mv] ** 2))), xte_progress_max_mm=float(tr.xte_progress_mm[mv].max()),
             heading_rmse_deg=float(np.sqrt(np.mean(tr.path_heading_err_deg[mv] ** 2))), heading_max_deg=float(tr.path_heading_err_deg[mv].abs().max()),
             sensor_heading_rmse_deg=float(np.sqrt(np.mean(tr.sensor_heading_err_deg ** 2))),
             reverse_cmd_s=float((act == "REVERSE").sum() * dt),
             backward_body_s=float((tr.v_true_mm_s.to_numpy() < -10).sum() * dt))
    m["unintended_reverse_s"] = 0.0 if rev else m["reverse_cmd_s"]
    m["unintended_backward_s"] = 0.0 if rev else m["backward_body_s"]
    m["state_switches"] = int((act[1:] != act[:-1]).sum())
    m["rotate_forward_switches"] = int(sum(1 for a, b in zip(act[:-1], act[1:]) if {a, b} == {"ROTATE", "FORWARD"}))
    st = 0
    for w in ("left", "right"):
        c = tr[f"{w}_count"].to_numpy(); u = tr[f"{w}_pwm"].to_numpy()
        blocked = np.r_[False, (u[:-1] != 0) & (np.diff(c) == 0)]
        st += int((blocked[1:] & blocked[:-1] & ~np.r_[False, blocked[:-2] & blocked[1:-1]]).sum())
    m["stall_events"] = st
    m["end_heading_err_deg"] = np.nan  # no target end heading is defined for these routes
    turns = turn_phases(tr, v, arc, seg, rev)
    m["corners"] = len(turns)
    for key in ("overshoot_deg", "turn_time_s", "pre_speed_ratio", "forward_entry_err_deg", "post_residual_rms_deg", "post_correction_frac"):
        vals = [t[key] for t in turns if not (isinstance(t[key], float) and np.isnan(t[key]))]
        m[f"turn_{key}"] = float(np.mean(vals)) if vals else np.nan
    m["turn_overshoot_max_deg"] = float(max([t["overshoot_deg"] for t in turns], default=0.0))
    for key in ("dir_flips", "turn_stall_samples", "post_osc", "post_low_base_samples", "pre_rotate"):
        m[f"turn_{key}"] = int(sum(t[key] for t in turns))
    m["turn_incomplete"] = int(sum(not t["turn_completed"] for t in turns))
    m["supervisor_release_decisions"] = int((tr.supervisor == 4).sum())
    return m, tr, turns


def metrics(campaign, save_enriched=True, sub=None):
    root = EXP / "sim" / campaign
    rows, trows = [], []
    for summ in sorted((root / sub if sub else root).rglob("summary.csv")):
        folder = summ.parent
        rel = folder.relative_to(root).parts  # group/pwm/cond/dyn
        s = pd.read_csv(summ); r = pd.read_csv(folder / "routes.csv")
        for rec in s.to_dict("records"):
            name = rec["scenario"]
            tr = pd.read_csv(folder / f"{name}.csv")
            if len(tr) == 0:
                continue
            verts = r[r.scenario == name][["x_mm", "y_mm"]].to_numpy()
            m, etr, turns = run_metrics(tr, verts, rec, is_reverse(name))
            if save_enriched:
                etr.to_csv(folder / f"{name}.csv", index=False, float_format="%.6f")
            meta = dict(group=rel[0], pwm=rel[1], cond=rel[2], dyn=rel[3])
            rows.append(dict(**meta, **rec, **m, split="tune" if name in TUNE else "validate"))
            for t in turns:
                trows.append(dict(**meta, scenario=name, **t))
    df = pd.DataFrame(rows)
    if sub is None:
        df.to_csv(root / "all_runs.csv", index=False, float_format="%.4f")
        pd.DataFrame(trows).to_csv(root / "all_turns.csv", index=False, float_format="%.4f")
    return df


def table(df, keys=("group", "pwm", "cond")):
    g = df.groupby(list(keys), sort=False)
    return g.agg(runs=("success", "size"), passed=("success", "sum"),
                 completion_pct=("success", lambda s: 100.0 * s.mean()),
                 xte_rmse=("xte_rmse_mm", "mean"), xte_prog_rmse=("xte_progress_rmse_mm", "mean"), xte_max=("xte_max_mm", "max"),
                 head_rmse=("heading_rmse_deg", "mean"), head_max=("heading_max_deg", "max"),
                 overshoot=("turn_overshoot_deg", "mean"), overshoot_max=("turn_overshoot_max_deg", "max"),
                 settle_s=("turn_turn_time_s", "mean"), unint_rev_s=("unintended_reverse_s", "sum"),
                 time_s=("seconds", "sum"), goal_err=("goal_error_mm", "mean"), remaining=("remaining_mm", "mean"),
                 stalls=("stall_events", "sum"), switches=("state_switches", "sum"),
                 step_ms=("step_us_mean", lambda s: s.mean() / 1000.0), step_ms_max=("step_us_max", lambda s: s.max() / 1000.0),
                 releases=("supervisor_release_decisions", "sum"), safe_stops=("safe_stop", "sum"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("phase", choices=["run", "metrics", "summary"])
    ap.add_argument("--campaign", required=True)
    ap.add_argument("--groups", default="A,B,G")
    ap.add_argument("--pwm", default="45,80")
    ap.add_argument("--cond", default="sensor")
    ap.add_argument("--dyn", default="ideal,calibrated")
    ap.add_argument("--routes", default="all", help="bench | team | all | fresh1 | fresh2 | fresh3")
    ap.add_argument("--extra", default="")
    ap.add_argument("--tag", default="", help="suffix for the group folder (parameter sweeps)")
    ap.add_argument("--workers", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--nosave", action="store_true", help="metrics: do not write enriched per-cycle traces")
    a = ap.parse_args()
    root = EXP / "sim" / a.campaign
    if a.phase == "run":
        extra = dict(kv.split("=", 1) for kv in a.extra.split(",") if kv)
        jobs = [(g, p, c, d, a.routes, root / (g + a.tag) / p / c / d, extra) for g in a.groups.split(",")
                for p in a.pwm.split(",") for c in a.cond.split(",") for d in a.dyn.split(",")]
        with ThreadPoolExecutor(a.workers) as ex:
            list(ex.map(run_one, jobs))
        print("runs", len(jobs))
    elif a.phase == "metrics":
        print("rows", len(metrics(a.campaign, save_enriched=not a.nosave)))
    else:
        df = pd.read_csv(root / "all_runs.csv")
        t = table(df).reset_index(); t.to_csv(root / "summary_by_group.csv", index=False, float_format="%.3f")
        print(t.round(2).to_string(index=False))


if __name__ == "__main__":
    main()
