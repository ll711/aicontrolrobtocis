#!/usr/bin/env python3
"""Closed-loop DigitalTwin campaigns for the Tree 1 heading-feedback study.

  python sim_campaign.py run   --campaign NAME --groups A,B,... --pwm 45,80 --cond nominal,geometry --dyn ideal,...
  python sim_campaign.py metrics --campaign NAME
  python sim_campaign.py aggregate --campaign NAME

All runs use tests/offline_sim/FeedbackRollouts.java (10 ms physics, 50 ms decisions,
300 s timeout, strict 5 mm endpoint on the TRUE pose). Group A runs the real 127c76f
sources; every other group runs the working tree with JVM properties. Nothing here
talks to hardware.
"""
import argparse, json, math, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
SK = Path(os.environ.get("T1_SKETCHES", str(Path.home() / "work/t1/sk")))
TEAM = Path(os.environ.get("T1_TEAM", str(EXP.parents[1] / "RoboticsScienceAndSystems-main/里程计全部数据_20261126(1)/07_team_simulation/route_vertices.csv")))
PWM = {"45": (45, 35), "80": (80, 60)}
DYN = {"ideal": ("ideal", {}), "calibrated": ("calibrated", {}),
       "deadzone_20_23": ("deadzone", {"stiction.left.sustain": 20, "stiction.left.start": 20, "stiction.right.sustain": 23, "stiction.right.start": 23}),
       "deadzone_evidence": ("deadzone", {"stiction.left.sustain": 22, "stiction.left.start": 24, "stiction.right.sustain": 25, "stiction.right.start": 26}),
       "deadzone_harsh": ("deadzone", {"stiction.left.sustain": 25, "stiction.left.start": 30, "stiction.right.sustain": 27, "stiction.right.start": 32})}
CAL = {"est.radius": 16.85, "est.separation": 86.888}
OFF = {"tree1.feedback": "true", "tree1.fb.gateDeg": 0, "tree1.fb.exitDeg": 0, "tree1.fb.exitRateDegS": 0,
       "tree1.fb.hysteresis": "false", "tree1.fb.predictS": 0, "tree1.fb.maxRotateDecisions": 0,
       "tree1.fb.cornerMinScale": 1, "tree1.fb.lookaheadTimeS": 0}
GATE = {"tree1.fb.gateDeg": 40}
PRED = {"tree1.fb.predictS": 0.11}
HYST = {"tree1.fb.hysteresis": "true", "tree1.fb.exitDeg": 8, "tree1.fb.exitRateDegS": 30, "tree1.fb.maxRotateDecisions": 100}
CORNER = {"tree1.fb.cornerPreviewM": 0.03, "tree1.fb.cornerMinScale": 0.6}
LOOK = {"tree1.fb.lookaheadTimeS": 0.2, "tree1.fb.lookaheadMaxM": 0.04}
FINAL = {"tree1.fb.finalTurnRad": 0.6}
# name: (sketch, properties, calibrated odometry in the physical-geometry condition)
GROUPS = {
    "A": ("base127", {}, False),
    "B": ("head", {"tree1.feedback": "false"}, False),
    "C": ("head", {**OFF, **GATE}, True),
    "D": ("head", {**OFF, **GATE, **PRED}, True),
    "E": ("head", {**OFF, **GATE, **PRED, **HYST}, True),
    "F": ("head", {**OFF, **GATE, **PRED, **HYST, **CORNER}, True),
    "G": ("head", {**OFF, **GATE, **PRED, **HYST, **CORNER, **LOOK}, True),
    "B_odo": ("head", {"tree1.feedback": "false"}, True),
    "B_gate": ("head", {**OFF, **GATE}, False),
    "B_hold": ("head", {**OFF, **GATE, **HYST}, False),
    "B_pred": ("head", {**OFF, **PRED}, False),
    "B_corner": ("head", {**OFF, **CORNER}, False),
    "B_look": ("head", {**OFF, **LOOK}, False),
    # H / B_final (final-approach turn cap 0.6 rad) were tested and rejected: no effect on the
    # 80/60 end-point orbit. Their runs are kept under sim/ablation and sim/fresh for the record.
    "G_noodo": ("head", {**OFF, **GATE, **PRED, **HYST, **CORNER, **LOOK}, False),
    "deployed": ("head", {}, True),  # working-tree defaults; must equal G
}
COND = {
    "nominal": {},
    "geometry": {"truth.radius": 16.85, "truth.separation": 86.888, "est": "counts"},
    "counts": {"est": "counts"},
    "noise": {"pert.yawNoiseDeg": 1.0, "pert.xyNoiseMm": 0.5},
    "noise3": {"pert.yawNoiseDeg": 3.0, "pert.xyNoiseMm": 1.0},
    "delay1": {"pert.delayDecisions": 1},
    "delay2": {"pert.delayDecisions": 2},
    "jitter": {"pert.jitterMs": 10},
    "asym": {"pert.leftGain": 0.93},
    "revmirror": {"pert.reverseMirror": 0.9},
    "revmirror_delay1": {"pert.reverseMirror": 0.9, "pert.delayDecisions": 1},
}
TUNE = ["right_angle", "closed_square", "s_curve", "cw_90", "cw_75", "ccw_75", "zigzag_turns",
        "turn_then_straight", "rotate_start_90", "small_plus_5", "duplicates"]
REVERSE_ROUTES = {"reverse", "team_reverse"}


def is_reverse(name):
    return name in REVERSE_ROUTES or name.startswith("team_fresh_rev")


def jprops(d):
    return [f"-D{k}={v}" for k, v in d.items()]


def run_one(job):
    group, pwm, cond, dyn, out, extra = job
    sketch, props, odo = GROUPS[group]
    mode, dprops = DYN[dyn]
    cprops = dict(COND[cond])
    if cond == "geometry" and odo:
        cprops.update(CAL)
    out.mkdir(parents=True, exist_ok=True)
    P, Q = PWM[pwm]
    cmd = ["java", *jprops(dprops), *jprops(props), *jprops(cprops), *jprops(extra),
           f"-Dteam.routes={TEAM}", f"-Droutes={os.environ.get('T1_ROUTES', 'all')}",
           "-cp", str(SK / sketch), "FeedbackRollouts", f"ablation:1:1:2:{P}:{Q}", mode, str(out)]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(r.stderr[-2000:])
    return r.stdout.strip()


# ---------------------------------------------------------------- metrics
def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def resample(v):
    """Arc-length lookup of the polyline (Tree1 resamples at 1 mm; progress index ~= arc mm)."""
    v = np.asarray(v, float)
    keep = [0] + [i for i in range(1, len(v)) if np.hypot(*(v[i] - v[i - 1])) > 1e-9]
    v = v[keep]
    seg = np.hypot(*np.diff(v, axis=0).T)
    return v, np.r_[0, np.cumsum(seg)]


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


def run_metrics(tr, verts, rec, rev_route):
    v, arc = resample(verts)
    p = tr[["x_mm", "y_mm"]].to_numpy()
    moving = ((tr.left_pwm != 0) | (tr.right_pwm != 0)).to_numpy()
    near = seg_dist(p, v)
    onpath, kseg = point_at(v, arc, tr.progress.to_numpy().astype(float))
    prog_err = np.hypot(*(p - onpath).T)
    seg_dir = np.arctan2(*(np.diff(v, axis=0)[:, ::-1].T))
    want = seg_dir[kseg] + (np.pi if rev_route else 0)
    herr = np.degrees(wrap(tr.yaw.to_numpy() - want))
    act = tr.action.to_numpy()
    dt = 0.05
    m = dict(nearest_rms_mm=float(np.sqrt(np.mean(near[moving] ** 2))) if moving.any() else 0.0,
             nearest_max_mm=float(near[moving].max()) if moving.any() else 0.0,
             progress_rms_mm=float(np.sqrt(np.mean(prog_err[moving] ** 2))) if moving.any() else 0.0,
             progress_max_mm=float(prog_err[moving].max()) if moving.any() else 0.0,
             heading_rmse_deg=float(np.sqrt(np.mean(herr[moving] ** 2))) if moving.any() else 0.0,
             heading_max_deg=float(np.abs(herr[moving]).max()) if moving.any() else 0.0)
    # Commanded REVERSE versus actual backward travel of the body (a single negative
    # wheel during an in-place rotation is neither).
    m["reverse_cmd_s"] = float((act == "REVERSE").sum() * dt)
    m["backward_body_s"] = float((tr.v_true_mm_s.to_numpy() < -10).sum() * dt)
    m["unintended_reverse_s"] = 0.0 if rev_route else m["reverse_cmd_s"]
    m["unintended_backward_s"] = 0.0 if rev_route else m["backward_body_s"]
    m["unintended_reverse_events"] = 0 if rev_route else int(((act[1:] == "REVERSE") & (act[:-1] != "REVERSE")).sum() + (act[0] == "REVERSE"))
    m["action_switches"] = int((act[1:] != act[:-1]).sum())
    m["rotate_forward_switches"] = int(sum(1 for a, b in zip(act[:-1], act[1:]) if {a, b} == {"ROTATE", "FORWARD"}))
    m["rotate_s"] = float((act == "ROTATE").sum() * dt)
    # Stalls: a non-zero wheel command whose encoder did not move over two decisions.
    st = 0
    for w in ("left", "right"):
        c = tr[f"{w}_count"].to_numpy(); u = tr[f"{w}_pwm"].to_numpy()
        blocked = np.r_[False, (u[:-1] != 0) & (np.diff(c) == 0)]
        st += int(((blocked[1:] & blocked[:-1]) & ~np.r_[False, blocked[:-2] & blocked[1:-1]]).sum())
    m["stall_events"] = st
    # Corners: overshoot, settling (|e| <= 5 deg to the end of the segment), oscillations.
    turns = []
    for k in range(1, len(v) - 1):
        ang = abs(math.degrees(wrap(seg_dir[k] - seg_dir[k - 1])))
        if ang < 10:
            continue
        sel = np.flatnonzero(kseg == k)
        if len(sel) < 2:
            continue
        e = herr[sel]
        s0 = np.sign(e[0]) or 1.0
        crossed = np.flatnonzero(np.sign(e) == -s0)
        over = float(max(0.0, (-s0 * e[crossed[0]:]).max())) if len(crossed) else 0.0
        bad = np.flatnonzero(np.abs(e) > 5)
        settle = float((bad[-1] + 1 - 0) * dt) if len(bad) else 0.0
        settled = len(bad) == 0 or bad[-1] < len(e) - 1
        sgn = np.sign(e[np.abs(e) > 2])
        osc = int((sgn[1:] != sgn[:-1]).sum())
        turns.append(dict(turn_deg=ang, overshoot_deg=over, settle_s=settle if settled else np.nan, oscillations=osc))
    m["corners"] = len(turns)
    m["overshoot_mean_deg"] = float(np.mean([t["overshoot_deg"] for t in turns])) if turns else 0.0
    m["overshoot_max_deg"] = float(np.max([t["overshoot_deg"] for t in turns])) if turns else 0.0
    m["settle_mean_s"] = float(np.nanmean([t["settle_s"] for t in turns])) if turns and not all(np.isnan(t["settle_s"]) for t in turns) else np.nan
    m["unsettled_corners"] = int(sum(np.isnan(t["settle_s"]) for t in turns))
    m["oscillations"] = int(sum(t["oscillations"] for t in turns))
    m["end_yaw_deg"] = float(np.degrees(wrap(tr.yaw.iloc[-1])))
    m["supervisor_gate_decisions"] = int((tr.supervisor == 1).sum())
    m["supervisor_coast_decisions"] = int((tr.supervisor == 5).sum())
    m["supervisor_release_decisions"] = int((tr.supervisor == 4).sum())
    return m


def metrics(campaign):
    root = EXP / "sim" / campaign
    rows = []
    for summ in sorted(root.rglob("summary.csv")):
        folder = summ.parent
        rel = folder.relative_to(root).parts  # group/pwm/cond/dyn
        s = pd.read_csv(summ); r = pd.read_csv(folder / "routes.csv")
        for rec in s.to_dict("records"):
            name = rec["scenario"]
            tr = pd.read_csv(folder / f"{name}.csv")
            if len(tr) == 0:
                continue
            verts = r[r.scenario == name][["x_mm", "y_mm"]].to_numpy()
            m = run_metrics(tr, verts, rec, is_reverse(name))
            rows.append(dict(group=rel[0], pwm=rel[1], cond=rel[2], dyn=rel[3], **rec, **m,
                             split="tune" if name in TUNE else ("fresh" if name.startswith("team_fresh") else "validate")))
    df = pd.DataFrame(rows)
    df.to_csv(root / "all_runs.csv", index=False, float_format="%.4f")
    return df


def aggregate(df, keys=("group", "pwm", "cond", "dyn")):
    g = df.groupby(list(keys), sort=False)
    return g.agg(runs=("success", "size"), passed=("success", "sum"), passed_est=("success_est", "sum"),
                 nearest_rms_mean=("nearest_rms_mm", "mean"), nearest_max=("nearest_max_mm", "max"),
                 progress_rms_mean=("progress_rms_mm", "mean"), heading_rmse_mean=("heading_rmse_deg", "mean"),
                 heading_max=("heading_max_deg", "max"), overshoot_mean=("overshoot_mean_deg", "mean"),
                 overshoot_max=("overshoot_max_deg", "max"), settle_mean=("settle_mean_s", "mean"),
                 unsettled=("unsettled_corners", "sum"), oscillations=("oscillations", "sum"),
                 switches=("action_switches", "sum"), rot_fwd=("rotate_forward_switches", "sum"),
                 stalls=("stall_events", "sum"), unintended_rev_s=("unintended_reverse_s", "sum"),
                 unintended_rev_events=("unintended_reverse_events", "sum"), unintended_back_s=("unintended_backward_s", "sum"),
                 time_sum=("seconds", "sum"), time_mean=("seconds", "mean"), goal_err_mean=("goal_error_mm", "mean"),
                 goal_err_max=("goal_error_mm", "max"), remaining_max=("remaining_mm", "max"),
                 releases=("supervisor_release_decisions", "sum")).reset_index()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("phase", choices=["run", "metrics", "aggregate"])
    ap.add_argument("--campaign", required=True)
    ap.add_argument("--groups", default="A,B,C,D,E,F,G")
    ap.add_argument("--pwm", default="45,80")
    ap.add_argument("--cond", default="nominal")
    ap.add_argument("--dyn", default=",".join(DYN))
    ap.add_argument("--extra", default="", help="k=v,k=v JVM properties for every run (tuning)")
    ap.add_argument("--workers", type=int, default=os.cpu_count() or 2)
    a = ap.parse_args()
    root = EXP / "sim" / a.campaign
    if a.phase == "run":
        extra = dict(kv.split("=", 1) for kv in a.extra.split(",") if kv)
        jobs = [(g, p, c, d, root / g / p / c / d, extra) for g in a.groups.split(",") for p in a.pwm.split(",")
                for c in a.cond.split(",") for d in a.dyn.split(",")]
        with ThreadPoolExecutor(a.workers) as ex:
            for line in ex.map(run_one, jobs):
                pass
        print("runs", len(jobs))
    elif a.phase == "metrics":
        df = metrics(a.campaign); print("rows", len(df))
    else:
        df = pd.read_csv(root / "all_runs.csv")
        ag = aggregate(df); ag.to_csv(root / "summary_by_group.csv", index=False, float_format="%.3f")
        print(table(df).round(2).to_string())


def table(df, keys=("group", "pwm", "cond")):
    """Pooled over dynamics and routes: counts are sums, quality figures are run means."""
    g = df.groupby(list(keys), sort=False)
    return g.agg(runs=("success", "size"), passed=("success", "sum"), rms_mm=("nearest_rms_mm", "mean"),
                 prog_rms_mm=("progress_rms_mm", "mean"), max_lat_mm=("nearest_max_mm", "max"),
                 head_rmse=("heading_rmse_deg", "mean"), overshoot=("overshoot_mean_deg", "mean"),
                 settle_s=("settle_mean_s", "mean"), osc=("oscillations", "sum"), switches=("action_switches", "sum"),
                 stalls=("stall_events", "sum"), unint_rev_s=("unintended_reverse_s", "sum"),
                 time_s=("seconds", "sum"), goal_err=("goal_error_mm", "mean"), releases=("supervisor_release_decisions", "sum"))


if __name__ == "__main__":
    main()
