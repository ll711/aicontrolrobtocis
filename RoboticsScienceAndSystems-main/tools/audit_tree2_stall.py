"""Phase-1 audit of the forward-turn stall: data, labels, train/deploy mismatch.

Read-only with respect to raw data, weights and earlier results. Writes only to
--output. Uses the original loader (tools/tree2_data.py) so its schema and
consistency checks are applied unchanged.
"""
import argparse, glob, hashlib, json, re
from pathlib import Path
import numpy as np
import pandas as pd
from tree2_data import DATA, ROOT, load_experiments, split_name

INNER = {"L": "left_pwm", "R": "right_pwm"}
INNER_SPEED = {"L": "left_mm_s", "R": "right_mm_s"}


def q(series, qs=(0, .01, .05, .5, .95, .99, 1)):
    s = pd.Series(series).dropna().astype(float)
    return {f"p{int(k*100):02d}": float(s.quantile(k)) for k in qs} | {"n": int(len(s)), "mean": float(s.mean()) if len(s) else None}


def raw_frames():
    seen, frames = {}, []
    for f in sorted(glob.glob(str(DATA / "*.csv"))):
        if re.search(r"(_summary|_angle_bins)", f) or re.search(r"\(\d+\)\.csv$", f):
            continue
        d = pd.read_csv(f)
        d["session"] = Path(f).stem
        d["split"] = d.target_angle_deg.map(split_name)
        frames.append(d)
    return pd.concat(frames, ignore_index=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--sim", type=Path, nargs="*", default=[], help="folders of baseline (policy A) traces")
    a = ap.parse_args(); a.output.mkdir(parents=True, exist_ok=True)
    turns, audit = load_experiments()
    raw = raw_frames()
    report = {"loader_duplicates_excluded": audit["duplicates"], "phases": audit["phases"]}

    # --- leakage / grouping -------------------------------------------------
    sess = raw.groupby("session").split.nunique()
    report["leakage"] = dict(
        sessions_in_more_than_one_split=int((sess > 1).sum()),
        targets_by_split={s: sorted(map(int, g.target_angle_deg.unique())) for s, g in raw.groupby("split")},
        sessions_by_split=raw.groupby("split").session.nunique().to_dict(),
        note="Split is by target angle block; every trial of a session stays in one split. Adjacent target angles "
             "(e.g. train 10 deg / validation 15 deg) are correlated conditions, not leaked samples.")

    # --- label semantics ----------------------------------------------------
    t = turns.copy()
    t["trial_key"] = t.session + ":" + t.trial.astype(str)
    const_targets = t.groupby("trial_key")[["target_left_mm_s", "target_right_mm_s"]].nunique().max(axis=1).eq(1)
    corr = t.groupby("trial_key").apply(lambda g: g.pwm_right_minus_left.corr(g.error_deg.abs()) if g.pwm_right_minus_left.std() > 0 else np.nan, include_groups=False)
    t["base_pwm"] = (t.left_pwm + t.right_pwm) / 2
    t["turn_age_ms"] = t.timestamp_ms - t.groupby("trial_key").timestamp_ms.transform("min")
    report["labels"] = dict(
        trials=int(t.trial_key.nunique()),
        trials_with_constant_target_wheel_speeds_in_turn=int(const_targets.sum()),
        target_speed_pairs_mm_s={d: g.groupby(["target_left_mm_s", "target_right_mm_s"]).size().sort_values(ascending=False).head(5).pipe(lambda x: {f"{k[0]}/{k[1]}": int(v) for k, v in x.items()}) for d, g in t.groupby("direction")},
        within_trial_corr_label_vs_abs_remaining_angle=q(corr),
        label_right_minus_left_by_direction={d: q(g.pwm_right_minus_left) for d, g in t.groupby("direction")},
        label_by_remaining_angle_bin={d: g.groupby(pd.cut(g.error_deg.abs(), [0, 10, 20, 40, 60, 80, 95])).pwm_right_minus_left.mean().round(3).rename(str).to_dict() for d, g in t.groupby("direction")},
        wrong_direction_labels=int(audit["measured_wrong_direction"]),
        interpretation="The acquisition controller held fixed target wheel speeds for the whole TURN; the inner wheel PWM "
                       "sat on a floor and the outer wheel was regulated. The label is that regulator's PWM difference, "
                       "almost independent of the remaining angle.")

    # --- inner-wheel floor, transients, stall samples ------------------------
    inner = {}
    for d, g in t.groupby("direction"):
        col, sp = INNER[d], INNER_SPEED[d]
        inner[d] = dict(inner_wheel=col.split("_")[0], inner_pwm=q(g[col]),
                        inner_pwm_value_counts=g[col].value_counts().head(5).to_dict(),
                        inner_speed_mm_s=q(g[sp]), inner_speed_zero_rows=int((g[sp].abs() < 1e-9).sum()),
                        outer_pwm=q(g["right_pwm" if d == "L" else "left_pwm"]), base_pwm=q(g.base_pwm))
    report["turn_operating_point"] = inner
    moving = raw[raw.phase.isin(["STRAIGHT", "TURN"])]
    report["transients"] = dict(
        turn_rows_first_500ms=int((t.turn_age_ms < 500).sum()), turn_rows=int(len(t)),
        label_mean_first_500ms={d: float(g[g.turn_age_ms < 500].pwm_right_minus_left.mean()) for d, g in t.groupby("direction")},
        label_mean_after_500ms={d: float(g[g.turn_age_ms >= 500].pwm_right_minus_left.mean()) for d, g in t.groupby("direction")})
    stall = {}
    for w in ("left", "right"):
        nz = moving[moving[f"{w}_pwm"] != 0]
        z = nz[nz[f"{w}_mm_s"].abs() < 1e-9]
        stall[w] = dict(nonzero_pwm_rows=int(len(nz)), zero_reported_speed_rows=int(len(z)),
                        zero_speed_rows_by_phase=z.phase.value_counts().to_dict(),
                        zero_speed_pwm=q(z[f"{w}_pwm"]) if len(z) else None,
                        min_nonzero_pwm=int(nz[f"{w}_pwm"].min()))
    report["stall_like_samples"] = stall
    report["stall_note"] = ("Zero reported speed with nonzero PWM occurs at start-up (speed telemetry lags ~100 ms) "
                            "and is not a sustained stall: only 2 of 43,198 TURN rows report zero inner-wheel speed.")

    # --- startup ramp (identification output already in the repo) ------------
    ramp = pd.read_csv(ROOT / "simulation-results/dynamics-calibration/identification/startup_ramp_events.csv")
    report["startup_from_rest"] = {w: dict(first_positive_pwm=g.first_positive_pwm.value_counts().to_dict(),
                                           first_motion_pwm=q(g.first_motion_pwm, (0, .05, .25, .5, .75, .9, .95, 1)),
                                           first_motion_delay_ms=q(g.first_encoder_motion_delay_ms))
                                   for w, g in ramp.groupby("wheel")}

    # --- deployed distribution in simulation (policy A) ----------------------
    sim = {}
    for folder in a.sim:
        rows = []
        for f in sorted(folder.glob("*.csv")):
            if f.name in ("summary.csv", "routes.csv"): continue
            d = pd.read_csv(f); d = d[d.action.eq("FORWARD") & (d.angle_rad.abs() > np.deg2rad(2))]
            rows.append(d)
        d = pd.concat(rows)
        base = (d.left_pwm + d.right_pwm) / 2
        inner_pwm = np.where(d.angle_rad < 0, d.left_pwm, d.right_pwm)
        lowL = (d.left_pwm != 0) & (d.left_pwm.abs() < 22); lowR = (d.right_pwm != 0) & (d.right_pwm.abs() < 25)
        sim[folder.parent.name + "/" + folder.name] = dict(
            forward_turn_samples=int(len(d)), base_pwm=q(base), inner_pwm=q(inner_pwm),
            fraction_inner_below_training_floor=float(np.mean(np.where(d.angle_rad < 0, d.left_pwm < 22, d.right_pwm < 25))),
            fraction_any_wheel_low=float((lowL | lowR).mean()), fraction_both_wheels_low_or_zero=float(
                (((d.left_pwm.abs() < 22)) & ((d.right_pwm.abs() < 25))).mean()),
            fraction_inner_reverse=float(np.mean(inner_pwm < 0)))
    report["deployment_forward_turn_distribution"] = sim

    # --- calibrated dynamics behaviour at low PWM -----------------------------
    cal = json.loads((ROOT / "models/motor_forward_empirical_v1.json").read_text())["models"]
    def speed(p, m):
        lo, hi = m["support_min_pwm"], m["support_max_pwm"]
        if p < 0: return 1.25 * p
        if p < lo: return p * (m["gain"] * lo + m["intercept"]) / lo
        if p > hi: return p * (m["gain"] * hi + m["intercept"]) / hi
        return m["gain"] * p + m["intercept"]
    report["calibrated_dynamics_low_pwm_mm_s"] = {w: {p: round(speed(p, m), 3) for p in (1, 2, 5, 10, 15, 20, 22, 25, -5, -10)} for w, m in cal.items()}
    report["calibrated_dynamics_findings"] = [
        "0<PWM<support_min is a straight bridge through (0,0): any positive PWM moves the wheel (no dead zone).",
        "No static/kinetic distinction, no start-up threshold, no stopped state, no restart hysteresis.",
        "Negative PWM uses the ideal 1.25 mm/s/PWM line (uncalibrated) - small reverse commands also move.",
        "Therefore neither ideal nor calibrated dynamics can reproduce a stall; both report motion for (-5, 15)."]
    (a.output / "phase1_audit.json").write_text(json.dumps(report, indent=2, ensure_ascii=False, default=str) + "\n", encoding="utf-8")
    print(json.dumps({k: report[k] for k in ("leakage", "turn_operating_point", "stall_like_samples")}, indent=1, default=str)[:6000])


if __name__ == "__main__":
    main()
