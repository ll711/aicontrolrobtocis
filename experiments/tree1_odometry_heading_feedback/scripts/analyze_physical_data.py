#!/usr/bin/env python3
"""Phase 2: audit and analyse the real-car odometry/heading data.

Inputs (read-only, never modified):
  <repo>/RoboticsScienceAndSystems-main/里程计全部数据_20261126(1)/05_team_original/physical/*.csv
  <repo>/RoboticsScienceAndSystems-main/里程计全部数据_20261126(1)/07_team_simulation/route_vertices.csv
  <repo>/RoboticsScienceAndSystems-main/里程计全部数据_20261126(1)/02_report_evidence/model.json
  <repo>/RoboticsScienceAndSystems-main/controldata/*_[LR]_NN.csv (motor characterisation)
Outputs: data/clean, data/derived under the experiment folder.

Heading source on the car: wheel-encoder odometry only (firmware OdometryModel,
r = 16 mm, B = 90 mm, 358.3 counts/rev). The LSM6DS33 is initialised but unused
by the controller. Pose and heading therefore come from the same encoders and are
NOT an independent ground truth. The only independent heading reference is the
ruler/paper-axis calibration in 02_report_evidence (model.json).
"""
import json, math, subprocess, sys
from pathlib import Path
import numpy as np
import pandas as pd

ROOT = Path(sys.argv[1])                      # D:\Github\aicontrolrobtocis (mounted)
REPLAY = Path(sys.argv[2])                    # replay binary built against 127c76f
OUT = ROOT / "experiments/tree1_odometry_heading_feedback"
ARCH = ROOT / "RoboticsScienceAndSystems-main/里程计全部数据_20261126(1)"
PHYS = ARCH / "05_team_original/physical"
CPR, R_FW, B_FW = 358.3, 16.0, 90.0
MODEL = json.loads((ARCH / "02_report_evidence/model.json").read_text(encoding="utf-8"))
R_CAL, B_CAL = MODEL["effective_radius_mm"], MODEL["frozen_effective_wheelbase_mm"]
MM_PER_COUNT = 2 * math.pi * R_FW / CPR
HEADING_SCALE_TRUE_OVER_FW = (R_CAL / R_FW) * (B_FW / B_CAL)  # true dtheta / firmware dtheta
FILES = {"square": "physical-closed-square.csv", "left_angle": "physical-left_angle.csv",
         "s_curve": "physical-s_curve.csv", "straight": "physical-straight.csv",
         "crossing": "physical-crossing.csv", "reverse": "physical- reverse.csv",
         "rotate_start": "physical-rotate_start.csv"}
(OUT / "data/clean").mkdir(parents=True, exist_ok=True)
(OUT / "data/derived").mkdir(parents=True, exist_ok=True)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def segments(sig):
    e = np.flatnonzero(np.diff(np.r_[0, sig, 0]))
    return list(zip(e[::2], e[1::2]))


vertices = pd.read_csv(ARCH / "07_team_simulation/route_vertices.csv")
runs, replays, episodes, stalls, audit = {}, [], [], [], []
for route, fname in FILES.items():
    raw = pd.read_csv(PHYS / fname)
    raw.columns = [c.strip() for c in raw.columns]
    segs = segments(raw.signal.values.astype(int))
    a, b = max(segs, key=lambda s: s[1] - s[0])          # the complete run (crossing has two)
    moving = np.flatnonzero(((raw.left_pwm != 0) | (raw.right_pwm != 0)).values[a:b])
    end = a + moving[-1] + 2 if len(moving) else b         # first zero command after the last motion
    end = min(end + 1, len(raw))
    pre = raw.iloc[max(a - 1, 0):a]                        # encoder baseline sample (signal 0)
    run = raw.iloc[a:end].copy()
    t_reset = bool((np.diff(run.t_ms) < 0).any())
    run["t_s"] = (run.t_ms - run.t_ms.iloc[0]) / 1000.0
    full = pd.concat([pre, run])
    dt = np.diff(full.t_ms.values) / 1000.0
    dl = np.diff(full.encoder_left.values); dr = np.diff(full.encoder_right.values)
    run["dt_s"] = dt
    run["enc_dl"], run["enc_dr"] = dl, dr
    run["v_left_mm_s"] = dl * MM_PER_COUNT / dt
    run["v_right_mm_s"] = dr * MM_PER_COUNT / dt
    run["v_mm_s"] = (run.v_left_mm_s + run.v_right_mm_s) / 2
    run["omega_fw_rad_s"] = (run.v_right_mm_s - run.v_left_mm_s) / B_FW
    run["omega_cal_rad_s"] = run.omega_fw_rad_s * HEADING_SCALE_TRUE_OVER_FW
    run["v_cal_mm_s"] = run.v_mm_s * R_CAL / R_FW
    run["yaw_unwrapped_rad"] = np.unwrap(run.yaw_rad.values)
    sl, sr = np.sign(run.left_pwm), np.sign(run.right_pwm)
    run["command_class"] = np.select(
        [(sl == 0) & (sr == 0), (sl > 0) & (sr > 0), (sl < 0) & (sr < 0), sl * sr < 0],
        ["stop", "forward_both", "reverse_both", "spin_opposite"], "pivot_one_wheel")
    # Body motion from encoders: longitudinal backwards travel is v < -20 mm/s.
    run["body_motion"] = np.select([run.v_mm_s > 20, run.v_mm_s < -20,
                                    run.omega_fw_rad_s.abs() > 0.3], ["forward", "backward", "turn_in_place"], "still")
    # Open-loop replay through the 127c76f firmware Tree1/Tree2.
    v = vertices[vertices.route == route][["x_mm", "y_mm"]].to_numpy().ravel()
    rows = pd.concat([pre.assign(signal=0), run]).copy()
    rows.loc[rows.index[len(pre):], "signal"] = 1
    payload = "\n".join(f"{r.t_ms} {r.x_mm} {r.y_mm} {r.yaw_rad} {int(r.left_pwm)} {int(r.right_pwm)} "
                        f"{int(r.encoder_left)} {int(r.encoder_right)} {int(r.signal)}" for r in rows.itertuples()) + "\n"
    out = subprocess.run([str(REPLAY), *map(str, v)], input=payload, capture_output=True, text=True, check=True)
    rep = pd.read_csv(pd.io.common.StringIO(out.stdout))
    rep.insert(0, "route", route)
    run = run.reset_index(drop=True)
    rep = rep.iloc[:len(run)].reset_index(drop=True)
    run["replay_action"] = rep.action
    run["target_heading_ccw_rad"] = -rep.target_heading_cw_rad
    run["heading_error_ccw_rad"] = wrap(-rep.delta_theta_rad)     # target - measured, CCW positive
    run["heading_error_deg"] = np.degrees(run.heading_error_ccw_rad)
    run["replay_progress"], run["replay_remaining_mm"] = rep.progress, rep.remaining_mm
    run["replay_goal_mm"] = rep.goal_mm
    run["pred_left"], run["pred_right"] = rep.pred_left, rep.pred_right
    # The command chosen at sample k is observed in telemetry at sample k+1.
    nl, nr = run.left_pwm.shift(-1), run.right_pwm.shift(-1)
    run["next_logged_left"], run["next_logged_right"] = nl, nr
    ok = nl.notna()
    exact = ((run.pred_left == nl) & (run.pred_right == nr))[ok]
    near = (((run.pred_left - nl).abs() <= 2) & ((run.pred_right - nr).abs() <= 2))[ok]
    run.to_csv(OUT / f"data/clean/physical_{route}.csv", index=False, float_format="%.6f")
    rep.to_csv(OUT / f"data/derived/replay127_{route}.csv", index=False)
    # Stalls: command non-zero but that wheel's count did not change for >= 2 samples.
    for wheel, p, d in (("left", run.left_pwm, run.enc_dl), ("right", run.right_pwm, run.enc_dr)):
        blocked = ((p != 0) & (d == 0)).values.astype(int)
        for s0, s1 in segments(blocked):
            if s1 - s0 >= 2:
                stalls.append(dict(route=route, wheel=wheel, t_s=run.t_s[s0], samples=s1 - s0,
                                   pwm=int(p.iloc[s0]), duration_s=run.t_s[s1 - 1] - run.t_s[s0] + run.dt_s[s1 - 1]))
    # Spin episodes: opposite-sign wheel commands.
    spin = (run.command_class == "spin_opposite").values.astype(int)
    for s0, s1 in segments(spin):
        g = run.iloc[s0:s1]
        after = run.iloc[s1:s1 + 20]
        e0, e1 = g.heading_error_deg.iloc[0], g.heading_error_deg.iloc[-1]
        moving = np.flatnonzero((g.enc_dl != 0).values | (g.enc_dr != 0).values)
        episodes.append(dict(
            route=route, t_start_s=g.t_s.iloc[0], samples=s1 - s0, duration_s=g.dt_s.sum(),
            direction="CCW(left)" if g.right_pwm.iloc[0] > 0 else "CW(right)",
            pwm_left_median=g.left_pwm.median(), pwm_right_median=g.right_pwm.median(),
            heading_error_start_deg=e0, heading_error_end_deg=e1,
            replay_actions="|".join(pd.unique(g.replay_action)),
            first_motion_delay_s=(g.t_s.iloc[moving[0]] - g.t_s.iloc[0] + g.dt_s.iloc[moving[0]]) if len(moving) else np.nan,
            omega_fw_peak_deg_s=np.degrees(g.omega_fw_rad_s.abs().max()),
            omega_fw_mean_deg_s=np.degrees(g.omega_fw_rad_s.abs().mean()),
            rotated_fw_deg=np.degrees(g.yaw_unwrapped_rad.iloc[-1] - g.yaw_unwrapped_rad.iloc[0] +
                                      (after.yaw_unwrapped_rad.iloc[0] - g.yaw_unwrapped_rad.iloc[-1] if len(after) else 0)),
            next_command_class=after.command_class.iloc[0] if len(after) else "end",
            heading_error_next_deg=after.heading_error_deg.iloc[0] if len(after) else np.nan,
            heading_error_max_abs_next_1s_deg=after.heading_error_deg.abs().max() if len(after) else np.nan,
            sign_flip_within=bool((np.sign(g.heading_error_deg) != np.sign(e0)).any())))
    seg_v = np.hypot(np.diff(run.x_mm), np.diff(run.y_mm)).sum()
    audit.append(dict(
        route=route, source=fname, rows_total=len(raw), run_rows=len(run), run_first_csv_line=int(a) + 2,
        signal_segments=len(segs), timestamp_reset_inside_run=t_reset,
        dt_median_ms=float(np.median(run.dt_s) * 1000), dt_max_ms=float(run.dt_s.max() * 1000),
        duration_s=float(run.t_s.iloc[-1]), odometry_path_mm=float(seg_v),
        start_pose=[round(run.x_mm.iloc[0], 2), round(run.y_mm.iloc[0], 2), round(math.degrees(run.yaw_rad.iloc[0]), 2)],
        end_pose=[round(run.x_mm.iloc[-1], 2), round(run.y_mm.iloc[-1], 2), round(math.degrees(run.yaw_rad.iloc[-1]), 2)],
        end_goal_error_fw_mm=float(run.replay_goal_mm.iloc[-1]),
        logged_backward_samples=int((run.body_motion == "backward").sum()),
        reverse_both_command_samples=int((run.command_class == "reverse_both").sum()),
        spin_command_samples=int((run.command_class == "spin_opposite").sum()),
        replay_actions={k: int(v) for k, v in run.replay_action.value_counts().items()},
        replay_next_command_exact=float(exact.mean()), replay_next_command_within2=float(near.mean()),
        nonfinite_values=int(run[["x_mm", "y_mm", "yaw_rad"]].isna().sum().sum()),
        max_abs_count_step=int(max(run.enc_dl.abs().max(), run.enc_dr.abs().max()))))
    runs[route] = run

pd.DataFrame(audit).to_csv(OUT / "data/derived/physical_run_audit.csv", index=False)
pd.DataFrame(episodes).to_csv(OUT / "data/derived/spin_episodes.csv", index=False, float_format="%.3f")
pd.DataFrame(stalls, columns=["route", "wheel", "t_s", "samples", "pwm", "duration_s"]).to_csv(
    OUT / "data/derived/stall_events.csv", index=False, float_format="%.3f")

# ---------- Motor characterisation (controldata, 20 ms samples, forward PWM only) ----------
rows = []
for f in sorted((ROOT / "RoboticsScienceAndSystems-main/controldata").glob("*_[LR]_[0-9][0-9].csv")):
    d = pd.read_csv(f, encoding="utf-8-sig")
    d = d[d.phase.isin(["STRAIGHT", "TURN"])].copy()
    for wheel in ("left", "right"):
        p = d[f"{wheel}_pwm"].values; c = d[f"{wheel}_count"].values; t = d.timestamp_ms.values
        for k in range(5, len(d)):
            if np.all(p[k - 5:k + 1] == p[k]) and t[k] - t[k - 5] > 0:   # steady command for 100 ms
                rows.append(dict(file=f.name, wheel=wheel, pwm=int(p[k]),
                                 speed_mm_s=(c[k] - c[k - 5]) * MM_PER_COUNT / ((t[k] - t[k - 5]) / 1000)))
steady = pd.DataFrame(rows)
fits = []
for wheel, g in steady.groupby("wheel"):
    mv = g[g.speed_mm_s > 5]
    k, c0 = np.polyfit(mv.pwm, mv.speed_mm_s, 1)
    stalled = g[(g.speed_mm_s <= 5) & (g.pwm > 0)]
    fits.append(dict(wheel=wheel, steady_samples=len(g), moving_pwm_min=int(mv.pwm.min()), moving_pwm_max=int(mv.pwm.max()),
                     gain_mm_s_per_pwm=k, intercept_mm_s=c0, zero_speed_pwm=-c0 / k,
                     stalled_steady_samples=len(stalled), stalled_pwm_max=int(stalled.pwm.max()) if len(stalled) else None))
pd.DataFrame(fits).to_csv(OUT / "data/derived/motor_map_controldata.csv", index=False, float_format="%.4f")
steady.groupby(["wheel", "pwm"]).speed_mm_s.agg(["count", "median"]).reset_index().to_csv(
    OUT / "data/derived/motor_speed_by_pwm.csv", index=False, float_format="%.3f")

# Route logs: per-wheel speed at steady commands, split forward/reverse (spin reveals reverse).
rs = []
for route, run in runs.items():
    for wheel in ("left", "right"):
        p = run[f"{wheel}_pwm"].values; v_ = run[f"v_{wheel}_mm_s"].values
        for k in range(1, len(run)):
            if p[k] == p[k - 1] != 0:
                rs.append(dict(route=route, wheel=wheel, pwm=int(p[k - 1]), speed_mm_s=v_[k]))
rs = pd.DataFrame(rs)
rs["sign"] = np.where(rs.pwm > 0, "forward", "reverse")
rs.groupby(["wheel", "sign", rs.pwm.abs()]).speed_mm_s.agg(["count", "median"]).reset_index().rename(
    columns={"pwm": "abs_pwm"}).to_csv(OUT / "data/derived/route_wheel_speed_by_pwm.csv", index=False, float_format="%.2f")

summary = dict(heading_source="wheel-encoder odometry (firmware OdometryModel r=16 mm, B=90 mm); gyro unused",
               calibration=dict(r_cal_mm=R_CAL, B_cal_mm=B_CAL, true_over_firmware_heading_scale=HEADING_SCALE_TRUE_OVER_FW,
                                true_over_firmware_distance_scale=R_CAL / R_FW),
               runs=audit, motor_fits=fits)
(OUT / "data/derived/phase2_summary.json").write_text(json.dumps(summary, indent=2, default=float), encoding="utf-8")

# ---------- Command -> yaw-rate latency ----------
def lag_scan(diff_cmd, omega, max_lag):
    out = []
    for lag in range(max_lag + 1):
        x = diff_cmd[:len(diff_cmd) - lag] if lag else diff_cmd
        y = omega[lag:]
        ok = np.isfinite(x) & np.isfinite(y)
        out.append(float(np.corrcoef(x[ok], y[ok])[0, 1]))
    return out
lat = []
for f in sorted((ROOT / "RoboticsScienceAndSystems-main/controldata").glob("*_[LR]_[0-9][0-9].csv")):
    d = pd.read_csv(f, encoding="utf-8-sig")
    d = d[d.phase.isin(["STRAIGHT", "TURN", "SETTLE"])]
    t = d.timestamp_ms.values / 1000.0
    om = np.r_[np.nan, (np.diff(d.right_count.values) - np.diff(d.left_count.values)) * MM_PER_COUNT / B_FW / np.diff(t)]
    lat.append(lag_scan((d.right_pwm - d.left_pwm).values.astype(float), om, 6))
lat_ctrl = np.nanmean(np.array(lat), axis=0)
lat_route = {r: lag_scan((run.right_pwm - run.left_pwm).values.astype(float), run.omega_fw_rad_s.values, 4)
             for r, run in runs.items() if r not in ("straight", "reverse")}
# Coasting after a spin command ends: rotation measured in the next telemetry sample.
coast = []
for r, run in runs.items():
    cls = run.command_class.values
    for k in range(1, len(run) - 1):
        if cls[k - 1] == "spin_opposite" and cls[k] != "spin_opposite":
            coast.append(dict(route=r, next_class=cls[k], omega_before_deg_s=np.degrees(run.omega_fw_rad_s[k - 1]),
                              omega_after_deg_s=np.degrees(run.omega_fw_rad_s[k]),
                              omega_after2_deg_s=np.degrees(run.omega_fw_rad_s[k + 1])))
coast = pd.DataFrame(coast)
coast.to_csv(OUT / "data/derived/spin_end_coast.csv", index=False, float_format="%.2f")
latency = dict(controldata_20ms_corr_by_lag=lat_ctrl.tolist(), controldata_best_lag_ms=int(np.nanargmax(lat_ctrl)) * 20,
               route_56ms_corr_by_lag=lat_route)
# Heading-error statistics per route (open-loop reconstruction, firmware odometry heading).
herr = []
for r, run in runs.items():
    w = run.dt_s.values; e = run.heading_error_deg.values; mv = run.command_class.values != "stop"
    fw = (run.replay_action == "FORWARD").values & mv
    herr.append(dict(route=r, moving_s=float(w[mv].sum()), heading_err_rmse_deg=float(np.sqrt(np.average(e[mv] ** 2, weights=w[mv]))),
                     heading_err_max_abs_deg=float(np.abs(e[mv]).max()),
                     forward_s=float(w[fw].sum()), forward_abs_err_gt30_s=float(w[fw & (np.abs(e) > 30)].sum()),
                     forward_abs_err_gt60_s=float(w[fw & (np.abs(e) > 60)].sum()),
                     pivot_s=float(w[run.command_class.values == "pivot_one_wheel"].sum()),
                     spin_s=float(w[run.command_class.values == "spin_opposite"].sum()),
                     backward_body_s=float(w[run.body_motion.values == "backward"].sum()),
                     median_speed_forward_cmd_mm_s=float(np.median(run.v_mm_s[run.command_class == "forward_both"])) if (run.command_class == "forward_both").any() else None))
pd.DataFrame(herr).to_csv(OUT / "data/derived/heading_error_by_route.csv", index=False, float_format="%.3f")
summary["latency"] = latency
summary["heading_error_by_route"] = herr
summary["spin_end_coast"] = coast.describe().to_dict() if len(coast) else {}
(OUT / "data/derived/phase2_summary.json").write_text(json.dumps(summary, indent=2, default=float), encoding="utf-8")

print(json.dumps(dict(latency=latency, heading=herr), indent=1, default=float))
