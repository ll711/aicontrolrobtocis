#!/usr/bin/env python3
"""Metrics for the uncalibrated vs calibrated Digital Twin study.

  python scripts/metrics.py

Writes results/metrics/*.csv and results/comparison/*.csv. Definitions (also in the report):
  cross-track error (CTE) = distance from the position to the reference polyline (route vertices)
  RMSE = sqrt(mean CTE^2) over the run; mean / max CTE over the same samples
  final position error = distance from the final position to the last route vertex
  heading error = body heading minus desired heading of the nearest segment (segment direction,
      + 180 deg on the reverse route); final value and RMS over the run
  completion time = time from the first command to the stop; completion = Tree1 terminal AND
      true final error <= 5 mm (unchanged project criterion); path completion rate = furthest
      projected arc length / route length (capped at 100 %)
  linear / angular velocity error = RMS difference to the physical robot (computed from the
      physical encoder counts) on a common 50 ms time grid from the first command
"""
import json
from pathlib import Path
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
RAW = ROOT / "results/raw"; MET = ROOT / "results/metrics"; CMP = ROOT / "results/comparison"
MET.mkdir(parents=True, exist_ok=True); CMP.mkdir(parents=True, exist_ok=True)
CPR = 358.3
GEOM = {"uncalibrated": (16.0, 90.0), "calibrated": (16.85, 86.888)}
ROUTES = pd.read_csv(ROOT / "odometry_data/route_vertices.csv")
PHYS = ROOT / "odometry_data/physical_seven_routes_20261126"
WINDOWS = {
    "square": ("physical-closed-square.csv", 66406, 77395), "left_angle": ("physical-left_angle.csv", 141255, 146091),
    "s_curve": ("physical-s_curve.csv", 581159, 591636), "straight": ("physical-straight.csv", 456411, 458535),
    "crossing": ("physical-crossing.csv", 1240894, 1251491), "reverse": ("physical- reverse.csv", 3881, 6909),
    "rotate_start": ("physical-rotate_start.csv", 201679, 204701)}
SCEN = {"straight": "Straight", "reverse": "Reverse", "rotate_start": "Rotate Start", "left_angle": "Left Turn",
        "square": "Rectangle", "crossing": "Crossing", "s_curve": "S-shaped Path"}


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def route(name):
    v = ROUTES[ROUTES.route == name][["x_mm", "y_mm"]].to_numpy(float)
    keep = [0] + [i for i in range(1, len(v)) if np.hypot(*(v[i] - v[i - 1])) > 1e-9]
    return v[keep]


def project(p, v):
    """distance to polyline, arc length of the projection, desired direction of that segment"""
    seg = v[1:] - v[:-1]; L = np.hypot(seg[:, 0], seg[:, 1]); arc0 = np.r_[0, np.cumsum(L)]
    best_d = np.full(len(p), np.inf); best_s = np.zeros(len(p)); best_dir = np.zeros(len(p))
    for k in range(len(seg)):
        t = np.clip(((p - v[k]) @ seg[k]) / L[k] ** 2, 0, 1)
        q = v[k] + t[:, None] * seg[k]; d = np.hypot(*(p - q).T)
        m = d < best_d - 1e-12
        best_d[m] = d[m]; best_s[m] = arc0[k] + t[m] * L[k]; best_dir[m] = np.arctan2(seg[k, 1], seg[k, 0])
    return best_d, best_s, best_dir, arc0[-1]


def path_metrics(name, x, y, yaw, seconds, success):
    v = route(name); p = np.c_[x, y]
    d, s, direction, length = project(p, v)
    desired = direction + (np.pi if name == "reverse" else 0)
    he = wrap(yaw - desired)
    return dict(rmse_mm=float(np.sqrt(np.mean(d ** 2))), mean_cte_mm=float(d.mean()), max_cte_mm=float(d.max()),
                final_position_error_mm=float(np.hypot(*(p[-1] - v[-1]))), final_heading_error_deg=float(np.degrees(he[-1])),
                rms_heading_error_deg=float(np.degrees(np.sqrt(np.mean(he ** 2)))), completion_time_s=float(seconds),
                completed=bool(success), path_completion_pct=float(min(100.0, 100 * s.max() / length)))


def odometry(counts_l, counts_r, x0, y0, th0, r, B):
    mm = 2 * np.pi * r / CPR
    dl = np.r_[0, np.diff(counts_l)] * mm; dr = np.r_[0, np.diff(counts_r)] * mm
    x, y, th = [x0], [y0], [th0]
    for a, b in zip(dl[1:], dr[1:]):
        dist = (a + b) / 2
        x.append(x[-1] + dist * np.cos(th[-1])); y.append(y[-1] + dist * np.sin(th[-1])); th.append(th[-1] + (b - a) / B)
    return np.array(x), np.array(y), np.array(th)


def physical(name):
    f, a, b = WINDOWS[name]
    d = pd.read_csv(PHYS / f)
    i1 = d.index[(d.t_ms >= a) & (d.t_ms <= b)][0]; j = i1
    while j + 1 < len(d) and d.t_ms[j + 1] >= d.t_ms[j] and d.t_ms[j + 1] <= b + 750:
        j += 1
    w = d.loc[max(0, i1 - 1):j].reset_index(drop=True)
    return w, (b - a) / 1000.0


def vel_series(t_ms, x, y, th):
    dt = np.diff(t_ms) / 1000.0
    ds = np.hypot(np.diff(x), np.diff(y)); sgn = np.sign(np.diff(x) * np.cos(th[:-1]) + np.diff(y) * np.sin(th[:-1]))
    v = np.where(dt > 0, sgn * ds / np.maximum(dt, 1e-9), 0); w = np.where(dt > 0, np.diff(np.unwrap(th)) / np.maximum(dt, 1e-9), 0)
    tm = (t_ms[:-1] + t_ms[1:]) / 2.0
    return tm, v, w


def grid_rmse(ta, va, tb, vb, tmax):
    g = np.arange(0, tmax, 50.0)
    return float(np.sqrt(np.mean((np.interp(g, ta, va) - np.interp(g, tb, vb)) ** 2)))


def main():
    rows = []
    # ---------------- physical robot (two geometric readings of the same encoder counts)
    phys = {}
    for name in SCEN:
        w, dur = physical(name)
        t = w.t_ms.to_numpy(float); t0 = WINDOWS[name][1]
        for ref, (r, B) in GEOM.items():
            x, y, th = odometry(w.encoder_left.to_numpy(float), w.encoder_right.to_numpy(float), w.x_mm[0], w.y_mm[0], w.yaw_rad[0], r, B)
            tm, v, om = vel_series(t - t0, x, y, th)
            phys[(name, ref)] = dict(t=t - t0, x=x, y=y, th=th, tm=tm, v=v, w=om, dur=dur)
            m = path_metrics(name, x, y, th, dur, True)
            m["completed"] = "n/a (no external position reference)"
            rows.append(dict(source="physical", reading=f"encoder counts x {ref} geometry", condition="2026-11-26 run",
                             scenario=SCEN[name], route=name, **m))
    pd.DataFrame(rows).to_csv(MET / "physical_seven_routes.csv", index=False, float_format="%.4f")

    # ---------------- closed loop
    cl = []
    for twin in GEOM:
        for cdir in sorted((RAW / "closed_loop" / twin).iterdir()):
            summ = pd.read_csv(cdir / "summary.csv")
            for rec in summ.to_dict("records"):
                name = rec["scenario"].replace("team_", "")
                tr = pd.read_csv(cdir / f"{rec['scenario']}.csv")
                run = tr[tr.left_cmd.ne(0) | tr.right_cmd.ne(0)]
                if len(run):
                    tr = tr[tr.t_ms >= run.t_ms.iloc[0] - 50]
                m = path_metrics(name, tr.x_mm.to_numpy(), tr.y_mm.to_numpy(), tr.yaw.to_numpy(), rec["seconds"], rec["success"])
                t = tr.t_ms.to_numpy(float) - tr.t_ms.iloc[0]
                tm, v, om = vel_series(t, tr.x_mm.to_numpy(), tr.y_mm.to_numpy(), tr.yaw.to_numpy())
                for ref in GEOM:
                    P = phys[(name, ref)]
                    tmax = min(t[-1], P["t"][-1])
                    m[f"lin_vel_err_vs_phys_{ref}_mm_s"] = grid_rmse(tm, v, P["tm"], P["v"], tmax)
                    m[f"ang_vel_err_vs_phys_{ref}_deg_s"] = float(np.degrees(grid_rmse(tm, om, P["tm"], P["w"], tmax)))
                    # trajectory difference to the physical run on the same time grid
                    g = np.arange(0, tmax, 50.0)
                    dx = np.interp(g, t, tr.x_mm) - np.interp(g, P["t"], P["x"]); dy = np.interp(g, t, tr.y_mm) - np.interp(g, P["t"], P["y"])
                    m[f"traj_rmse_vs_phys_{ref}_mm"] = float(np.sqrt(np.mean(dx ** 2 + dy ** 2)))
                    m[f"end_gap_vs_phys_{ref}_mm"] = float(np.hypot(tr.x_mm.iloc[-1] - P["x"][-1], tr.y_mm.iloc[-1] - P["y"][-1]))
                cl.append(dict(source=f"{twin} twin", condition=cdir.name, scenario=SCEN[name], route=name,
                               reason=rec["reason"], est_final_error_mm=rec["goal_error_est_mm"], **m))
    CL = pd.DataFrame(cl); CL.to_csv(MET / "closed_loop_seven_routes.csv", index=False, float_format="%.4f")

    # ---------------- open-loop replay of the physical commands
    REPLAYS = {"replay": "measured motor map only (no dead zone / delay / asymmetry)",
               "replay_phys_data": "physical environment, profile data",
               "replay_phys_s1130": "physical environment, profile s1130"}
    rp = []; series = {}
    for rdir, envlab in REPLAYS.items():
        for twin in GEOM:
            for name in SCEN:
                d = pd.read_csv(RAW / rdir / twin / f"{name}.csv")
                t = d.t_ms.to_numpy(float) - WINDOWS[name][1]
                mdl = dict(x=d.model_x_mm.to_numpy(), y=d.model_y_mm.to_numpy(), th=d.model_yaw_rad.to_numpy())
                tm, v, om = vel_series(t, mdl["x"], mdl["y"], mdl["th"])
                cl_, cr_ = d.model_left_count.to_numpy(), d.model_right_count.to_numpy()
                pl, pr = d.logged_left_count.to_numpy(float), d.logged_right_count.to_numpy(float)
                dt = np.diff(t) / 1000.0; ok = dt > 0
                spd_err = np.r_[(np.diff(cl_) - np.diff(pl))[ok] / dt[ok], (np.diff(cr_) - np.diff(pr))[ok] / dt[ok]]
                gross = lambda c: float(np.abs(np.diff(c)).sum())  # counts travelled, direction-independent
                rec = dict(environment=envlab, replay=rdir, twin=twin, scenario=SCEN[name], route=name,
                           count_error_left_pct=float(100 * (gross(cl_) - gross(pl)) / max(gross(pl), 1)),
                           count_error_right_pct=float(100 * (gross(cr_) - gross(pr)) / max(gross(pr), 1)),
                           net_count_error_left=float((cl_[-1] - cl_[0]) - (pl[-1] - pl[0])),
                           net_count_error_right=float((cr_[-1] - cr_[0]) - (pr[-1] - pr[0])),
                           wheel_speed_rmse_counts_s=float(np.sqrt(np.mean(spd_err ** 2))), physical_counts_travelled=float(gross(pl) + gross(pr)))
                for ref in GEOM:
                    P = phys[(name, ref)]
                    n = min(len(P["x"]), len(mdl["x"]))
                    e = np.hypot(mdl["x"][:n] - P["x"][:n], mdl["y"][:n] - P["y"][:n])
                    rec[f"pos_rmse_vs_{ref}_mm"] = float(np.sqrt(np.mean(e ** 2)))
                    rec[f"final_pos_err_vs_{ref}_mm"] = float(e[-1])
                    rec[f"final_heading_err_vs_{ref}_deg"] = float(np.degrees(wrap(mdl["th"][n - 1] - P["th"][n - 1])))
                    tmax = min(t[-1], P["t"][-1])
                    rec[f"lin_vel_rmse_vs_{ref}_mm_s"] = grid_rmse(tm, v, P["tm"], P["v"], tmax)
                    rec[f"ang_vel_rmse_vs_{ref}_deg_s"] = float(np.degrees(grid_rmse(tm, om, P["tm"], P["w"], tmax)))
                rp.append(rec); series[(rdir, twin, name)] = dict(t=t, **mdl)
    RP = pd.DataFrame(rp); RP.to_csv(MET / "replay_prediction.csv", index=False, float_format="%.4f")

    # ---------------- hand-pushed odometry trials (external ruler / paper-axis reference)
    od = ROOT / "odometry_data/hand_push_trials/01_personal_tables"
    st = pd.read_csv(od / "straight_trials.csv"); tu = pd.read_csv(od / "turn_trials.csv")
    hp = []
    # Errors from the archived full-odometry replay columns (code_* = 16/90, calibrated_* = 16.85/86.888);
    # the simple recomputation below (mean wheel distance, net heading) is only a cross-check.
    for twin, pre in (("uncalibrated", "code"), ("calibrated", "calibrated")):
        for ds, g in st.assign(err=st[f"{pre}_error_mm"]).groupby("dataset"):
            hp.append(dict(twin=twin, dataset=ds, n=len(g), quantity="distance (mm)", rmse=float(np.sqrt(np.mean(g.err ** 2))),
                           mean_error=float(g.err.mean()),
                           note="independent validation" if ds == "straight_100" else "new runs at the distance used for the radius fit"))
        for ds, g in tu.assign(err=tu[f"{pre}_error_deg"]).groupby("dataset"):
            hp.append(dict(twin=twin, dataset=ds, n=len(g), quantity="heading (deg)", rmse=float(np.sqrt(np.mean(g.err ** 2))),
                           mean_error=float(g.err.mean()), note="used to fit the wheelbase" if ds == "turn_90" else "independent validation"))
    HP = pd.DataFrame(hp); HP.to_csv(MET / "hand_push_odometry_validation.csv", index=False, float_format="%.4f")
    # check against the archived columns
    chk = dict(straight_code=float(np.abs((st.delta_left_counts + st.delta_right_counts) / 2 * 2 * np.pi * 16 / CPR - st.code_x_mm).max()),
               straight_cal=float(np.abs((st.delta_left_counts + st.delta_right_counts) / 2 * 2 * np.pi * 16.85 / CPR - st.calibrated_x_mm).max()),
               turn_code=float(np.abs(np.degrees((tu.delta_right_counts - tu.delta_left_counts) * 2 * np.pi * 16 / CPR / 90) - tu.code_yaw_deg).max()),
               turn_cal=float(np.abs(np.degrees((tu.delta_right_counts - tu.delta_left_counts) * 2 * np.pi * 16.85 / CPR / 86.88825006977393) - tu.calibrated_yaw_deg).max()))
    (MET / "hand_push_recompute_check.json").write_text(json.dumps(chk, indent=2))

    # ---------------- three-way comparison tables
    P = pd.read_csv(MET / "physical_seven_routes.csv")
    cols = ["rmse_mm", "mean_cte_mm", "max_cte_mm", "final_position_error_mm", "final_heading_error_deg", "rms_heading_error_deg",
            "completion_time_s", "path_completion_pct"]
    tw = []
    for name, sc in SCEN.items():
        srcs = [("Physical robot (counts x calibrated geometry)", P[(P.route == name) & P.reading.str.contains("calibrated geometry") & ~P.reading.str.contains("uncalibrated")]),
                ("Physical robot (counts x uncalibrated geometry = logged pose)", P[(P.route == name) & P.reading.str.contains("uncalibrated")])]
        for cond, envlab in (("native", "ideal env., native"), ("fw1126", "ideal env., firmware of 2026-11-26"),
                             ("phys", "physical env., native"), ("phys_fw1126", "physical env., firmware of 2026-11-26")):
            for tw_ in GEOM:
                srcs.append((f"{tw_.capitalize()} twin, {envlab}", CL[(CL.condition == cond) & (CL.route == name) & CL.source.str.startswith(tw_[:5])]))
        for lab, df in srcs:
            r0 = df.iloc[0]
            tw.append(dict(scenario=sc, source=lab, **{c: r0[c] for c in cols}, completed=r0["completed"]))
    pd.DataFrame(tw).to_csv(CMP / "three_way_path_metrics.csv", index=False, float_format="%.3f")
    pcols = ["traj_rmse_vs_phys_calibrated_mm", "end_gap_vs_phys_calibrated_mm", "lin_vel_err_vs_phys_calibrated_mm_s",
             "ang_vel_err_vs_phys_calibrated_deg_s", "traj_rmse_vs_phys_uncalibrated_mm", "end_gap_vs_phys_uncalibrated_mm"]
    for cond in ("fw1126", "phys_fw1126"):
        CL[CL.condition == cond][["source", "scenario", *pcols]].to_csv(CMP / f"closed_loop_vs_physical_{cond}.csv", index=False, float_format="%.3f")
    cl_sum = CL.groupby(["condition", "source"]).agg(passed=("completed", "sum"), runs=("completed", "size"), rmse_mm=("rmse_mm", "mean"),
        mean_cte_mm=("mean_cte_mm", "mean"), max_cte_mm=("max_cte_mm", "max"), final_pos_err_mm=("final_position_error_mm", "mean"),
        abs_final_heading_err_deg=("final_heading_error_deg", lambda s: float(np.abs(s).mean())), time_s=("completion_time_s", "sum"),
        path_completion_pct=("path_completion_pct", "mean"), end_gap_vs_phys_median_mm=("end_gap_vs_phys_calibrated_mm", "median"),
        lin_vel_err_vs_phys_mm_s=("lin_vel_err_vs_phys_calibrated_mm_s", "mean"), ang_vel_err_vs_phys_deg_s=("ang_vel_err_vs_phys_calibrated_deg_s", "mean")).reset_index()
    cl_sum.to_csv(CMP / "closed_loop_summary.csv", index=False, float_format="%.3f")
    summ = RP.groupby(["environment", "twin"]).agg(count_err_left_pct=("count_error_left_pct", lambda s: float(np.sqrt(np.mean(s ** 2)))),
                                  count_err_right_pct=("count_error_right_pct", lambda s: float(np.sqrt(np.mean(s ** 2)))),
                                  wheel_speed_rmse_counts_s=("wheel_speed_rmse_counts_s", "mean"),
                                  pos_rmse_vs_calibrated_mm=("pos_rmse_vs_calibrated_mm", "mean"),
                                  final_pos_err_vs_calibrated_mm=("final_pos_err_vs_calibrated_mm", "mean"),
                                  abs_final_heading_err_vs_calibrated_deg=("final_heading_err_vs_calibrated_deg", lambda s: float(np.abs(s).mean())),
                                  lin_vel_rmse_vs_calibrated_mm_s=("lin_vel_rmse_vs_calibrated_mm_s", "mean"),
                                  ang_vel_rmse_vs_calibrated_deg_s=("ang_vel_rmse_vs_calibrated_deg_s", "mean"),
                                  pos_rmse_vs_uncalibrated_mm=("pos_rmse_vs_uncalibrated_mm", "mean"),
                                  ang_vel_rmse_vs_uncalibrated_deg_s=("ang_vel_rmse_vs_uncalibrated_deg_s", "mean")).reset_index()
    summ.to_csv(CMP / "replay_prediction_summary.csv", index=False, float_format="%.3f")
    np.save(CMP / "replay_series.npy", {"|".join(k): v for k, v in series.items()}, allow_pickle=True)
    print(summ.round(2).to_string(index=False))
    print(cl_sum.round(2).to_string(index=False))
    print(HP.round(3).to_string(index=False)); print(chk)


if __name__ == "__main__":
    main()
