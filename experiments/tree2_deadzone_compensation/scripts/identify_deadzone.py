#!/usr/bin/env python3
"""Motor dead-zone identification from REAL-CAR data only (no simulation input).

Sources (read-only):
  RoboticsScienceAndSystems-main/controldata/*_[LR]_NN.csv   36 speed-loop runs, 20 ms, FORWARD PWM only
  experiments/tree1_odometry_heading_feedback/data/clean/physical_*.csv
                                                             7 team route runs (127c76f), ~56 ms, both signs
Per wheel and per direction it separates
  * START (break-away from rest): events where a wheel at rest receives a command in a direction;
    bracket = [highest PWM held >= HOLD_MS without motion, lowest PWM at which motion began],
  * SUSTAIN (keep turning): a wheel already turning in that direction is commanded PWM p;
    outcome = still turning over the next window or stopped while the command stayed on,
and the PWM->speed map, the command->motion latency and the coast after a zero command.
Writes ../data/*.csv and ../data/deadzone_identification.json.
"""
import glob, json, math
from pathlib import Path
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
REPO = EXP.parents[1]
OUT = EXP / "data"; OUT.mkdir(exist_ok=True)
MM_PER_COUNT = 2 * math.pi * 16.85 / 358.3   # calibrated effective radius (personal calibration)


def load_controldata():
    rows = []
    for f in sorted(glob.glob(str(REPO / "RoboticsScienceAndSystems-main/controldata/*.csv"))):
        n = Path(f).name
        if "angle_bins" in n or "summary" in n or "(1)" in n:
            continue
        d = pd.read_csv(f, encoding="utf-8-sig")
        d = d.rename(columns={"timestamp_ms": "t_ms", "left_count": "cl", "right_count": "cr", "left_pwm": "ul", "right_pwm": "ur"})
        d["run"] = n
        rows.append(d[["run", "t_ms", "phase", "ul", "ur", "cl", "cr"]])
    return pd.concat(rows, ignore_index=True)


def load_routes():
    rows = []
    for f in sorted(glob.glob(str(REPO / "experiments/tree1_odometry_heading_feedback/data/clean/physical_*.csv"))):
        d = pd.read_csv(f)
        d = d.rename(columns={"left_pwm": "ul", "right_pwm": "ur", "encoder_left": "cl", "encoder_right": "cr"})
        d["run"] = Path(f).stem
        d["phase"] = "ROUTE"
        rows.append(d[["run", "t_ms", "phase", "ul", "ur", "cl", "cr"]])
    return pd.concat(rows, ignore_index=True)


def wheel_events(df, source, hold_ms, window_ms):
    """Start and sustain events per wheel and direction."""
    starts, sustain, coast, speed = [], [], [], []
    for run, d in df.groupby("run", sort=False):
        t = d.t_ms.to_numpy(float)
        for w, (uc, cc) in {"left": ("ul", "cl"), "right": ("ur", "cr")}.items():
            u = d[uc].to_numpy(float); c = d[cc].to_numpy(float)
            dc = np.r_[0, np.diff(c)]
            n = len(t)
            for sgn, sname in ((1, "forward"), (-1, "reverse")):
                mv = sgn * dc >= 1                     # counted motion in this direction during the interval
                # --- START: rest for >= hold_ms with zero or other-sign command, then a command in this direction
                i = 1
                while i < n:
                    if sgn * u[i] >= 1 and not (sgn * u[i - 1] >= 1):
                        # rest before the command?
                        j = i - 1; rest_ms = 0
                        while j > 0 and dc[j] == 0 and t[i] - t[j] < 400:
                            j -= 1
                        rest_ms = t[i] - t[j]
                        if rest_ms >= hold_ms:
                            k = i; held_fail = 0.0; first = None
                            while k < n and sgn * u[k] >= 1:
                                if mv[k] and k > i:
                                    first = k; break
                                # u[k-1] was held over interval (k-1, k] without motion
                                if k > i and t[k] - t[i] >= hold_ms:
                                    held_fail = max(held_fail, sgn * u[k - 1])
                                k += 1
                            if first is not None:
                                starts.append(dict(source=source, run=run, wheel=w, direction=sname,
                                                   cmd_first=sgn * u[i], pwm_at_motion=sgn * u[first - 1],
                                                   pwm_max_before=float(np.max(sgn * u[i:first])),
                                                   latency_ms=t[first] - t[i], held_without_motion=held_fail,
                                                   started=True))
                            else:
                                starts.append(dict(source=source, run=run, wheel=w, direction=sname,
                                                   cmd_first=sgn * u[i], pwm_at_motion=np.nan,
                                                   pwm_max_before=float(np.max(sgn * u[i:k])) if k > i else sgn * u[i],
                                                   latency_ms=np.nan, held_without_motion=held_fail,
                                                   started=False, held_ms=t[min(k, n - 1)] - t[i]))
                            i = k
                    i += 1
                # --- SUSTAIN: turning in this direction over the last window, commanded p >= 1 in this direction
                for k in range(1, n):
                    if sgn * u[k - 1] < 1:
                        continue
                    j0 = max(1, int(np.searchsorted(t, t[k - 1] - window_ms, side="left")))
                    if j0 > k - 1 or not mv[j0:k].all():   # turning in this direction over the past window
                        continue
                    j1 = int(np.searchsorted(t, t[k - 1] + window_ms, side="right"))
                    idx = np.arange(k, min(j1, n))
                    if len(idx) == 0:
                        continue
                    if len(idx) > 1 and not (sgn * u[idx[:-1]] >= 1).all():
                        continue
                    held = sgn * u[np.r_[k - 1, idx[:-1]]]
                    p = float(held.min())
                    kept = bool(mv[idx].any())
                    sustain.append(dict(source=source, run=run, wheel=w, direction=sname, pwm=p, kept=kept))
                # --- COAST: turning, then command 0 (or reversed)
                for k in range(2, n - 3):
                    if sgn * u[k - 1] >= 1 and sgn * u[k] < 1 and mv[k - 1] and mv[k]:
                        j = k + 1; cnt = 0
                        while j < n and sgn * dc[j] >= 1 and t[j] - t[k] < 500:
                            cnt += sgn * dc[j]; j += 1
                        coast.append(dict(source=source, run=run, wheel=w, direction=sname, pwm_before=sgn * u[k - 1],
                                          next_cmd=sgn * u[k], coast_counts=cnt, coast_mm=cnt * MM_PER_COUNT,
                                          coast_ms=t[j - 1] - t[k] if j - 1 > k else 0.0))
                # --- steady speed per PWM: command constant over 3 intervals and moving
                for k in range(3, n):
                    if sgn * u[k - 1] >= 1 and u[k - 1] == u[k - 2] == u[k - 3] and (mv[k - 2:k + 1]).all():
                        dt = (t[k] - t[k - 1]) / 1000.0
                        if dt > 0:
                            speed.append(dict(source=source, wheel=w, direction=sname, pwm=sgn * u[k - 1],
                                              speed_mm_s=sgn * dc[k] * MM_PER_COUNT / dt))
    return pd.DataFrame(starts), pd.DataFrame(sustain), pd.DataFrame(coast), pd.DataFrame(speed)


def summarise(starts, sustain, coast, speed):
    res = {}
    for (src, w, dr), g in starts.groupby(["source", "wheel", "direction"]):
        ok = g[g.started]
        res.setdefault(f"{w}_{dr}", {})[f"start_{src}"] = dict(
            events=int(len(g)), started=int(len(ok)),
            pwm_at_motion_min=float(ok.pwm_at_motion.min()) if len(ok) else None,
            pwm_at_motion_p10=float(ok.pwm_at_motion.quantile(.1)) if len(ok) else None,
            pwm_at_motion_median=float(ok.pwm_at_motion.median()) if len(ok) else None,
            pwm_at_motion_p90=float(ok.pwm_at_motion.quantile(.9)) if len(ok) else None,
            highest_pwm_held_without_motion=float(g.held_without_motion.max()) if len(g) else None,
            latency_ms_median=float(ok.latency_ms.median()) if len(ok) else None,
            never_started=int((~g.started).sum()))
    for (src, w, dr), g in sustain.groupby(["source", "wheel", "direction"]):
        by = g.groupby("pwm").kept.agg(["size", "mean"]).reset_index()
        lost = g[~g.kept]
        res.setdefault(f"{w}_{dr}", {})[f"sustain_{src}"] = dict(
            samples=int(len(g)), lowest_pwm_kept=float(g[g.kept].pwm.min()) if g.kept.any() else None,
            highest_pwm_lost=float(lost.pwm.max()) if len(lost) else None, lost_events=int(len(lost)),
            by_pwm={int(r.pwm): [int(r["size"]), round(float(r["mean"]), 4)] for _, r in by.iterrows() if r["size"] >= 3})
    for (src, w, dr), g in coast.groupby(["source", "wheel", "direction"]):
        res.setdefault(f"{w}_{dr}", {})[f"coast_{src}"] = dict(events=int(len(g)), coast_mm_median=float(g.coast_mm.median()),
                                                                coast_mm_p90=float(g.coast_mm.quantile(.9)),
                                                                coast_ms_median=float(g.coast_ms.median()))
    fits = []
    for (src, w, dr), g in speed.groupby(["source", "wheel", "direction"]):
        m = g.groupby("pwm").speed_mm_s.agg(["size", "median"]).reset_index()
        m = m[m["size"] >= 5]
        if len(m) >= 2:
            a, b = np.polyfit(m.pwm, m["median"], 1, w=np.sqrt(m["size"]))
            fits.append(dict(source=src, wheel=w, direction=dr, pwm_min=int(m.pwm.min()), pwm_max=int(m.pwm.max()),
                             points=len(m), gain_mm_s_per_pwm=a, intercept_mm_s=b, zero_speed_pwm=-b / a))
        elif len(m) == 1:
            fits.append(dict(source=src, wheel=w, direction=dr, pwm_min=int(m.pwm.min()), pwm_max=int(m.pwm.max()),
                             points=1, single_point_speed=float(m["median"].iloc[0])))
        res.setdefault(f"{w}_{dr}", {})[f"speed_{src}"] = {int(r.pwm): [int(r["size"]), round(float(r["median"]), 1)] for _, r in m.iterrows()}
    return res, pd.DataFrame(fits)


def main():
    cd = load_controldata(); cd = cd[cd.phase.isin(["STRAIGHT", "TURN", "SETTLE"])]
    rt = load_routes()
    out = []
    for df, src, hold, win in ((cd, "controldata_20ms", 60, 60), (rt, "routes_56ms", 110, 120)):
        out.append(wheel_events(df, src, hold, win))
    starts = pd.concat([o[0] for o in out], ignore_index=True)
    sustain = pd.concat([o[1] for o in out], ignore_index=True)
    coast = pd.concat([o[2] for o in out], ignore_index=True)
    speed = pd.concat([o[3] for o in out], ignore_index=True)
    starts.to_csv(OUT / "start_events.csv", index=False, float_format="%.3f")
    sustain.groupby(["source", "wheel", "direction", "pwm"]).kept.agg(["size", "sum"]).reset_index().to_csv(OUT / "sustain_by_pwm.csv", index=False)
    coast.to_csv(OUT / "coast_events.csv", index=False, float_format="%.3f")
    res, fits = summarise(starts, sustain, coast, speed)
    fits.to_csv(OUT / "pwm_speed_fits.csv", index=False, float_format="%.4f")
    speed.groupby(["source", "wheel", "direction", "pwm"]).speed_mm_s.agg(["size", "median"]).reset_index().to_csv(OUT / "speed_by_pwm.csv", index=False, float_format="%.2f")
    (OUT / "deadzone_identification.json").write_text(json.dumps(res, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(res, indent=1)[:6000]); print(fits.round(3).to_string())


if __name__ == "__main__":
    main()
