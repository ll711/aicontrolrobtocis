"""Grouped empirical forward motor identification; never retrains either tree.

Encoder-derived speeds and preceding commands are averaged over 100 ms. Fits
exclude the first 500 ms of each phase. Session/target splits reuse the existing
preassigned groups. A static fit to closed-loop acquisition is descriptive, not
an independently excited causal plant model. No inertia/deadzone is deployed.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from tree2_data import split_name

ROOT = Path(__file__).resolve().parents[1]
MM_COUNT = 2 * math.pi * 16 / 358.3


def save_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def read_raw():
    frames, files, duplicates = [], {}, {}
    for path in sorted((ROOT / "controldata").glob("*.csv")):
        files[path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
    for path in sorted((ROOT / "controldata").glob("*.csv")):
        canonical = re.sub(r"\(\d+\)(?=\.csv$)", "", path.name)
        if canonical != path.name:
            if files[canonical] != files[path.name]:
                raise ValueError("Conflicting duplicate " + path.name)
            duplicates[path.name] = canonical
            continue
        if not re.fullmatch(r"\d{8}_\d{6}_\d+_[LR]_\d+\.csv", path.name):
            continue
        frame = pd.read_csv(path)
        if frame.isna().any().any() or not frame.timestamp_ms.diff().dropna().gt(0).all():
            raise ValueError("Missing values or nonmonotonic time " + path.name)
        frame["session"] = path.stem
        frame["date"] = path.name[:8]
        frame["split"] = split_name(int(frame.target_angle_deg.iloc[0]))
        frame["group"] = frame.session + ":" + frame.trial.astype(str)
        frames.append(frame)
    return pd.concat(frames, ignore_index=True), files, duplicates


def prepare(frame):
    frame = frame.copy()
    group = frame.groupby("group", sort=False)
    frame["dt_ms"] = group.timestamp_ms.diff()
    phase_start = frame.timestamp_ms.where(frame.phase.ne(group.phase.shift()))
    frame["phase_age_ms"] = frame.timestamp_ms - phase_start.groupby(frame.group).ffill()
    # Each speed interval ends at this encoder sample. PWM at its start is the
    # only causal command convention defensible without acquisition source code.
    for side in ("left", "right"):
        frame[side + "_encoder20"] = group[side + "_count"].diff() * MM_COUNT * 1000 / frame.dt_ms
        delta_t = frame.timestamp_ms - group.timestamp_ms.shift(5)
        frame[side + "_encoder100"] = (frame[side + "_count"] - group[side + "_count"].shift(5)) * MM_COUNT * 1000 / delta_t
        prior = group[side + "_pwm"].shift()
        # All normal intervals are 20 ms; remove gaps before fitting below.
        frame[side + "_command100"] = prior.groupby(frame.group).transform(lambda s: s.rolling(5).mean())
        frame[side + "_range100"] = prior.groupby(frame.group).transform(lambda s: s.rolling(5).max()-s.rolling(5).min())
    frame["window_ms"] = frame.timestamp_ms - group.timestamp_ms.shift(5)
    frame["fit_valid"] = (frame.trial.gt(0) & frame.phase.isin(["STRAIGHT", "TURN"])
                          & frame.phase_age_ms.ge(500) & frame.window_ms.between(100, 110))
    return frame


def fit(data, side, affine):
    x, y = data[side + "_command100"].to_numpy(), data[side + "_encoder100"].to_numpy()
    # Equal total weight per trial prevents longer turns dominating the fit.
    w = 1 / data.groupby("group").group.transform("size").to_numpy(dtype=float)
    xmat = np.column_stack([x, np.ones(len(x))]) if affine else x[:, None]
    coef = np.linalg.lstsq(xmat * np.sqrt(w[:, None]), y * np.sqrt(w), rcond=None)[0]
    return [float(coef[0]), float(coef[1]) if affine else 0.0]


def scores(y, prediction):
    error = np.asarray(prediction) - np.asarray(y)
    return dict(n=len(error), mae_mm_s=float(np.mean(np.abs(error))),
                rmse_mm_s=float(np.sqrt(np.mean(error**2))), bias_mm_s=float(np.mean(error)))


def predict(p, model):
    p = np.asarray(p, dtype=float)
    a, b, lo, hi = (model[k] for k in ("gain", "intercept", "support_min_pwm", "support_max_pwm"))
    # The unobserved gap to zero is a continuity assumption, NOT a fitted deadzone.
    return np.where(p < 0, 1.25*p,
                    np.where(p < lo, p*(a*lo+b)/lo,
                             np.where(p > hi, p*(a*hi+b)/hi, a*p+b)))


def identify(frame, out):
    report, models, fit_rows = {}, {}, []
    for side in ("left", "right"):
        valid = frame.fit_valid & frame[side + "_command100"].gt(0)
        d = frame[valid].copy()
        candidates = {}
        for name, affine in (("proportional", False), ("affine", True)):
            a, b = fit(d[d.split.eq("train")], side, affine)
            candidates[name] = dict(gain=a, intercept=b, scores={
                split: scores(g[side+"_encoder100"], a*g[side+"_command100"]+b)
                for split, g in d.groupby("split")})
        selected = min(candidates, key=lambda k: candidates[k]["scores"]["validation"]["rmse_mm_s"])
        a, b = (candidates[selected][k] for k in ("gain", "intercept"))
        train = d[d.split.eq("train")]
        # Supported range is the densely sampled PWM range, not transient outliers.
        counts = train.groupby(train[side+"_command100"].round()).size()
        dense = counts[counts >= 100].index.to_numpy()
        model = dict(gain=a, intercept=b, support_min_pwm=float(dense.min()), support_max_pwm=float(dense.max()),
                     selected=selected, low_pwm="unvalidated linear bridge to zero",
                     negative_pwm="uncalibrated original ideal fallback", high_pwm="unvalidated proportional extension")
        models[side] = model
        baselines = {split: dict(ideal=scores(g[side+"_encoder100"],1.25*g[side+"_command100"]),
                                calibrated=scores(g[side+"_encoder100"],predict(g[side+"_command100"],model)))
                     for split,g in d.groupby("split")}
        trial_scores={}
        for split,g in d.groupby("split"):
            errors=g.assign(abs_error=np.abs(predict(g[side+"_command100"],model)-g[side+"_encoder100"]))
            trial_scores[split]=float(errors.groupby("group").abs_error.mean().mean())
        directions = {direction: scores(g[side+"_encoder100"],predict(g[side+"_command100"],model))
                      for direction,g in d[d.split.eq("test")].groupby("direction")}
        # Direction and date cannot be separated by this acquisition design.
        date_stress = {}
        for date in sorted(d.date.unique()):
            training = d[d.split.eq("train") & d.date.ne(date)]
            holdout = d[d.date.eq(date)]
            aa, bb = fit(training,side,selected=="affine")
            date_stress[date] = scores(holdout[side+"_encoder100"],aa*holdout[side+"_command100"]+bb)
        # Bootstrap complete training sessions, never individual adjacent rows.
        rng=np.random.default_rng(42)
        session_stats=[]
        sessions=sorted(train.session.unique())
        for _ in range(160):
            sampled=rng.choice(sessions,len(sessions),replace=True)
            blocks=[]
            for index,s in enumerate(sampled):
                block=train[train.session.eq(s)].copy()
                block["group"]=block.group+"|bootstrap"+str(index)
                blocks.append(block)
            boot=pd.concat(blocks,ignore_index=True)
            session_stats.append(fit(boot,side,selected=="affine"))
        ci=np.quantile(session_stats,[.025,.975],axis=0)
        # PWM history lags are diagnostic only; no physical time constant is inferred.
        lag_results=[]
        for lag in range(0,11):
            p=frame.groupby("group")[side+"_command100"].shift(lag)
            # Same rows for every lag, so changing sample count cannot create
            # an artificial apparent optimum in this diagnostic.
            mask=valid & p.notna() & frame.phase_age_ms.ge(700)
            dd=frame[mask].copy();dd[side+"_command100"]=p[mask]
            aa,bb=fit(dd[dd.split.eq("train")],side,selected=="affine")
            v=dd[dd.split.eq("validation")]
            lag_results.append(dict(lag_ms=lag*20,**scores(v[side+"_encoder100"],aa*v[side+"_command100"]+bb)))
        # Export one row per session/trial/phase for reproducible grouped diagnostics.
        d["prediction_mm_s"]=predict(d[side+"_command100"],model)
        bytrial=d.groupby(["session","trial","direction","date","split","phase"]).agg(
            n=("prediction_mm_s","size"),pwm=(side+"_command100","mean"),
            speed=(side+"_encoder100","mean"),prediction=("prediction_mm_s","mean")).reset_index()
        bytrial["wheel"]=side;fit_rows.append(bytrial)
        pwm_bins=d.assign(pwm_bin=d[side+"_command100"].round()).groupby(["split","direction","pwm_bin"])[side+"_encoder100"].agg(["size","median","mean","std"]).reset_index()
        pwm_bins.to_csv(out/f"{side}_pwm_bins.csv",index=False)
        report[side]=dict(model=model,candidates=candidates,baselines=baselines,test_by_direction=directions,
                          equal_trial_mae_mm_s=trial_scores,
                          leave_date_out=date_stress,session_bootstrap_95=dict(gain=ci[:,0].tolist(),intercept=ci[:,1].tolist()),
                          diagnostic_lags=lag_results,
                          apparent_zero_crossing_pwm=-b/a if a else None,
                          positive_observed_min_pwm=int(frame.loc[frame[side+"_pwm"].gt(0),side+"_pwm"].min()))
    pd.concat(fit_rows).to_csv(out/"trial_fit_summary.csv",index=False)
    return models,report


def response_audit(frame, out):
    responses=[];startups=[]
    for (session,trial),g in frame[frame.trial.gt(0)].groupby(["session","trial"],sort=False):
        turns=g[g.phase.eq("TURN")]
        t0=turns.timestamp_ms.iloc[0]
        straight=g[g.phase.eq("STRAIGHT")]
        for side in ("left","right"):
            command=straight[straight[side+"_pwm"].gt(0)]
            if command.empty:continue
            motion=straight[(straight.timestamp_ms>=command.timestamp_ms.iloc[0]) & straight[side+"_encoder20"].gt(0)]
            if motion.empty:continue
            startups.append(dict(session=session,trial=int(trial),direction=g.direction.iloc[0],wheel=side,
                                 first_positive_pwm=int(command[side+"_pwm"].iloc[0]),
                                 first_motion_pwm=int(motion[side+"_pwm"].iloc[0]),
                                 first_encoder_motion_delay_ms=int(motion.timestamp_ms.iloc[0]-command.timestamp_ms.iloc[0])))
        if turns.timestamp_ms.iloc[-1]-t0<800:
            continue
        for side in ("left","right"):
            v=g[side+"_encoder20"].to_numpy()
            t=(g.timestamp_ms.to_numpy()-t0)/1000
            before=(t>=-.2)&(t<0);after=(t>=.4)&(t<=.7)
            if before.sum()<3 or after.sum()<3:continue
            v0=float(np.median(v[before]));v1=float(np.median(v[after]))
            if abs(v1-v0)<15:continue
            # Three-sample average + 60 ms hold; this also includes filtering delay.
            smooth=pd.Series(v).rolling(3,min_periods=3).mean().to_numpy()
            reached=(smooth-v0)/(v1-v0)>=.5
            hit=None
            for i in np.flatnonzero((t>=0)&(t<=.5)):
                if i+3<len(t) and reached[i:i+4].all():hit=float(t[i]);break
            responses.append(dict(session=session,trial=int(trial),direction=g.direction.iloc[0],wheel=side,
                                  initial_speed_mm_s=v0,final_speed_mm_s=v1,half_response_s=hit))
    pd.DataFrame(responses).to_csv(out/"turn_response_events.csv",index=False)
    pd.DataFrame(startups).to_csv(out/"startup_ramp_events.csv",index=False)
    noise={}
    for side in ("left","right"):
        active=frame[frame.fit_valid]
        changes=frame[frame[side+"_mm_s"].ne(frame.groupby("group")[side+"_mm_s"].shift())]
        gaps=changes.groupby("group").timestamp_ms.diff().dropna()
        noise[side]=dict(telemetry_change_gap_ms_median=float(gaps.median()),
                         telemetry_change_gap_ms_p90=float(gaps.quantile(.9)),
                         count20_minus_count100_rms_mm_s=float(np.sqrt(np.mean((active[side+"_encoder20"]-active[side+"_encoder100"])**2))),
                         telemetry_minus_encoder100_rms_mm_s=float(np.sqrt(np.mean((active[side+"_mm_s"]-active[side+"_encoder100"])**2))))
    theta=frame.groupby("group").theta_rad.diff()
    count_yaw=(frame.groupby("group").right_count.diff()-frame.groupby("group").left_count.diff())*MM_COUNT/90
    # Pose resets occur at trial boundaries; use only within-trial finite differences.
    mismatch=np.arctan2(np.sin(theta-count_yaw),np.cos(theta-count_yaw)).dropna()
    summaries={}
    for direction in ("L","R"):
        for side in ("left","right"):
            v=[e["half_response_s"] for e in responses if e["direction"]==direction and e["wheel"]==side and e["half_response_s"] is not None]
            summaries[direction+"_"+side]=dict(measured_events=len(v),median_s=float(np.median(v)) if v else None,
                                             p90_s=float(np.quantile(v,.9)) if v else None)
    return dict(noise=noise,turn_half_response=summaries,
                startup_ramp={side:dict(events=len(v),median_first_motion_pwm=float(np.median([e['first_motion_pwm'] for e in v])),
                                      median_first_encoder_motion_delay_ms=float(np.median([e['first_encoder_motion_delay_ms'] for e in v])))
                              for side in ('left','right') if (v:=[e for e in startups if e['wheel']==side])},
                yaw_count_increment_rmse_rad=float(np.sqrt(np.mean(mismatch**2))),
                yaw_count_increment_max_abs_rad=float(np.max(np.abs(mismatch))))


def figures(frame,models,out):
    fig,axes=plt.subplots(1,2,figsize=(11,4))
    for ax,side in zip(axes,("left","right")):
        d=frame[frame.fit_valid & frame.split.eq("test")]
        for direction,color in (("L","#2864b7"),("R","#d56830")):
            g=d[d.direction.eq(direction)]
            bins=g.groupby(g[side+"_command100"].round())[side+"_encoder100"].agg(["median","std","size"])
            bins=bins[bins["size"]>=25]
            ax.errorbar(bins.index,bins["median"],yerr=bins["std"],fmt=".",alpha=.6,label=direction+" batch: median +/- SD",color=color)
        x=np.linspace(0,75,300)
        ax.plot(x,1.25*x,"--",color="0.5",label="original ideal")
        supported=(x>=models[side]["support_min_pwm"])&(x<=models[side]["support_max_pwm"])
        ax.plot(x,predict(x,models[side]),"--",color="#20855b",alpha=.6,label="unvalidated extensions")
        ax.plot(x[supported],predict(x[supported],models[side]),color="#20855b",label="empirical supported fit")
        ax.axvspan(0,models[side]["support_min_pwm"],alpha=.08,color="red")
        ax.axvspan(models[side]["support_max_pwm"],75,alpha=.08,color="red")
        ax.set(xlabel="PWM",ylabel="wheel speed [mm/s]",title=side+" (held-out sessions)")
        ax.grid(alpha=.2);ax.legend(fontsize=7)
    fig.tight_layout();fig.savefig(out/"motor_mapping.png",dpi=150);plt.close(fig)


def export_java(models,path):
    text="// Generated by tools/analyze_motor_dynamics.py. Static empirical forward fit only.\n"
    text+="public final class MotorCalibration {\n"
    for side in ("left","right"):
        m=models[side]
        text+="  public static final double[] "+side.upper()+"={"+",".join(format(m[k],".17g") for k in ("gain","intercept","support_min_pwm","support_max_pwm"))+"};\n"
    text+='''  public static boolean supported(double p, boolean left) {
    double[] m=left?LEFT:RIGHT; return p==0 || (p>=m[2] && p<=m[3]);
  }
  public static double speedMmS(double p, boolean left) {
    double[] m=left?LEFT:RIGHT;
    if(p<0) return 1.25*p; // explicitly uncalibrated reverse fallback
    if(p<m[2]) return p*(m[0]*m[2]+m[1])/m[2];
    if(p>m[3]) return p*(m[0]*m[3]+m[1])/m[3];
    return m[0]*p+m[1];
  }
}
'''
    path.write_text(text,encoding="utf-8")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,default=ROOT/"simulation-results/dynamics-calibration/identification")
    args=parser.parse_args();out=args.output;out.mkdir(parents=True,exist_ok=True)
    raw,files,duplicates=read_raw();frame=prepare(raw)
    models,identification=identify(frame,out)
    response=response_audit(frame,out)
    split=[]
    for session,g in frame.groupby("session"):
        split.append(dict(session=session,direction=g.direction.iloc[0],date=g.date.iloc[0],
                          split=g.split.iloc[0],rows=len(g),trials=int(g.trial.max()),fit_rows=int(g.fit_valid.sum())))
    pd.DataFrame(split).to_csv(out/"session_splits.csv",index=False)
    report=dict(raw_rows=len(frame),sessions=len(split),trials=frame[frame.trial.gt(0)].groupby("group").ngroups,
                phases={str(k):int(v) for k,v in frame.phase.value_counts().items()},
                duplicate_files=duplicates,raw_sha256=files,missing_values=int(raw.isna().sum().sum()),
                mm_per_count=MM_COUNT,wheel_separation_mm=90,
                nominal_yaw_13_pwm_deg_s=math.degrees(13*1.25/90),
                batches=frame.groupby(["date","direction"]).size().rename("rows").reset_index().to_dict("records"),
                sampling_gap_ms=frame.dt_ms.dropna().value_counts().sort_index().rename_axis("dt_ms").reset_index(name="rows").to_dict("records"),
                identification=identification,response=response,
                limitations=["PWM changes during target-speed acquisition; the original acquisition feedback implementation is unavailable, so this association is not causal identification.",
                             "No positive command below left=22/right=25 and no negative command: startup deadzone and reverse response unidentifiable.",
                             "Direction is confounded with acquisition date; encoder-derived heading is not external ground truth.",
                             "Static fit has no inferred inertia, friction, battery, or slip; out-of-support portions are explicit assumptions."])
    save_json(out/"identification.json",report)
    save_json(ROOT/"models/motor_forward_empirical_v1.json",dict(version="empirical-forward-static-v1",models=models,
              training="train sessions only, equal trial weights, preceding 100 ms PWM, encoder increments, phase age >=500 ms",
              selection="validation session RMSE",seed=42,bootstrap_sessions=160,mm_per_count=MM_COUNT))
    export_java(models,ROOT/"DigitalTwin/MotorCalibration.java")
    figures(frame,models,out)
    print(json.dumps(dict(rows=len(frame),models=models,response=response),indent=2))


if __name__=="__main__":main()
