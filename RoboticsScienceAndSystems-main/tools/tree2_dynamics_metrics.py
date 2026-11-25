"""Signed, segment-aware tracking metrics and explicitly censored settling.

No first-entry timestamp is named settling time. The continuous hold is 0.5 s,
and the requested post-corner window is 3 s, truncated by next corner or STOP.
"""
import numpy as np
import pandas as pd


def wrap(a):
    return np.arctan2(np.sin(a),np.cos(a))


def settling(t,error,band_mm=2.0,hold_s=.5,requested_window_s=3.0):
    t=np.asarray(t,dtype=float);e=np.asarray(error,dtype=float)
    if len(t)==0:
        return dict(status="no_observation",first_entry_s=None,dwell_start_s=None,dwell_confirmed_s=None,
                    sustained_to_window_end_s=None,observation_s=0.,window_complete=False,entire_window_stable=False)
    t=t-t[0];inside=np.abs(e)<=band_mm
    entry=np.flatnonzero(inside)
    first=float(t[entry[0]]) if len(entry) else None
    dwell_start=dwell_confirm=None
    for start in entry:
        end=int(np.searchsorted(t,t[start]+hold_s-1e-9))
        if end<len(t) and inside[start:end+1].all():
            dwell_start=float(t[start]);dwell_confirm=float(t[end]);break
    outside=np.flatnonzero(~inside)
    suffix=int(outside[-1]+1) if len(outside) else 0
    sustained=float(t[suffix]) if suffix<len(t) and t[-1]-t[suffix]>=hold_s-1e-9 else None
    complete=bool(t[-1]>=requested_window_s-1e-7)
    status="settled_in_full_window" if complete and sustained is not None else (
        "not_settled" if complete else "insufficient_observation")
    return dict(status=status,first_entry_s=first,dwell_start_s=dwell_start,dwell_confirmed_s=dwell_confirm,
                sustained_to_window_end_s=sustained,observation_s=float(t[-1]),window_complete=complete,
                entire_window_stable=bool(complete and inside.all()),band_mm=band_mm,hold_s=hold_s,
                requested_window_s=requested_window_s)


def geometry(trace,route):
    route=np.asarray(route,dtype=float);vectors=np.diff(route,axis=0)
    lengths=np.linalg.norm(vectors,axis=1);good=lengths>1e-9
    starts=route[:-1][good];vectors=vectors[good];lengths=lengths[good]
    tangent=vectors/lengths[:,None];cumulative=np.r_[0,np.cumsum(lengths)]
    # Progress is original Tree1's monotonic 1 mm resampled arc index. At a
    # self-intersection this retains route order instead of jumping branches.
    active=np.searchsorted(cumulative[1:],trace.progress.to_numpy()*1.0,side="right")
    active=np.minimum(active,len(lengths)-1)
    pos=trace[["x_mm","y_mm"]].to_numpy()
    rel=pos-starts[active];tan=tangent[active]
    signed=tan[:,0]*rel[:,1]-tan[:,1]*rel[:,0]
    along=np.einsum("ij,ij->i",rel,tan)
    clipped=np.clip(along,0,lengths[active]);nearest=np.full(len(trace),np.inf)
    active_distance=np.linalg.norm(rel-clipped[:,None]*tan,axis=1)
    for start,vec,length in zip(starts,tangent,lengths):
        delta=pos-start;projection=np.clip(delta@vec,0,length)
        nearest=np.minimum(nearest,np.linalg.norm(delta-projection[:,None]*vec,axis=1))
    heading=wrap(np.arctan2(tan[:,1],tan[:,0])-trace.yaw.to_numpy())
    reverse=trace.action.eq("REVERSE").to_numpy()
    travel_heading=wrap(heading-reverse*np.pi)
    return dict(segment=active,signed=signed,heading=heading,travel_heading=travel_heading,
                nearest=nearest,active_distance=active_distance,starts=starts,tangents=tangent,lengths=lengths)


def crossing_counts(signed,segment,action,threshold=.5):
    count=0;last=0;key=None
    for e,seg,mode in zip(signed,segment,action):
        k=(int(seg),str(mode))
        if k!=key:last=0;key=k
        if mode not in ("FORWARD","REVERSE"):continue
        side=1 if e>threshold else -1 if e<-threshold else 0
        if side:
            if last and last!=side:count+=1
            last=side
    return count


def pwm_events(trace,segment):
    all_flips=same_segment_flips=unexpected=error_following=wrong=0
    last_all=0;last_sign=last_desired=0;last_key=None
    for diff,a,seg,mode in zip(trace.right_pwm-trace.left_pwm,trace.angle_rad,segment,trace.action):
        sign=int(np.sign(diff));desired=int(-np.sign(a)) if abs(a)>.00628318531 else 0
        if sign and last_all and sign!=last_all:all_flips+=1
        if sign:last_all=sign
        key=(int(seg),str(mode))
        if key!=last_key:last_sign=last_desired=0;last_key=key
        if mode not in ("FORWARD","REVERSE"):continue
        if sign and desired and sign!=desired:wrong+=1
        if sign and last_sign and sign!=last_sign:
            same_segment_flips+=1
            if desired and last_desired and desired==last_desired:unexpected+=1
            else:error_following+=1
        if sign:last_sign=sign
        if desired:last_desired=desired
    modes=trace.action.to_numpy()
    return dict(pwm_all_sign_flips=all_flips,pwm_same_segment_moving_flips=same_segment_flips,
                pwm_unexpected_flips_same_error_sign=unexpected,pwm_error_following_flips=error_following,
                pwm_wrong_direction_samples=wrong,
                rotate_entries=int(np.sum((modes=="ROTATE") & np.r_[True,modes[1:]!=modes[:-1]])),
                rotate_mode_transitions=int(np.sum((modes[1:]!=modes[:-1]) & ((modes[1:]=="ROTATE") | (modes[:-1]=="ROTATE")))),
                rotate_forward_transitions=int(np.sum(((modes[1:]=="ROTATE") & (modes[:-1]=="FORWARD")) | ((modes[1:]=="FORWARD") & (modes[:-1]=="ROTATE")))))


def corner_metrics(trace,g):
    results=[];time=trace.t_ms.to_numpy()/1000;segments=g["segment"]
    for seg in range(1,len(g["lengths"])):
        hits=np.flatnonzero(segments==seg)
        if not len(hits):
            results.append(dict(segment=seg,status="corner_not_reached"));continue
        start=int(hits[0]);indices=hits[time[hits]-time[start]<=3.0+1e-7]
        # Never interpolate through a subsequent turn or extend a short window.
        elapsed=time[indices]-time[start];error=g["signed"][indices]
        row=dict(segment=seg,corner_start_s=float(time[start]),**settling(elapsed,error))
        for delay in (1,2,3):
            row[f"signed_cross_at_{delay}s_mm"]=float(np.interp(delay,elapsed,error)) if elapsed[-1]>=delay-1e-7 else None
            row[f"heading_at_{delay}s_deg"]=float(np.degrees(np.interp(delay,elapsed,g["travel_heading"][indices]))) if elapsed[-1]>=delay-1e-7 else None
        row["max_abs_cross_mm"]=float(np.max(np.abs(error)))
        row["signed_path_crossings"]=crossing_counts(error,segments[indices],trace.action.to_numpy()[indices])
        peak=int(np.argmax(np.abs(error)))
        after_peak=np.flatnonzero((np.abs(error)<=2.0) & (np.arange(len(error))>peak))
        row["post_peak_first_entry_s"]=float(elapsed[after_peak[0]]) if len(after_peak) else None
        row["post_peak_path_crossings"]=crossing_counts(error[peak:],segments[indices][peak:],trace.action.to_numpy()[indices][peak:])
        results.append(row)
    return results


def metrics(trace,route):
    g=geometry(trace,route);moving=trace.t_ms.gt(0).to_numpy()
    if not moving.any():moving=np.ones(len(trace),dtype=bool)
    err=g["signed"][moving]
    result=dict(cross_track_rms_mm=float(np.sqrt(np.mean(err**2))),
                cross_track_max_mm=float(np.max(np.abs(err))),signed_cross_mean_mm=float(np.mean(err)),
                signed_cross_min_mm=float(err.min()),signed_cross_max_mm=float(err.max()),
                nearest_path_rms_mm=float(np.sqrt(np.mean(g["nearest"][moving]**2))),
                active_segment_distance_rms_mm=float(np.sqrt(np.mean(g["active_distance"][moving]**2))),
                heading_error_rms_deg=float(np.degrees(np.sqrt(np.mean(g["heading"][moving]**2)))),
                travel_heading_error_rms_deg=float(np.degrees(np.sqrt(np.mean(g["travel_heading"][moving]**2)))),
                signed_path_crossings=crossing_counts(g["signed"],g["segment"],trace.action.to_numpy()),
                mean_abs_diff_pwm=float(np.mean(np.abs((trace.right_pwm-trace.left_pwm)[moving]))),
                mean_abs_average_pwm=float(np.mean(np.abs((trace.right_pwm+trace.left_pwm)[moving]/2))),
                **pwm_events(trace,g["segment"]),corners=corner_metrics(trace,g))
    enriched=trace.assign(segment=g["segment"],signed_cross_mm=g["signed"],
                          path_heading_error_deg=np.degrees(g["heading"]),travel_heading_error_deg=np.degrees(g["travel_heading"]),
                          nearest_path_distance_mm=g["nearest"])
    return result,enriched
