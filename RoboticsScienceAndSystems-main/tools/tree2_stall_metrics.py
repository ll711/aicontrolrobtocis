"""Per-trace metrics for the Tree2 stall ablation. Reuses the signed, segment-aware
geometry of tools/tree2_dynamics_metrics.py unchanged and adds turn radius,
heading overshoot, post-turn oscillations, dead-zone command time and real stall time.
All sampled rows are 50 ms apart (control period)."""
import numpy as np
import pandas as pd
from tree2_dynamics_metrics import metrics as base_metrics

DT = 0.05
TRACK_MM = 90.0


def deadzone_time(trace, left_thr, right_thr):
    moving = trace.running.eq(1) & trace.action.isin(["FORWARD", "REVERSE", "ROTATE"])
    l, r = trace.left_pwm.abs(), trace.right_pwm.abs()
    ldz, rdz = (l > 0) & (l < left_thr), (r > 0) & (r < right_thr)
    lidle, ridle = ldz | (l == 0), rdz | (r == 0)
    single = moving & (ldz ^ rdz) & ~(lidle & ridle)
    dual = moving & lidle & ridle & ((l > 0) | (r > 0))
    return float(single.sum() * DT), float(dual.sum() * DT)


def turn_radius(trace):
    v = (trace.left_mm_s + trace.right_mm_s) / 2
    w = (trace.right_mm_s - trace.left_mm_s) / TRACK_MM
    turning = trace.running.eq(1) & (w.abs() > 0.2)
    if not turning.any():
        return None, None
    radius = (v[turning].abs() / w[turning].abs())
    fwd = turning & trace.action.eq("FORWARD")
    return float(radius.median()), float((v[fwd].abs() / w[fwd].abs()).median()) if fwd.any() else None


def heading_overshoot(enriched):
    """Per route segment (after the first), FORWARD samples only: the largest
    excursion of the travel-heading error to the opposite sign after it first
    crosses zero (deg). REVERSE/ROTATE samples are excluded (no +/-180 wrap)."""
    worst = 0.0
    fwd = enriched[(enriched.segment > 0) & enriched.action.eq("FORWARD")]
    for seg, g in fwd.groupby("segment"):
        h = g.travel_heading_error_deg.to_numpy()
        if len(h) < 2 or abs(h[0]) < 1:
            continue
        sign = np.sign(h[0]); cross = np.flatnonzero(np.sign(h) == -sign)
        if len(cross):
            worst = max(worst, float(np.max(np.abs(h[cross[0]:][np.sign(h[cross[0]:]) == -sign]))))
    return worst


def trace_metrics(trace, route, route_length_mm, left_thr=20, right_thr=23):
    base, enriched = base_metrics(trace, route)
    corners = base.pop("corners")
    stall = trace.running.eq(1) & trace.action.isin(["FORWARD", "REVERSE", "ROTATE"]) & \
        trace.left_mm_s.eq(0) & trace.right_mm_s.eq(0) & ((trace.left_pwm != 0) | (trace.right_pwm != 0))
    stall_by = {f"stall_{a.lower()}_s": float((stall & trace.action.eq(a)).sum() * DT) for a in ("FORWARD", "REVERSE", "ROTATE")}
    single, dual = deadzone_time(trace, left_thr, right_thr)
    r_all, r_fwd = turn_radius(trace)
    moving = trace.t_ms.gt(0)
    post = sum(int(c.get("post_peak_path_crossings", 0) or 0) for c in corners)
    return dict(base, tracking_rmse_mm=base["cross_track_rms_mm"], max_lateral_deviation_mm=base["cross_track_max_mm"],
                heading_rmse_deg=base["travel_heading_error_rms_deg"], heading_overshoot_deg=heading_overshoot(enriched),
                post_turn_oscillations=post, turn_radius_median_mm=r_all, forward_turn_radius_median_mm=r_fwd,
                single_wheel_deadzone_cmd_s=single, dual_wheel_deadzone_cmd_s=dual, stall_s=float(stall.sum() * DT), **stall_by,
                deadzone_reference_left=left_thr, deadzone_reference_right=right_thr,
                path_completion=float(min(1.0, trace.progress.max() / max(route_length_mm, 1e-9))),
                feasibility_lift_s=float(trace.feasibility_status.eq(2).sum() * DT),
                feasibility_pivot_s=float(trace.feasibility_status.eq(3).sum() * DT),
                max_stall_boost=int(max(trace.boost_left.max(), trace.boost_right.max())),
                corners_reached=sum(1 for c in corners if c.get("status") != "corner_not_reached")), enriched
