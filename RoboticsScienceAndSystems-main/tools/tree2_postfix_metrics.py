"""Extra per-trace metrics for the post-fix path validation. Wraps the unchanged
tools/tree2_stall_metrics.py (which wraps tools/tree2_dynamics_metrics.py)."""
import numpy as np
import pandas as pd
from tree2_stall_metrics import trace_metrics, DT

STATUS = {0: "NOT_APPLIED", 1: "UNCHANGED", 2: "LIFT", 3: "PIVOT", 4: "IDLE", 5: "SPIN"}


def turn_completion(enriched, route):
    """A corner counts as completed when, on the new segment, the travel heading
    error (direction of travel, so REVERSE travel counts) is within 5 deg while
    the robot has progressed at least min(50 mm, half the segment) along it.
    The travel mode at completion is recorded."""
    pts = np.asarray(route, float); seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    seg = seg[seg > 1e-9]; cum = np.r_[0, np.cumsum(seg)]
    out = []
    for k in range(1, len(seg)):
        need = cum[k] + min(50.0, 0.5 * seg[k])
        ok = enriched[(enriched.progress >= need) & enriched.action.isin(["FORWARD", "REVERSE"]) &
                      (enriched.travel_heading_error_deg.abs() <= 5)]
        out.append(dict(corner=k, completed=bool(len(ok)),
                        completed_at_s=float(ok.t_ms.iloc[0] / 1000) if len(ok) else None,
                        completed_mode=str(ok.action.iloc[0]) if len(ok) else None))
    return out


def status_switching(trace):
    fwd = trace[trace.action.isin(["FORWARD", "REVERSE"]) & trace.feasibility_status.isin([1, 2, 3, 5])]
    s = fwd.feasibility_status.to_numpy(); t = fwd.t_ms.to_numpy() / 1000
    change = np.flatnonzero(s[1:] != s[:-1]) + 1
    lift_pivot = int(sum(1 for i in change if {s[i - 1], s[i]} == {2, 3}))
    peak = 0
    for i in change:
        peak = max(peak, int(np.sum((t[change] >= t[i]) & (t[change] < t[i] + 1.0))))
    return dict(feasibility_switches=int(len(change)), lift_pivot_switches=lift_pivot,
                max_feasibility_switches_per_s=peak)


def markers(trace, enriched):
    """Positions for plots: turn onsets (|heading error| rises through 15 deg while
    FORWARD/ROTATE), ROTATE->FORWARD switches, max lateral deviation, final stop."""
    a = np.degrees(trace.angle_rad.abs().to_numpy()); act = trace.action.to_numpy()
    onset = [i for i in range(1, len(a)) if a[i] >= 15 > a[i - 1] and act[i] in ("FORWARD", "ROTATE")]
    r2f = [i for i in range(1, len(act)) if act[i - 1] == "ROTATE" and act[i] == "FORWARD"]
    moving = enriched.index[enriched.t_ms > 0]
    imax = int(enriched.loc[moving, "signed_cross_mm"].abs().idxmax()) if len(moving) else 0
    return dict(turn_onset=onset, rotate_to_forward=r2f, max_deviation=imax, final=len(trace) - 1)


def run_metrics(trace, route, route_length_mm, summary_row, thresholds):
    m, enriched = trace_metrics(trace, route, route_length_mm, *thresholds)
    turns = turn_completion(enriched, route)
    m.update(status_switching(trace))
    m["feasibility_spin_s"] = float(trace.feasibility_status.eq(5).sum() * DT)
    m["turns_total"] = len(turns)
    m["turns_completed"] = int(sum(t["completed"] for t in turns))
    m["turns_completed_in_reverse"] = int(sum(t["completed"] and t["completed_mode"] == "REVERSE" for t in turns))
    a = trace.action.to_numpy()
    m["reverse_travel_s"] = float((a == "REVERSE").sum() * DT)
    m["all_turns_completed"] = bool(all(t["completed"] for t in turns)) if turns else None
    m["runtime_s"] = float(summary_row["seconds"])
    m["reverse_deadlock"] = bool(summary_row["reason"] == "timeout" and m["stall_reverse_s"] >= 5)
    m["forward_deadlock"] = bool(summary_row["reason"] == "timeout" and m["stall_forward_s"] >= 5)
    m["tree1_early_stop"] = bool(str(summary_row["reason"]).startswith("Tree1 STOP"))
    m["timeout_without_stall"] = bool(summary_row["reason"] == "timeout" and m["stall_s"] < 5)
    m["rotate_entries"] = m.get("rotate_entries", 0)
    return m, enriched, turns
