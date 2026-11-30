#!/usr/bin/env python3
"""Real-vehicle feedback round: B / G / G-DZ / G-DZ-V2 campaigns on the SIM-ONLY extended wheel model
(tests/offline_sim/FeedbackRollouts.java, dz.model=on) with the LOAD-DEPENDENT thresholds identified from
the 2026-11-30 ground logs (one-wheel pivot and spin-in-place need more PWM than straight driving).

Groups (all with integer-count odometry, est=counts; success = Tree1 terminal AND true pose within 5 mm):
  B       direction fix only, Tree2 dead-zone compensation off (frozen copy of the G-DZ round sources)
  G       heading-feedback supervisor (frozen copy of the Digital Twin round sources)
  GDZ     G + Tree2 dead-zone compensation (frozen copy of the sources before this round = firmware 04a9f5a4a)
  GDZV2   GDZ + this round: >=2-count motion evidence, pivot-stall LIFT fallback, compensation ceiling 45,
          Tree2 -> Tree1 feasibility feedback (current sources)
  V2_*    single-module ablations of GDZV2

  python rv_campaign.py run     --campaign NAME --groups B,G,GDZ,GDZV2 --pwm 45 --cond s1130_mid --routes rv
  python rv_campaign.py metrics --campaign NAME
  python rv_campaign.py summary --campaign NAME
"""
import argparse, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import pandas as pd

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
sys.path.insert(0, str(EXP.parent / "tree2_deadzone_compensation/scripts"))
import dz_campaign as dzc  # noqa: E402
dc = dzc.dc

dc.ROUTESETS["rv"] = EXP / "data/rv_routes.csv"
V2OFF = {"tree2.dz.movingCounts": 1, "tree2.dz.pivotFallbackDecisions": 0, "tree2.dz.compCeiling": 0,
         "tree1.fb.feasDecisions": 0}
dc.GROUPS.update({
    "B": ("headDZ_rv", {"variant": "DIRECTION_FIX", "tree2.dz": "false"}, False),
    "G": ("headG_rv", {"variant": "LATEST"}, True),
    "GDZ": ("headDZ_rv", {"variant": "LATEST"}, True),
    "GDZV2": ("headV2", {"variant": "LATEST"}, True),
    # every new module disabled: must reproduce GDZ (identity check)
    "V2_off": ("headV2", {"variant": "LATEST", **V2OFF}, True),
    "V2_nomove": ("headV2", {"variant": "LATEST", "tree2.dz.movingCounts": 1}, True),
    "V2_nofallback": ("headV2", {"variant": "LATEST", "tree2.dz.pivotFallbackDecisions": 0}, True),
    "V2_noceiling": ("headV2", {"variant": "LATEST", "tree2.dz.compCeiling": 0}, True),
    "V2_nofeas": ("headV2", {"variant": "LATEST", "tree1.fb.feasDecisions": 0}, True),
    "V2_feasonly": ("headV2", {"variant": "LATEST", "tree2.dz.movingCounts": 1, "tree2.dz.pivotFallbackDecisions": 0,
                               "tree2.dz.compCeiling": 0}, True),
})
S = {"est": "counts", "dz.model": "on"}


def load(straight_l, straight_r, pivot_start, pivot_sus, spin_start, spin_sus, tail=False):
    d = {**S, "dz.left.fwd.start": straight_l, "dz.right.fwd.start": straight_r,
         "dz.left.pivot.start": pivot_start, "dz.right.pivot.start": pivot_start,
         "dz.left.pivot.sustain": pivot_sus, "dz.right.pivot.sustain": pivot_sus,
         "dz.left.spin.start": spin_start, "dz.right.spin.start": spin_start,
         "dz.left.spin.sustain": spin_sus, "dz.right.spin.sustain": spin_sus}
    if not tail:
        d.update({"dz.left.tailProb": 0, "dz.right.tailProb": 0})
    return d


# Interval scenarios for the 2026-11-30 session (REAL_DATA_AUDIT.md / DIGITAL_TWIN_CALIBRATION.md):
#   straight start from rest: left (46, 51] (no counts at 45/46/49, moved at 50-51 in two runs),
#                             right (40, 45] (1-2 counts at 39/40, 7 counts at 42-44; moved at once at 45)
#   straight sustain: <= 28 left, <= 26 right (still turning at 28/26)
#   one-wheel pivot: start > 41 (no motion at 29-41 for 1.3 s); sustain in [25, 29] (decayed 11->4->0 counts at 25-29)
#   spin in place: start > 39 (no motion at 38/39 for 1.1 s); sustain unobserved
dc.COND.update({
    "dz_data": ({**S}, "previous-round DT: data medians, load-independent thresholds"),
    "s1130_low": (load(47, 41, 42, 27, 40, 30), "lowest values consistent with 2026-11-30 (pivot 42, spin 40)"),
    "s1130_mid": (load(49, 43, 50, 28, 46, 32), "mid interval (pivot 50, spin 46 > ceiling 45)"),
    "s1130_high": (load(51, 45, 60, 29, 60, 35), "highest tested (pivot/spin 60)"),
    "s1130_lowtail": (load(47, 41, 42, 27, 40, 30, tail=True), "s1130_low + data break-away tail"),
    "pivot_only": (load(23, 25, 45, 28, 23, 20), "only the one-wheel pivot is load-dependent (start 45)"),
    "spin_only": (load(23, 25, 23, 20, 42, 30), "only spin-in-place is load-dependent (start 42)"),
    "s1130_delay": ({**load(47, 41, 42, 27, 40, 30), "pert.actuationDelayMs": 50}, "s1130_low + 50 ms actuation delay"),
    "s1130_asym": ({**load(47, 41, 42, 27, 40, 30), "pert.leftGain": 1.059}, "s1130_low + L/R gain asymmetry"),
})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("phase", choices=["run", "metrics", "summary"])
    ap.add_argument("--campaign", required=True); ap.add_argument("--groups", default="B,G,GDZ,GDZV2")
    ap.add_argument("--pwm", default="45"); ap.add_argument("--cond", default="s1130_low"); ap.add_argument("--dyn", default="calibrated")
    ap.add_argument("--routes", default="rv"); ap.add_argument("--extra", default=""); ap.add_argument("--tag", default="")
    ap.add_argument("--workers", type=int, default=2)
    a = ap.parse_args()
    dzc.EXP = EXP  # metrics() and the run folders live under this experiment
    root = EXP / "sim" / a.campaign
    if a.phase == "run":
        extra = dict(kv.split("=", 1) for kv in a.extra.split(",") if kv)
        jobs = [(g, p, c, d, a.routes, root / (g + a.tag) / p / c / d, extra) for g in a.groups.split(",")
                for p in a.pwm.split(",") for c in a.cond.split(",") for d in a.dyn.split(",")]
        with ThreadPoolExecutor(a.workers) as ex:
            for out in ex.map(dc.run_one, jobs):
                print(out)
    elif a.phase == "metrics":
        print("rows", len(dzc.metrics(a.campaign)))
    else:
        df = pd.read_csv(root / "all_runs.csv")
        t = dzc.table(df).reset_index(); t.to_csv(root / "summary_by_group.csv", index=False, float_format="%.3f")
        pd.set_option("display.width", 250)
        print(t.round(2).to_string(index=False))


if __name__ == "__main__":
    main()
