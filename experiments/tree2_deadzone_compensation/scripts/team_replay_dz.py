#!/usr/bin/env python3
"""Team 7 routes x 4 PWM sets through the GUI controller path (UserRouteReplay, unchanged team
script and route_vertices.csv) for B, G and GD, ideal / calibrated / DigitalTwin dead-zone models.
Reuses the metric definitions of ../../digital_twin_tree1_validation/scripts/team_replay.py."""
import subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "digital_twin_tree1_validation/scripts"))
import team_replay as tr  # noqa: E402

tr.OUT = HERE.parent / "sim/team7_replay"
tr.CTRL = {"B": ("head", ["-Dtree1.feedback=false", "-Dtree2.dz=false"]), "G": ("headG", []), "GD": ("head", [])}
STICTION = {"deadzone_evidence": ["-Dstiction.left.sustain=22", "-Dstiction.left.start=24", "-Dstiction.right.sustain=25", "-Dstiction.right.start=26"],
            "deadzone_harsh": ["-Dstiction.left.sustain=25", "-Dstiction.left.start=30", "-Dstiction.right.sustain=27", "-Dstiction.right.start=32"]}
tr.DYNS = ["ideal", "calibrated", "deadzone_evidence", "deadzone_harsh"]


def run_one(job):
    c, (f, t), dyn = job
    sk, props = tr.CTRL[c]
    out = tr.OUT / c / f"{f}_{t}" / dyn
    out.mkdir(parents=True, exist_ok=True)
    mode = "deadzone" if dyn.startswith("deadzone") else dyn
    r = subprocess.run(["java", *props, *STICTION.get(dyn, []), "-cp", str(tr.SK / sk), "UserRouteReplay",
                        str(tr.VAL / "route_vertices.csv"), str(out), str(f), str(t), mode], capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(r.stderr[-2000:])


if __name__ == "__main__":
    if sys.argv[1] == "run":
        jobs = [(c, ft, d) for c in tr.CTRL for ft in tr.COMBOS for d in tr.DYNS]
        with ThreadPoolExecutor(2) as ex:
            list(ex.map(run_one, jobs))
        print("runs", len(jobs))
    else:
        df = tr.metrics()
        g = df.groupby(["controller", "dynamics", "forward_pwm", "rotate_limit"]).agg(
            passed=("success", "sum"), runs=("success", "size"), rmse=("nearest_path_rmse_mm", "mean"),
            max_lat=("nearest_path_max_mm", "max"), time_s=("seconds", "sum"), end_err=("endpoint_mm", "mean")).reset_index()
        g.to_csv(tr.OUT / "team28_summary.csv", index=False, float_format="%.3f")
        print(g.round(2).to_string(index=False))
