"""Offline Tree2 stall ablation (no hardware). Builds the real DigitalTwin PDE
physics headless (tests/offline_sim), then runs every policy group x dynamics x
firmware-parameter set over the 17 standard/specified scenarios with 10 ms
physics, 50 ms control, 300 s timeout and the unchanged strict 5 mm criterion.

Groups (cos, forwardSpeedScale, feasibility): A original, B original+constraint,
C no speed scale, D no speed scale+constraint, E no cosine, F no cosine+constraint.
Dynamics: ideal, calibrated, and three explicit dead-zone hypotheses.
"""
import argparse, hashlib, json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from tree2_stall_metrics import trace_metrics  # noqa: E402

GROUPS = {"A_original": "1:1:0", "B_original_plus_constraint": "1:1:1", "C_no_speedscale": "1:0:0",
          "D_no_speedscale_plus_constraint": "1:0:1", "E_no_cosine": "0:1:0", "F_no_cosine_plus_constraint": "0:1:1"}
DYNAMICS = {
    "ideal": ("ideal", {}),
    "calibrated": ("calibrated", {}),
    # Reported physical dead zone, no start/sustain distinction.
    "deadzone_reported_20_23": ("deadzone", {"stiction.left.sustain": 20, "stiction.left.start": 20,
                                             "stiction.right.sustain": 23, "stiction.right.start": 23}),
    # Repository evidence: sustained motion at 22/25, start-up median ~24/26.
    "deadzone_evidence": ("deadzone", {"stiction.left.sustain": 22, "stiction.left.start": 24,
                                       "stiction.right.sustain": 25, "stiction.right.start": 26}),
    # Stress: thresholds above the controller constants (tests stall recovery).
    "deadzone_harsh": ("deadzone", {"stiction.left.sustain": 25, "stiction.left.start": 30,
                                    "stiction.right.sustain": 27, "stiction.right.start": 32}),
}
CONFIGS = {"repo_45_35": (45, 35), "physical_80_45": (80, 45)}


def build(out):
    sources = [ROOT / "tests/offline_sim" / n for n in ("OfflineRollouts.java", "AblationPolicy.java", "PhysicalCommandReplay.java")]
    subprocess.run([sys.executable, str(ROOT / "tests/offline_sim/build_headless_sketch.py"), str(out), *map(str, sources)], check=True)
    files = sorted((ROOT / "DigitalTwin").glob("*.pde")) + sorted((ROOT / "DigitalTwin").glob("*.java")) + sources
    return {p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in files}


def run(job):
    build_dir, folder, spec, mode, props = job
    cmd = ["java", *[f"-D{k}={v}" for k, v in props.items()], "-cp", str(build_dir), "OfflineRollouts", spec, mode, str(folder)]
    out = subprocess.run(cmd, capture_output=True, text=True)
    if out.returncode:
        raise RuntimeError(out.stderr)
    return folder


def collect(folder, meta, thresholds):
    routes = pd.read_csv(folder / "routes.csv"); summary = pd.read_csv(folder / "summary.csv")
    rows = []
    for rec in summary.to_dict("records"):
        name = rec["scenario"]; pts = routes[routes.scenario.eq(name)][["x_mm", "y_mm"]].to_numpy()
        length = float(((pts[1:] - pts[:-1]) ** 2).sum(axis=1).__pow__(.5).sum())
        trace = pd.read_csv(folder / f"{name}.csv")
        m, enriched = trace_metrics(trace, pts, length, *thresholds)
        enriched.to_csv(folder / f"{name}.csv", index=False, float_format="%.9f")
        rows.append(dict(meta, **rec, **m))
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--output", type=Path, default=ROOT / "simulation-results/tree2-stall-fix/ablation")
    ap.add_argument("--build", type=Path, default=ROOT / "build-host/tree2-stall-fix/sketch")
    ap.add_argument("--phase", choices=["all", "rollouts", "metrics", "aggregate"], default="all",
                    help="split long runs: rollouts, then metrics per --config/--dynamics, then aggregate")
    ap.add_argument("--config"); ap.add_argument("--dynamics")
    ap.add_argument("--reuse-build", action="store_true")
    a = ap.parse_args(); a.output.mkdir(parents=True, exist_ok=True)
    if a.phase in ("metrics", "aggregate"):
        return metrics_phase(a)
    hashes = build(a.build) if not a.reuse_build else json.loads((a.output / "source_sha256.json").read_text())
    (a.output / "source_sha256.json").write_text(json.dumps(hashes, indent=2) + "\n")
    jobs, metas = [], []
    for cfg, (P, Q) in CONFIGS.items():
        if a.config and cfg != a.config: continue
        for dyn, (mode, props) in DYNAMICS.items():
            if a.dynamics and dyn != a.dynamics: continue
            for group, mask in GROUPS.items():
                folder = a.output / "rollouts" / cfg / dyn / group
                folder.mkdir(parents=True, exist_ok=True)
                jobs.append((a.build, folder, f"ablation:{mask}:{P}:{Q}", mode, props))
                metas.append(dict(config=cfg, forward_pwm=P, rotate_limit=Q, dynamics=dyn, group=group, mask=mask))
    with ThreadPoolExecutor(max_workers=os.cpu_count() or 2) as pool:
        list(pool.map(run, jobs))
    if a.phase == "rollouts":
        return
    rows = []
    for job, meta in zip(jobs, metas):
        rows += collect(job[1], meta, (20, 23))
    df = pd.DataFrame(rows)
    df.to_csv(a.output / "all_runs_metrics.csv", index=False)
    agg = df.groupby(["config", "dynamics", "group"]).agg(
        passed=("success", "sum"), runs=("success", "size"), completion_mean=("path_completion", "mean"),
        tracking_rmse_mm=("tracking_rmse_mm", "median"), max_lateral_mm=("max_lateral_deviation_mm", "max"),
        heading_rmse_deg=("heading_rmse_deg", "median"), heading_overshoot_deg=("heading_overshoot_deg", "max"),
        post_turn_oscillations=("post_turn_oscillations", "sum"), turn_radius_mm=("turn_radius_median_mm", "median"),
        single_dz_s=("single_wheel_deadzone_cmd_s", "sum"), dual_dz_s=("dual_wheel_deadzone_cmd_s", "sum"),
        stall_s=("stall_s", "sum"), stall_forward_s=("stall_forward_s", "sum"), stall_reverse_s=("stall_reverse_s", "sum"),
        stall_rotate_s=("stall_rotate_s", "sum"), end_error_mm_median=("goal_error_mm", "median"),
        timeouts=("reason", lambda s: int((s == "timeout").sum())),
        tree1_early_stop=("reason", lambda s: int(s.str.startswith("Tree1 STOP").sum()))).reset_index()
    agg.to_csv(a.output / "group_summary.csv", index=False)
    (a.output / "run_config.json").write_text(json.dumps(dict(
        physics_step_ms=10, control_step_ms=50, timeout_s=300, goal_tolerance_mm=5.0,
        success="controller stopped AND Tree1 terminal AND endpoint distance <= 5.0 mm (unchanged)",
        groups=GROUPS, dynamics={k: dict(mode=v[0], parameters=v[1]) for k, v in DYNAMICS.items()},
        configs=CONFIGS, deadzone_reference_for_command_metrics="sustain thresholds of each dead-zone dynamics; 20/23 (reported) for ideal and calibrated",
        source_sha256=hashes, tree2_weights="StampC3_Template/Tree2MeasuredModel.h unchanged"), indent=2) + "\n")
    print(agg.pivot_table(index=["config", "dynamics"], columns="group", values="passed").to_string())



def metrics_phase(a):
    parts = a.output / "metrics_parts"; parts.mkdir(exist_ok=True)
    if a.phase == "metrics":
        rows = []
        for cfg, (P, Q) in CONFIGS.items():
            if a.config and cfg != a.config: continue
            for dyn in DYNAMICS:
                if a.dynamics and dyn != a.dynamics: continue
                for group, mask in GROUPS.items():
                    folder = a.output / "rollouts" / cfg / dyn / group
                    summary = pd.read_csv(folder / "summary.csv")
                    if len(summary) != 17: raise RuntimeError("incomplete " + str(folder))
                    for rec in summary.to_dict("records"):
                        last = pd.read_csv(folder / (rec["scenario"] + ".csv"), usecols=["t_ms"]).t_ms.iloc[-1]
                        if abs(last - rec["seconds"] * 1000) > 10: raise RuntimeError("truncated trace " + str(folder))
                    props = DYNAMICS[dyn][1]
                    thr = (props.get("stiction.left.sustain", 20), props.get("stiction.right.sustain", 23))
                    rows += collect(folder, dict(config=cfg, forward_pwm=P, rotate_limit=Q, dynamics=dyn, group=group, mask=mask), thr)
        pd.DataFrame(rows).to_csv(parts / f"{a.config or 'all'}__{a.dynamics or 'all'}.csv", index=False)
        print("metrics rows", len(rows)); return
    df = pd.concat([pd.read_csv(p) for p in sorted(parts.glob("*.csv"))], ignore_index=True)
    if len(df) != len(CONFIGS) * len(DYNAMICS) * len(GROUPS) * 17: raise RuntimeError("missing metric parts: %d" % len(df))
    df.to_csv(a.output / "all_runs_metrics.csv", index=False)
    agg = df.groupby(["config", "dynamics", "group"], sort=False).agg(
        passed=("success", "sum"), runs=("success", "size"), completion_mean=("path_completion", "mean"),
        tracking_rmse_mm=("tracking_rmse_mm", "median"), max_lateral_mm=("max_lateral_deviation_mm", "max"),
        heading_rmse_deg=("heading_rmse_deg", "median"), heading_overshoot_deg=("heading_overshoot_deg", "max"),
        post_turn_oscillations=("post_turn_oscillations", "sum"), turn_radius_mm=("turn_radius_median_mm", "median"),
        single_dz_s=("single_wheel_deadzone_cmd_s", "sum"), dual_dz_s=("dual_wheel_deadzone_cmd_s", "sum"),
        stall_s=("stall_s", "sum"), stall_forward_s=("stall_forward_s", "sum"), stall_reverse_s=("stall_reverse_s", "sum"),
        stall_rotate_s=("stall_rotate_s", "sum"), end_error_mm_median=("goal_error_mm", "median"),
        timeouts=("reason", lambda s: int((s == "timeout").sum())),
        tree1_early_stop=("reason", lambda s: int(s.str.startswith("Tree1 STOP").sum()))).reset_index()
    agg.to_csv(a.output / "group_summary.csv", index=False)
    (a.output / "run_config.json").write_text(json.dumps(dict(
        physics_step_ms=10, control_step_ms=50, timeout_s=300, goal_tolerance_mm=5.0,
        success="controller stopped AND Tree1 terminal AND endpoint distance <= 5.0 mm (unchanged)",
        groups=GROUPS, dynamics={k: dict(mode=v[0], parameters=v[1]) for k, v in DYNAMICS.items()},
        configs=CONFIGS, deadzone_reference_for_command_metrics="sustain thresholds of each dead-zone dynamics; 20/23 (reported) for ideal and calibrated",
        tree2_weights="StampC3_Template/Tree2MeasuredModel.h unchanged"), indent=2) + "\n")
    print(agg.pivot_table(index=["config", "dynamics"], columns="group", values="passed", sort=False).to_string())


if __name__ == "__main__":
    main()
