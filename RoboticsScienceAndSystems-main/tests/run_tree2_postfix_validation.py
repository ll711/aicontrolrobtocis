"""Post-fix DigitalTwin closed-loop path validation (offline only, no hardware).

4 PWM parameter sets x {original, feasibility layer} x 5 dynamics x 17 routes,
using the committed controller sources unchanged: the parametrised simulator
policy tests/offline_sim/AblationPolicy.java (cos=1, forwardSpeedScale=1) with
feasibility 0/1. Before any run, the phase 'equivalence' proves that at 45/35
this policy is byte-identical to the deployed DigitalTwin controller with the
layer on and off. 10 ms physics, 50 ms control, 300 s timeout, strict 5 mm.
Phases keep each shell call short: equivalence, rollouts, metrics, aggregate.
"""
import argparse, hashlib, json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from tree2_postfix_metrics import run_metrics  # noqa: E402

OUT = ROOT / "simulation-results/tree2-postfix-path-validation"
BUILD = ROOT / "build-host/tree2-postfix-validation/sketch"
# Controller -> feasibility level of tests/offline_sim/AblationPolicy (0 off, 1 v1, 2 v2).
CONFIGS = {"A_45_35": (45, 35), "B_60_45": (60, 45), "C_80_45": (80, 45), "D_80_60": (80, 60)}
CONTROLLERS = {"original": "1:1:0", "feasibility": "1:1:1"}
V2_CONTROLLERS = {"original": "1:1:0", "fix_v1": "1:1:1", "fix_v2": "1:1:2"}
# Route-direction patch (Tree1): same v2 motor layer, Tree1 keep-route-direction off vs on.
PATHFIX_CONTROLLERS = {"fix_v2": "1:1:2", "fix_v2_path": "1:1:2"}
# JVM properties per controller. Earlier validations predate the patch, so they pin it off.
CONTROLLER_PROPS = {}
DEFAULT_CONTROLLER_PROPS = {"tree1.keepRouteDirection": "false", "tree1.feedback": "false"}
# Tree 1 heading-feedback supervisor (experiments/tree1_odometry_heading_feedback): same v2
# motor layer and direction lock, supervisor off vs on.
FEEDBACK_CONTROLLERS = {"fix_v2_path": "1:1:2", "fix_v2_path_fb": "1:1:2"}
DYNAMICS = {
    "ideal": ("ideal", {}),
    "calibrated": ("calibrated", {}),
    "deadzone_20_23": ("deadzone", {"stiction.left.sustain": 20, "stiction.left.start": 20,
                                    "stiction.right.sustain": 23, "stiction.right.start": 23}),
    "deadzone_evidence": ("deadzone", {"stiction.left.sustain": 22, "stiction.left.start": 24,
                                       "stiction.right.sustain": 25, "stiction.right.start": 26}),
    "deadzone_harsh": ("deadzone", {"stiction.left.sustain": 25, "stiction.left.start": 30,
                                    "stiction.right.sustain": 27, "stiction.right.start": 32}),
}


def java(spec, mode, props, folder, extra=()):
    cmd = ["java", *extra, *[f"-D{k}={v}" for k, v in props.items()], "-cp", str(BUILD), "OfflineRollouts", spec, mode, str(folder)]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode: raise RuntimeError(r.stderr)
    return r.stdout


def build():
    src = [ROOT / "tests/offline_sim" / n for n in ("OfflineRollouts.java", "AblationPolicy.java", "PhysicalCommandReplay.java")]
    subprocess.run([sys.executable, str(ROOT / "tests/offline_sim/build_headless_sketch.py"), str(BUILD), *map(str, src)], check=True)
    files = sorted((ROOT / "DigitalTwin").glob("*.pde")) + sorted((ROOT / "DigitalTwin").glob("*.java")) + src + \
        [ROOT / "StampC3_Template" / n for n in ("Tree2MotorFeasibility.h", "Tree2MotorController.cpp", "Tree2MotorController.h",
                                                 "Tree2MeasuredModel.h", "Tree2ControlPolicy.h", "tree1_model.hpp")]
    h = {p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    (OUT / "source_sha256.json").write_text(json.dumps(h, indent=2) + "\n")
    git = subprocess.run(["git", "--no-optional-locks", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    (OUT / "git_head.txt").write_text(git + "\n")


def equivalence():
    rows = []
    v2 = "fix_v2" in CONTROLLERS
    cases = (("feasibility" if not v2 else "fix_v1", "ablation:1:1:1:45:35",
              ["-Dtree2.feasibility.spin=false", "-Dtree2.feasibility.reverse=false"]),
             ("original", "ablation:1:1:0:45:35", ["-Dtree2.feasibility=false"]))
    if v2: cases = (("fix_v2", "ablation:1:1:2:45:35", []),) + cases
    for dyn in ("ideal", "calibrated", "deadzone_20_23"):
        mode, props = DYNAMICS[dyn]
        for name, spec, extra in cases:
            a = OUT / "equivalence" / dyn / (name + "_parametrised"); b = OUT / "equivalence" / dyn / (name + "_deployed")
            java(spec, mode, props, a); java("deployed", mode, props, b, extra)
            files = sorted(p.name for p in a.glob("*.csv"))
            same = all((a / f).read_bytes() == (b / f).read_bytes() for f in files)
            rows.append(dict(dynamics=dyn, controller=name, files=len(files), byte_identical=same))
            if not same: raise AssertionError(f"policy differs from deployed controller: {dyn} {name}")
    pd.DataFrame(rows).to_csv(OUT / "equivalence" / "equivalence.csv", index=False)
    print(pd.DataFrame(rows).to_string(index=False))


def jobs(cfg_filter=None, dyn_filter=None):
    for cfg, (P, Q) in CONFIGS.items():
        if cfg_filter and cfg != cfg_filter: continue
        for dyn, (mode, props) in DYNAMICS.items():
            if dyn_filter and dyn != dyn_filter: continue
            for ctl, mask in CONTROLLERS.items():
                yield dict(config=cfg, forward_pwm=P, rotate_limit=Q, dynamics=dyn, controller=ctl,
                           spec=f"ablation:{mask}:{P}:{Q}", mode=mode,
                           props={**props, **CONTROLLER_PROPS.get(ctl, DEFAULT_CONTROLLER_PROPS)},
                           folder=OUT / "rollouts" / cfg / dyn / ctl)


def rollouts(a):
    js = list(jobs(a.config, a.dynamics))
    for j in js: j["folder"].mkdir(parents=True, exist_ok=True)
    with ThreadPoolExecutor(max_workers=os.cpu_count() or 2) as pool:
        list(pool.map(lambda j: java(j["spec"], j["mode"], j["props"], j["folder"]), js))
    print("rollout folders", len(js))


def metrics(a):
    parts = OUT / "metrics_parts"; parts.mkdir(exist_ok=True)
    rows, turns_rows = [], []
    for j in jobs(a.config, a.dynamics):
        f = j["folder"]; routes = pd.read_csv(f / "routes.csv"); summary = pd.read_csv(f / "summary.csv")
        if len(summary) != 17: raise RuntimeError("incomplete " + str(f))
        thr = (j["props"].get("stiction.left.sustain", 20), j["props"].get("stiction.right.sustain", 23))
        meta = {k: j[k] for k in ("config", "forward_pwm", "rotate_limit", "dynamics", "controller")}
        for rec in summary.to_dict("records"):
            name = rec["scenario"]; pts = routes[routes.scenario.eq(name)][["x_mm", "y_mm"]].to_numpy()
            length = float(((pts[1:] - pts[:-1]) ** 2).sum(axis=1).__pow__(.5).sum())
            trace = pd.read_csv(f / f"{name}.csv")
            if abs(trace.t_ms.iloc[-1] - rec["seconds"] * 1000) > 10: raise RuntimeError("truncated " + str(f / name))
            m, enriched, turns = run_metrics(trace, pts, length, rec, thr)
            enriched.to_csv(f / f"{name}.csv", index=False, float_format="%.9f")
            rows.append(dict(meta, **rec, **m))
            for t in turns: turns_rows.append(dict(meta, scenario=name, **t))
    tag = f"{a.config or 'all'}__{a.dynamics or 'all'}"
    pd.DataFrame(rows).to_csv(parts / f"{tag}.csv", index=False)
    pd.DataFrame(turns_rows).to_csv(parts / f"{tag}__turns.csv", index=False)
    print("metric rows", len(rows))


def aggregate(a):
    parts = OUT / "metrics_parts"
    df = pd.concat([pd.read_csv(p) for p in sorted(parts.glob("*.csv")) if not p.name.endswith("__turns.csv")], ignore_index=True)
    turns = pd.concat([pd.read_csv(p) for p in sorted(parts.glob("*__turns.csv"))], ignore_index=True)
    expect = len(CONFIGS) * len(DYNAMICS) * len(CONTROLLERS) * 17
    if len(df) != expect or df.duplicated(["config", "dynamics", "controller", "scenario"]).any():
        raise RuntimeError(f"metric rows {len(df)} != {expect}")
    df.to_csv(OUT / "all_runs_metrics.csv", index=False); turns.to_csv(OUT / "all_turns.csv", index=False)
    g = df.groupby(["config", "dynamics", "controller"], sort=False).agg(
        passed=("success", "sum"), runs=("success", "size"), turns_completed=("turns_completed", "sum"),
        turns_total=("turns_total", "sum"), turns_in_reverse=("turns_completed_in_reverse", "sum"),
        reverse_travel_s=("reverse_travel_s", "sum"), rotate_forward_switches=("rotate_forward_transitions", "sum"), tracking_rmse_mm_median=("tracking_rmse_mm", "median"),
        max_lateral_mm=("max_lateral_deviation_mm", "max"), heading_overshoot_deg_max=("heading_overshoot_deg", "max"),
        oscillations=("post_turn_oscillations", "sum"), turn_radius_mm_median=("turn_radius_median_mm", "median"),
        stall_s=("stall_s", "sum"), stall_forward_s=("stall_forward_s", "sum"), stall_reverse_s=("stall_reverse_s", "sum"),
        runtime_s_median=("runtime_s", "median"), end_error_mm_median=("goal_error_mm", "median"),
        reverse_deadlocks=("reverse_deadlock", "sum"), forward_deadlocks=("forward_deadlock", "sum"),
        tree1_early_stops=("tree1_early_stop", "sum"), timeouts_without_stall=("timeout_without_stall", "sum"),
        lift_pivot_switches=("lift_pivot_switches", "sum"), spin_s=("feasibility_spin_s", "sum"), max_switches_per_s=("max_feasibility_switches_per_s", "max"),
        pivot_s=("feasibility_pivot_s", "sum"), lift_s=("feasibility_lift_s", "sum"), max_boost=("max_stall_boost", "max"),
        pwm_unexpected_flips=("pwm_unexpected_flips_same_error_sign", "sum")).reset_index()
    g.to_csv(OUT / "group_summary.csv", index=False)
    (OUT / "run_config.json").write_text(json.dumps(dict(
        physics_step_ms=10, control_step_ms=50, timeout_s=300, goal_tolerance_mm=5.0,
        success="controller stopped AND Tree1 terminal AND endpoint distance <= 5.0 mm (unchanged)",
        configs=CONFIGS, controllers=CONTROLLERS, dynamics={k: dict(mode=v[0], parameters=v[1]) for k, v in DYNAMICS.items()},
        turn_completed="new segment, FORWARD, |travel heading error| <= 5 deg after >= min(50 mm, half segment) progress",
        weights="Tree1/Tree2 unchanged; no training or tuning"), indent=2) + "\n")
    print(g.pivot_table(index=["config", "dynamics"], columns="controller", values="passed", sort=False).to_string())


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("phase", choices=["build", "equivalence", "rollouts", "metrics", "aggregate"])
    ap.add_argument("--config"); ap.add_argument("--dynamics")
    ap.add_argument("--v2", action="store_true", help="original / fix_v1 / fix_v2 into simulation-results/tree2-v2-reverse-spin-validation")
    ap.add_argument("--pathfix", action="store_true", help="fix_v2 vs fix_v2 + Tree1 route-direction patch into simulation-results/tree1-route-direction-validation")
    ap.add_argument("--out", type=Path, help="write to this folder instead (use to re-run a historical mode without touching its results)")
    ap.add_argument("--feedback", action="store_true", help="direction lock without vs with the Tree1 heading-feedback supervisor into simulation-results/tree1-heading-feedback-validation")
    a = ap.parse_args()
    global OUT, BUILD, CONTROLLERS, CONTROLLER_PROPS
    if a.v2:
        OUT = ROOT / "simulation-results/tree2-v2-reverse-spin-validation"
        BUILD = ROOT / "build-host/tree2-v2-validation/sketch"
        CONTROLLERS = V2_CONTROLLERS
    if a.pathfix:
        OUT = ROOT / "simulation-results/tree1-route-direction-validation"
        BUILD = ROOT / "build-host/tree1-route-direction-validation/sketch"
        CONTROLLERS = PATHFIX_CONTROLLERS
        CONTROLLER_PROPS = {"fix_v2": {"tree1.keepRouteDirection": "false", "tree1.feedback": "false"},
                            "fix_v2_path": {"tree1.keepRouteDirection": "true", "tree1.feedback": "false"}}
    if a.feedback:
        OUT = ROOT / "simulation-results/tree1-heading-feedback-validation"
        BUILD = ROOT / "build-host/tree1-heading-feedback-validation/sketch"
        CONTROLLERS = FEEDBACK_CONTROLLERS
        CONTROLLER_PROPS = {"fix_v2_path": {"tree1.keepRouteDirection": "true", "tree1.feedback": "false"},
                            "fix_v2_path_fb": {"tree1.keepRouteDirection": "true", "tree1.feedback": "true"}}
    if a.out:
        OUT = a.out
    OUT.mkdir(parents=True, exist_ok=True)
    {"build": lambda: build(), "equivalence": equivalence, "rollouts": lambda: rollouts(a),
     "metrics": lambda: metrics(a), "aggregate": lambda: aggregate(a)}[a.phase]()


if __name__ == "__main__":
    main()
