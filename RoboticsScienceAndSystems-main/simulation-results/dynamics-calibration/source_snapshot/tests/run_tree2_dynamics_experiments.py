"""Reproduce static motor identification, 2^5 policy ablations and gain trials.

Real Processing 4 PDE classes, unchanged Tree1, 10 ms physics, 50 ms control,
300 s timeout, exact original 5 mm endpoint. Failures are data, not exceptions.
All outputs are separate from earlier reports and default firmware artifacts.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

import pandas as pd

from run_processing_simulation_checks import ROOT, compile_processing_tests
sys.path.insert(0,str(ROOT/"tools"))
from analyze_motor_dynamics import save_json
from tree2_dynamics_metrics import metrics


def collect(folder,group):
    routes=pd.read_csv(folder/"routes.csv")
    summaries=pd.read_csv(folder/"summary.csv")
    results={}
    for row in summaries.to_dict("records"):
        name=row.pop("scenario")
        route=routes[routes.scenario.eq(name)][["x_mm","y_mm"]].to_numpy()
        trace=pd.read_csv(folder/(name+".csv"))
        derived,enriched=metrics(trace,route)
        # One CSV per trace retains sign and reference segment, including failures.
        enriched.to_csv(folder/(name+".csv"),index=False,float_format="%.9f")
        results[name]=dict(**row,**derived)
    return dict(**group,standard_passed=sum(bool(results[k]["success"]) for k in results if k in (
        "straight","right_angle","closed_square","s_curve","crossing","reverse","rotate_start","duplicates")),
                all_passed=sum(bool(r["success"]) for r in results.values()),routes=results)


def baseline_equivalence(results):
    """Require default ideal rollouts to reproduce the pre-existing trajectories.

    New trace has initial state + additional columns; compare shared numerical
    samples and controls, rather than CSV formatting or old 5.1 mm scoring.
    """
    report={}
    for label,folder in (("deployed","measured-tree2"),("legacy","legacy-tree2")):
        comparisons={}
        for name in ("straight","right_angle","closed_square","s_curve","crossing","reverse","rotate_start","duplicates"):
            old_path=ROOT/"simulation-results"/folder/(name+".csv")
            new_path=results/"ideal"/label/(name+".csv")
            old=pd.read_csv(old_path);new=pd.read_csv(new_path);new=new[new.t_ms.gt(0)].reset_index(drop=True)
            cols=["t_ms","x_mm","y_mm","yaw","left_pwm","right_pwm","progress"]
            if len(old)!=len(new) or (old.action!=new.action).any():raise AssertionError("Baseline changed "+label+name)
            error=float((old[cols]-new[cols]).abs().max().max())
            if error>1e-8:raise AssertionError("Baseline drift "+label+name+str(error))
            comparisons[name]=dict(rows=len(old),max_numeric_difference=error,discrete_equal=True)
        report[label]=comparisons
    return report


def analyze_existing(out):
    """Update metric definitions without rerunning unchanged physics/control."""
    report=json.loads((out/"closed_loop_results.json").read_text())
    rows=[]
    for mode,groups in report["results"].items():
        for name,group in list(groups.items()):
            info={k:group[k] for k in ("name","kind","mask","gain","harness_exit")}
            result=collect(out/"rollouts"/mode/name,info);groups[name]=result
            for route,m in result["routes"].items():
                rows.append(dict(dynamics=mode,policy=name,mask=info["mask"],gain=info["gain"],scenario=route,
                                 **{k:v for k,v in m.items() if k!="corners"}))
    report["analysis_source_sha256"]={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()
                                      for p in (ROOT/"tools/tree2_dynamics_metrics.py",Path(__file__))}
    report["original_baseline_equivalence"]=baseline_equivalence(out/"rollouts")
    save_json(out/"closed_loop_results.json",report)
    pd.DataFrame(rows).to_csv(out/"route_metrics.csv",index=False)
    print("Recomputed signed/censored metrics for",len(rows),"complete existing traces")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--processing-root",type=Path,default=ROOT/".tools/processing4/Processing")
    parser.add_argument("--output",type=Path,default=ROOT/"simulation-results/dynamics-calibration")
    parser.add_argument("--skip-identification",action="store_true")
    parser.add_argument("--reuse-build",action="store_true",help="Only when current source hashes match the saved build")
    parser.add_argument("--analyze-only",action="store_true",help="Recompute metrics from full saved trajectories")
    parser.add_argument("--masks",type=int,nargs="*",default=list(range(32)))
    parser.add_argument("--gains",type=float,nargs="*",default=[1.5,2,3,4])
    args=parser.parse_args();out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    if args.analyze_only:
        analyze_existing(out);return
    logs=out/"logs";logs.mkdir(exist_ok=True)
    if not args.skip_identification:
        with (logs/"identification.log").open("w",encoding="utf-8") as log:
            subprocess.run([sys.executable,str(ROOT/"tools/analyze_motor_dynamics.py"),"--output",str(out/"identification")],stdout=log,stderr=subprocess.STDOUT,check=True)
    sources=[*sorted((ROOT/"DigitalTwin").glob("*.pde")),*sorted((ROOT/"DigitalTwin").glob("*.java")),
             ROOT/"tests/ProcessingDynamicsExperiments.java",ROOT/"tests/ProcessingControlTests.java",
             ROOT/"tests/ProcessingSimulationTests.java",Path(__file__),ROOT/"tools/tree2_dynamics_metrics.py"]
    hashes={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    build=ROOT/"build-host/dynamics-calibration/sketch"
    previous=out/"build_source_sha256.json"
    if args.reuse_build:
        if not previous.exists() or json.loads(previous.read_text())!=hashes:raise RuntimeError("Source changed; rebuild required")
        resources=args.processing_root.resolve()/"app/resources";jdk=resources/"jdk"
        cp=os.pathsep.join([str(build),str(resources/"core/library/*"),str(resources/"modes/java/libraries/net/library/*")])
    else:
        if build.exists():
            # Processing rejects nonempty outputs unless --force is passed.
            # Keep previous builds instead of deleting them.
            build.rename(build.with_name("sketch-previous-"+str(time.time_ns())))
        jdk,cp=compile_processing_tests(args.processing_root.resolve(),build)
        subprocess.run([str(jdk/"bin/javac.exe"),"-cp",cp,"-d",str(build),
                        str(ROOT/"tests/ProcessingControlTests.java"),str(ROOT/"tests/ProcessingDynamicsExperiments.java")],check=True)
        save_json(previous,hashes)
    header=(ROOT/"StampC3_Template/Tree2MeasuredModel.h").read_text()
    leaves=re.findall(r"^    \{([^,]+)f, ([^,]+)f, ([^}]+)f\},$",header,re.MULTILINE)
    if len(leaves)!=12:raise AssertionError("Unexpected unchanged CART")
    leaf_path=out/"unchanged_measured_leaves.csv"
    leaf_path.write_text("\n".join(",".join(row) for row in leaves)+"\n")
    # bits: interpolation, zero anchor, 0.36 deg deadband, 90 PWM/rad
    # envelope, forwardSpeedScale. Zero anchoring is inactive without interpolation.
    groups=[dict(name="legacy",kind="legacy",mask=0,gain=1),dict(name="deployed",kind="deployed",mask=31,gain=1),
            dict(name="raw_cart",kind="raw",mask=0,gain=1)]
    groups += [dict(name=f"f{m:02d}",kind="factorial",mask=m,gain=1) for m in args.masks]
    groups += [dict(name="gain"+str(g).replace(".","p"),kind="factorial",mask=31,gain=g) for g in args.gains]
    results={};start=time.monotonic()
    for dynamics in ("ideal","calibrated"):
        results[dynamics]={}
        for g in groups:
            folder=out/"rollouts"/dynamics/g["name"];folder.mkdir(parents=True,exist_ok=True)
            cmd=[str(jdk/"bin/java.exe"),"-Dtree2.legacy="+str(g["kind"]=="legacy").lower(),"-cp",cp,
                 "ProcessingDynamicsExperiments",g["kind"],dynamics,str(g["mask"]),str(g["gain"]),str(folder),str(leaf_path)]
            with (logs/(dynamics+"-"+g["name"]+".log")).open("w",encoding="utf-8") as log:
                run=subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT)
            if run.returncode not in (0,2):raise RuntimeError("Harness error: "+str(folder))
            result=collect(folder,dict(**g,harness_exit=run.returncode))
            results[dynamics][g["name"]]=result
            print(dynamics,g["name"],f"standard {result['standard_passed']}/8; all {result['all_passed']}/17",flush=True)
    checks=baseline_equivalence(out/"rollouts")
    # Full experimental switches must numerically reproduce the deployed adapter.
    if 31 in args.masks:
        for mode in results:
            for route in results[mode]["deployed"]["routes"]:
                left=out/"rollouts"/mode/"deployed"/(route+".csv")
                right=out/"rollouts"/mode/"f31"/(route+".csv")
                if left.read_bytes()!=right.read_bytes():raise AssertionError("Factorial reference mismatch "+mode+route)
    rows=[]
    for mode,groups_result in results.items():
        for name,g in groups_result.items():
            for route,m in g["routes"].items():
                rows.append(dict(dynamics=mode,policy=name,mask=g["mask"],gain=g["gain"],scenario=route,
                                 **{k:v for k,v in m.items() if k!="corners"}))
    pd.DataFrame(rows).to_csv(out/"route_metrics.csv",index=False)
    report=dict(physics_step_ms=10,control_step_ms=50,timeout_s=300,goal_tolerance_mm=5,
                metric_definitions="tools/tree2_dynamics_metrics.py",mask_bits=["interpolation","zero_anchor","deadband","envelope","forwardSpeedScale"],
                factorial_zero_anchor_requires_interpolation=True,original_baseline_equivalence=checks,
                full_policy_parity="deployed vs f31 byte-identical complete traces in both dynamics",
                source_sha256=hashes,results=results,wall_seconds=time.monotonic()-start)
    save_json(out/"closed_loop_results.json",report)
    print("Saved",out/"closed_loop_results.json",flush=True)


if __name__=="__main__":main()
