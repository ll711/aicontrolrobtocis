"""Bracket the unobserved low-PWM mapping with an explicit alternative.

The alternative uses the original ideal mapping only for 0<PWM<observed minimum.
It is an uncertainty experiment, NOT another measured calibration. It does not
change DigitalTwin defaults, source dynamics, or the hardware controller.
"""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
from run_processing_simulation_checks import ROOT
from run_tree2_dynamics_experiments import collect
sys.path.insert(0,str(ROOT/"tools"))
from analyze_motor_dynamics import save_json


def main():
    out=ROOT/"simulation-results/dynamics-calibration/low_pwm_sensitivity";out.mkdir(parents=True,exist_ok=True)
    build=ROOT/"build-host/dynamics-calibration/sketch";resources=ROOT/".tools/processing4/Processing/app/resources";jdk=resources/"jdk"
    cp=os.pathsep.join([str(build),str(resources/"core/library/*"),str(resources/"modes/java/libraries/net/library/*")])
    # An isolated test subclass reuses exactly the main harness. The generated
    # source is retained to make the single changed assumption inspectable.
    source=(ROOT/"tests/ProcessingDynamicsExperiments.java").read_text()
    source=source.replace("class ProcessingDynamicsExperiments", "class ProcessingLowPwmSensitivity")
    needle="        r.motors.setMode(dynamics);"
    if source.count(needle)!=1:raise ValueError("Harness changed; inspect sensitivity injection")
    replacement='''        r.motors=app.new MotorsModel_c() {
          @Override public void update() {
            super.update();
            if(Boolean.getBoolean("test.lowPwmIdeal")) {
              if(left.pwm>0 && left.pwm<MotorCalibration.LEFT[2])left.update(maximumWheelSpeedMmPerMs);
              if(right.pwm>0 && right.pwm<MotorCalibration.RIGHT[2])right.update(maximumWheelSpeedMmPerMs);
            }
          }
        };
        r.motors.setMode(dynamics);'''
    source=source.replace(needle,replacement)
    path=out/"ProcessingLowPwmSensitivity.java";path.write_text(source)
    subprocess.run([str(jdk/"bin/javac.exe"),"-cp",cp,"-d",str(build),str(path)],check=True)
    groups=[dict(name="legacy",kind="legacy",mask=0,gain=1),dict(name="deployed",kind="deployed",mask=31,gain=1),
            dict(name="gain1p5",kind="factorial",mask=31,gain=1.5),dict(name="gain3",kind="factorial",mask=31,gain=3)]
    results={}
    for rule in ("bridge","ideal_low"):
        results[rule]={}
        for g in groups:
            folder=out/rule/g["name"];folder.mkdir(parents=True,exist_ok=True)
            cmd=[str(jdk/"bin/java.exe"),"-Dtree2.legacy="+str(g["kind"]=="legacy").lower(),
                 "-Dtest.lowPwmIdeal="+str(rule=="ideal_low").lower(),"-cp",cp,"ProcessingLowPwmSensitivity",
                 g["kind"],"calibrated",str(g["mask"]),str(g["gain"]),str(folder),
                 str(out.parent/"unchanged_measured_leaves.csv")]
            with (out/(rule+"-"+g["name"]+".log")).open("w") as log:
                p=subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT)
            if p.returncode not in (0,2):raise RuntimeError("sensitivity harness failed")
            results[rule][g["name"]]=collect(folder,dict(**g,harness_exit=p.returncode))
            if rule=="bridge":
                for trace in folder.glob("*.csv"):
                    if trace.name in ("summary.csv","routes.csv"):continue
                    reference=out.parent/"rollouts/calibrated"/g["name"]/trace.name
                    if trace.read_bytes()!=reference.read_bytes():raise AssertionError("Sensitivity bridge control diverged "+str(trace))
            v=results[rule][g["name"]]
            print(rule,g["name"],v["standard_passed"],v["all_passed"],flush=True)
    save_json(out/"sensitivity.json",dict(note="Only unobserved low-PWM rule is changed. Both alternatives are assumptions, not measured identification.",
              source_sha256=hashlib.sha256(source.encode()).hexdigest(),bridge_control="all 68 complete traces equal primary calibrated rollouts",
              results=results))


if __name__=="__main__":main()
