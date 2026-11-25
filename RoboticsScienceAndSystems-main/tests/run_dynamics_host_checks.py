"""Independent host builds without first_tree; original tree-reference test is skipped.

Builds the real firmware adapters and simulator-only experimental C++ mirror.
Never bypasses application-control policy if Windows declines an executable.
"""
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
from analyze_motor_dynamics import save_json


def run(command,log,**kwargs):
    result=subprocess.run(command,cwd=ROOT,text=True,capture_output=True,**kwargs)
    log.write("COMMAND "+subprocess.list2cmdline([str(c) for c in command])+"\n"+result.stdout+result.stderr+"\nEXIT "+str(result.returncode)+"\n")
    log.flush()
    if result.returncode:raise RuntimeError("Command failed: "+str(command[0])+" (see host-checks.log)")
    return result


def main():
    out=ROOT/"simulation-results/dynamics-calibration";build=ROOT/"build-host/dynamics-calibration/host";build.mkdir(parents=True,exist_ok=True)
    sketch=ROOT/"build-host/dynamics-calibration/sketch";resources=ROOT/".tools/processing4/Processing/app/resources";jdk=resources/"jdk"
    cp=os.pathsep.join([str(sketch),str(resources/"core/library/*"),str(resources/"modes/java/libraries/net/library/*")])
    vc=Path("C:/Program Files/Microsoft Visual Studio/18/Community/VC/Auxiliary/Build/vcvars64.bat")
    report=dict(first_tree_independent_reference="SKIPPED: external checkout missing; no fabricated replacement",builds={},checks={})
    with (out/"logs/host-checks.log").open("w",encoding="utf-8") as log:
        try:
            run([str(jdk/"bin/javac.exe"),"-cp",cp,"-d",str(sketch),str(ROOT/"tests/ExperimentalPolicyParity.java")],log)
            targets={
                "experiment":("tests/experimental_policy_parity.cpp",0),
                "parity_measured":("tests/processing_parity.cpp StampC3_Template/Tree1PathController.cpp StampC3_Template/Tree2MotorController.cpp",0),
                "parity_legacy":("tests/processing_parity.cpp StampC3_Template/Tree1PathController.cpp StampC3_Template/Tree2MotorController.cpp",1),
                "cycles_measured":("tests/controller_cycle_tests.cpp StampC3_Template/Tree1PathController.cpp StampC3_Template/Tree2MotorController.cpp StampC3_Template/RouteCommandParser.cpp StampC3_Template/OdometryModel.cpp StampC3_Template/TaskTimer.cpp",0),
                "cycles_legacy":("tests/controller_cycle_tests.cpp StampC3_Template/Tree1PathController.cpp StampC3_Template/Tree2MotorController.cpp StampC3_Template/RouteCommandParser.cpp StampC3_Template/OdometryModel.cpp StampC3_Template/TaskTimer.cpp",1),
                "routes":("tests/route_command_tests.cpp StampC3_Template/Tree1PathController.cpp StampC3_Template/RouteCommandParser.cpp",0)}
            for name,(sources,legacy) in targets.items():
                target=build/name;target.mkdir(exist_ok=True)
                batch=target/"build.cmd"
                batch.write_text('@echo off\ncall "'+str(vc)+'" >nul\nif errorlevel 1 exit /b %errorlevel%\ncl /nologo /std:c++17 /O2 /EHsc /I StampC3_Template /I tests/arduino_stubs /DTREE2_USE_LEGACY='+str(legacy)+' '+sources+' /Fe:"'+(target/name).as_posix()+'.exe" /Fo:"'+target.as_posix()+'/"\nexit /b %errorlevel%\n')
                run(["cmd.exe","/d","/c",str(batch)],log)
                exe=target/(name+".exe")
                report["builds"][name]=dict(passed=True,exe_sha256=hashlib.sha256(exe.read_bytes()).hexdigest())
            for name in ("cycles_measured","cycles_legacy","routes"):
                r=run([str(build/name/(name+".exe"))],log);report["checks"][name]=dict(passed=True,stdout=r.stdout.strip())
            for label,legacy in (("measured",False),("legacy",True)):
                dest=out/("java_cpp_"+label+".json")
                command=[sys.executable,str(ROOT/"tests/check_processing_parity.py"),"--build-dir",str(sketch),"--java-home",str(jdk),"--cpp-exe",str(build/("parity_"+label)/("parity_"+label+".exe")),"--report",str(dest)]
                if legacy:command.append("--legacy")
                run(command,log);report["checks"]["java_cpp_"+label]=json.loads(dest.read_text())
            leaf=np.loadtxt(out/"unchanged_measured_leaves.csv",delimiter=",",dtype=np.float32)
            angles=list(np.linspace(-math.pi,math.pi,73))
            for x in list(leaf[:-1,0])+list(leaf[:,1])+[np.float32(.00628318531),np.float32(-.00628318531)]:
                angles.extend([float(np.nextafter(x,np.float32(-np.inf))),float(x),float(np.nextafter(x,np.float32(np.inf)))])
            records=[]
            for mask in range(32):
                for angle in angles:
                    for pl,pr in ((0,0),(-100,100),(100,-100)):
                        records.append(f"{mask} 1 0 0 {angle:.17g} {pl} {pr} .4 .4")
            for gain in (1,1.5,2,3,4):
                for angle in angles:
                    for action in range(4):
                        records.append(f"31 {gain} 0 {action} {angle:.17g} -35 35 .008 .008")
            for angle in (-75,75):
                for history in range(-200,201):
                    pl=max(-100,min(100,-history//2));pr=pl+history
                    records.append(f"31 3 0 0 {math.radians(angle):.17g} {pl} {pr} .4 .4")
            for angle in angles:records.append(f"0 1 1 0 {angle:.17g} 0 0 .4 .4")
            payload="\n".join(records)+"\n";(out/"experimental_parity_inputs.txt").write_text(payload)
            ja=run([str(jdk/"bin/java.exe"),"-cp",cp,"ExperimentalPolicyParity",str(out/"unchanged_measured_leaves.csv")],log,input=payload).stdout
            cc=run([str(build/"experiment/experiment.exe")],log,input=payload).stdout
            actual=np.fromstring(ja,sep=" ").reshape(-1,2);expected=np.fromstring(cc,sep=" ").reshape(-1,2)
            if len(actual)!=len(records) or not np.array_equal(actual,expected):raise AssertionError("experimental integer PWM mismatch")
            # Last 802 history probes must keep correct steering at both +/-75.
            signs=actual[-len(angles)-802:-len(angles),1]-actual[-len(angles)-802:-len(angles),0]
            if not ((signs[:401]>=0).all() and (signs[401:]<=0).all()):raise AssertionError("75 degree history sign failure")
            report["checks"]["experimental_java_cpp"]=dict(passed=True,cases=len(records),integer_pwm_mismatches=0,history_75_cases=802,history_75_wrong_sign=0)
            logic=run([sys.executable,str(ROOT/"tests/run_processing_logic_checks.py"),"--java-home",str(jdk)],log)
            report["checks"]["processing_logic"]=dict(passed=True,stdout=logic.stdout.strip())
        except (Exception,OSError) as exc:
            report["failure"]=str(exc);save_json(out/"host_checks.json",report);raise
    save_json(out/"host_checks.json",report);print(json.dumps(report,indent=2))


if __name__=="__main__":main()
