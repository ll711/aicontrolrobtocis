"""Identical-PWM comparisons and replay of eight held-out acquisition trials."""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import numpy as np
import pandas as pd
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
from analyze_motor_dynamics import read_raw,save_json


def main():
    out=ROOT/"simulation-results/dynamics-calibration/open_loop";out.mkdir(parents=True,exist_ok=True)
    build=ROOT/"build-host/dynamics-calibration/sketch"
    resources=ROOT/".tools/processing4/Processing/app/resources";jdk=resources/"jdk"
    cp=os.pathsep.join([str(build),str(resources/"core/library/*"),str(resources/"modes/java/libraries/net/library/*")])
    subprocess.run([str(jdk/"bin/javac.exe"),"-cp",cp,"-d",str(build),str(ROOT/"tests/ProcessingMotorReplay.java")],check=True)
    inputs={}
    # Constant commands strictly inside the densely observed positive domain.
    for left,right in [(30,30),(22,35),(35,25)]:
        name=f"constant_{left}_{right}"
        path=out/(name+"_commands.csv")
        pd.DataFrame([[0,left,right,0],[2000,left,right,0]],columns=["t_ms","left_pwm","right_pwm","yaw"]).to_csv(path,index=False)
        inputs[name]=(path,None)
    frame,_,_=read_raw()
    for session,g in frame[frame.split.eq("test") & frame.trial.eq(1)].groupby("session"):
        begin=g[g.phase.eq("STRAIGHT")].timestamp_ms.iloc[0]
        ending=g[g.phase.isin(["WAIT","DONE"])].timestamp_ms.iloc[0]
        g=g[g.timestamp_ms.between(begin,ending)].copy()
        g["t_ms"]=g.timestamp_ms-begin
        g["x_mm"]-=g.x_mm.iloc[0];g["y_mm"]-=g.y_mm.iloc[0]
        g.to_csv(out/(session+"_observed.csv"),index=False)
        schedule=g[["t_ms","left_pwm","right_pwm","theta_rad"]].rename(columns={"theta_rad":"yaw"})
        path=out/(session+"_commands.csv");schedule.to_csv(path,index=False)
        inputs[session]=(path,g)
    reports={}
    for name,(commands,observed) in inputs.items():
        reports[name]={}
        for mode in ("ideal","calibrated"):
            dest=out/(name+"_"+mode+".csv")
            subprocess.run([str(jdk/"bin/java.exe"),"-cp",cp,"ProcessingMotorReplay",str(commands),mode,str(dest)],check=True,capture_output=True)
            simulated=pd.read_csv(dest)
            end=simulated.iloc[-1]
            result=dict(duration_s=float(end.t_ms/1000),x_mm=float(end.x_mm),y_mm=float(end.y_mm),
                        delta_yaw_deg=float(math.degrees(end.yaw-simulated.yaw.iloc[0])),
                        mean_left_mm_s=float(simulated.left_mm_s.iloc[1:].mean()),mean_right_mm_s=float(simulated.right_mm_s.iloc[1:].mean()))
            if observed is not None:
                t=observed.t_ms.to_numpy();x=np.interp(t,simulated.t_ms,simulated.x_mm);y=np.interp(t,simulated.t_ms,simulated.y_mm)
                yaw=np.interp(t,simulated.t_ms,simulated.yaw)
                observed_yaw=observed.theta_rad.to_numpy()
                pos=np.hypot(x-observed.x_mm,y-observed.y_mm)
                error=yaw-observed_yaw
                result.update(encoder_odometry_position_rms_mm=float(np.sqrt(np.mean(pos**2))),
                              encoder_odometry_final_position_error_mm=float(pos.iloc[-1]),
                              encoder_odometry_yaw_rms_deg=float(np.degrees(np.sqrt(np.mean(error**2)))),
                              encoder_odometry_final_yaw_error_deg=float(np.degrees(error[-1])))
            reports[name][mode]=result
    save_json(out/"open_loop_report.json",dict(note="Simulations compared with held-out recorded acquisition encoder odometry; not independent physical validation. PWM updates quantized to next 10 ms tick, <10 ms alignment uncertainty; no lag/coasting model.",cases=reports))
    print(json.dumps(reports,indent=2))


if __name__=="__main__":main()
