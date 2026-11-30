"""Physical vs open-loop replay (same logged PWM, zero-order hold, 10 ms physics).
Heading compared = firmware odometry yaw (physical) vs model odometry yaw.
Both use r=16 mm, track 90 mm, so differences come from the PWM->wheel-speed model.
Windows (t from START): turn = 0.75-1.20 s (ROTATE entry to physical stall onset+50 ms);
stall = after physical stall onset. Wheel speeds in mm/s."""
import pandas as pd, numpy as np, json
MM=2*np.pi*16/358.3
res={}
onset={'1795627750891':1.15,'1795627938649':1.156}
for rid in onset:
    phys=pd.read_csv(f'repo/hardware_tests/tree2_physical_runs/physical-{rid}.csv')
    t0=phys[phys.signal==1].t_ms.iloc[0]
    for m in ['ideal','calibrated','deadzone']:
        r=pd.read_csv(f'repo/simulation-results/tree2-stall-fix/physical/open_loop_replay/physical-{rid}_{m}.csv')
        r['t']=(r.t_ms-t0)/1000
        r['phys_yaw']=np.degrees(r.logged_yaw_rad); r['model_yaw']=np.degrees(r.model_yaw_rad)
        e=r.model_yaw-r.phys_yaw
        st=r[r.t>onset[rid]+0.05]
        rot=r[(r.left_pwm==-r.right_pwm)&(r.left_pwm.abs()>=45)]
        res[f'{rid}_{m}']={
          'final_model_yaw_deg':round(float(r.model_yaw.iloc[-1]),1),
          'final_phys_yaw_deg':round(float(r.phys_yaw.iloc[-1]),2),
          'final_error_deg':round(float(e.iloc[-1]),1),
          'yaw_error_at_stall_onset_deg':round(float(e[r.t<=onset[rid]+1e-6].iloc[-1]),1),
          'rmse_0_to_onset_deg':round(float(np.sqrt((e[r.t<=onset[rid]+1e-6]**2).mean())),2),
          'model_wheel_speed_in_stall_LR_mm_s':[round(float(st.model_left_mm_s.median()),1),round(float(st.model_right_mm_s.median()),1)],
          'model_wheel_speed_in_rotate_LR_mm_s':[round(float(rot.model_left_mm_s.median()),1),round(float(rot.model_right_mm_s.median()),1)],
          'n_samples':int(len(r)),'replay_t_end_s':round(float(r.t.iloc[-1]),3)}
    # physical rotate wheel speeds (increments over the 3 fully-inside rotate intervals)
    d=phys.copy(); d['dl']=d.encoder_left.diff(); d['dr']=d.encoder_right.diff()
    s=d[d.signal==1].copy(); s['t']=(s.t_ms-t0)/1000
    rr=s[(s.t>=0.85)&(s.t<=0.96)]  # increments ending inside ROTATE command window
    res[f'{rid}_physical_rotate_LR_mm_s']=[round(float(rr.dl.mean()*MM/0.05),1),round(float(rr.dr.mean()*MM/0.05),1)]
for k,v in res.items(): print(k,v)
json.dump(res,open('recomputed_replay_metrics.json','w'),indent=2)
