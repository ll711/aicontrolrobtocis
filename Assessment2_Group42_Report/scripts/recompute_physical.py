"""Independent recomputation of the two Tree2 stall runs from raw telemetry.
Definitions (stated in the report):
  t0           = first row with signal==1 (START)
  ROTATE rows  = rows with left_pwm == -right_pwm and |pwm| in {45, 60}
  stall onset  = time of the last row (while signal==1) in which either encoder count changed
  stall length = (last row with signal==1) - (stall onset)  [both counts constant throughout]
  mm/count     = 2*pi*16/358.3 (nominal firmware geometry, uncalibrated)
"""
import pandas as pd, numpy as np, json, sys
MM = 2*np.pi*16/358.3
out={}
for rid,label in [('1795627750891','Run A (fwd 80 / rot 45)'),('1795627938649','Run B (fwd 80 / rot 60)')]:
    d=pd.read_csv(f'repo/hardware_tests/tree2_physical_runs/physical-{rid}.csv')
    d['dl']=d.encoder_left.diff(); d['dr']=d.encoder_right.diff()
    s=d[d.signal==1].copy()
    t0=s.t_ms.iloc[0]; s['t']=(s.t_ms-t0)/1000
    rot=s[(s.left_pwm==-s.right_pwm)&(s.left_pwm.abs().isin([45,60]))]
    i_rot0, i_rot1 = rot.index[0], rot.index[-1]
    after=s.loc[i_rot1+1:]
    moving=s[(s.dl!=0)|(s.dr!=0)]
    i_last=moving.index[-1]
    t_onset=s.loc[i_last,'t']; t_end=s.t.iloc[-1]
    stall=s.loc[i_last+1:]
    # straight phase: before first rotate, rows with both pwm>60
    st=s.loc[:i_rot0-1]; st=st[(st.left_pwm>60)&(st.right_pwm>60)]
    v=((st.dl+st.dr)/2*MM/0.05)
    yaw=np.degrees(s.yaw_rad)
    r={
     'label':label,'file':f'physical-{rid}.csv','t0_ms':int(t0),
     'rows_signal1':int(len(s)),
     'straight_mean_cmd_LR':[round(st.left_pwm.mean(),1),round(st.right_pwm.mean(),1)],
     'straight_speed_median_mm_s':round(float(v.median()),1),
     'rotate_cmd':[int(rot.left_pwm.iloc[0]),int(rot.right_pwm.iloc[0])],'rotate_rows':int(len(rot)),
     'rotate_start_s':round(float(rot.t.iloc[0]),3),'rotate_end_s':round(float(rot.t.iloc[-1]),3),
     'yaw_at_rotate_start_deg':round(float(yaw.loc[i_rot0-1]),2),'yaw_at_rotate_last_row_deg':round(float(yaw.loc[i_rot1]),2),
     'first_cmd_after_rotate':[int(after.left_pwm.iloc[0]),int(after.right_pwm.iloc[0])],
     'dominant_low_cmd':list(map(int,after.groupby(['left_pwm','right_pwm']).size().idxmax())),
     'dominant_low_cmd_rows':int(after.groupby(['left_pwm','right_pwm']).size().max()),
     'post_rotate_counts_until_stall_LR':[int(s.loc[i_rot1+1:i_last,'dl'].sum()),int(s.loc[i_rot1+1:i_last,'dr'].sum())],
     'stall_onset_s':round(float(t_onset),3),'stall_rows':int(len(stall)),
     'stall_duration_s':round(float(t_end-t_onset),3),
     'stall_cmd_set':sorted({(int(a),int(b)) for a,b in zip(stall.left_pwm,stall.right_pwm)}),
     'yaw_at_stall_deg':round(float(yaw.loc[i_last]),2),'final_yaw_deg':round(float(yaw.iloc[-1]),2),
     'yaw_change_during_stall_deg':round(float(yaw.iloc[-1]-yaw.loc[i_last]),3),
    }
    out[rid]=r
    print(json.dumps(r,indent=1,default=str))
json.dump(out,open('recomputed_physical_metrics.json','w'),indent=2,default=str)
