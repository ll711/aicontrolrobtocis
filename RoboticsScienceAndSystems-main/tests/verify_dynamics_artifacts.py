"""Validate the complete retained experiments and fixed-base gain invariant."""
import ast,csv,hashlib,json,math,os,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'simulation-results/dynamics-calibration'
sys.path.insert(0,str(ROOT/'tools'))
from analyze_motor_dynamics import save_json
report=json.loads((OUT/'closed_loop_results.json').read_text())
checked=failed=samples=0
for mode,groups in report['results'].items():
    assert len(groups)==39
    for policy,g in groups.items():
        assert len(g['routes'])==17
        folder=OUT/'rollouts'/mode/policy
        ends={}
        with (folder/'routes.csv').open(newline='') as f:
            for row in csv.DictReader(f):ends[row['scenario']]=(float(row['x_mm']),float(row['y_mm']))
        for name,m in g['routes'].items():
            previous=None;last=None;rows=0
            with (folder/(name+'.csv')).open(newline='') as f:
                for row in csv.DictReader(f):
                    t=float(row['t_ms'])
                    if previous is None:assert t==0
                    else:assert abs(t-previous-50)<1e-8,(mode,policy,name,'period')
                    for key in ('left_pwm','right_pwm'):assert abs(float(row[key]))<=100
                    for key in ('x_mm','y_mm','yaw','signed_cross_mm'):assert math.isfinite(float(row[key]))
                    previous=t;last=row;rows+=1
            assert abs(previous/1000-m['seconds'])<1e-9
            err=math.hypot(float(last['x_mm'])-ends[name][0],float(last['y_mm'])-ends[name][1])
            assert abs(err-m['goal_error_mm'])<2e-8,(mode,policy,name,'endpoint')
            assert bool(m['success'])==bool(m['terminal'] and m['goal_error_mm']<=5 and m['reason']!='timeout')
            checked+=1;failed+=int(not m['success']);samples+=rows
assert checked==1326 and failed==488
resources=ROOT/'.tools/processing4/Processing/app/resources';build=ROOT/'build-host/dynamics-calibration/sketch'
cp=os.pathsep.join([str(build),str(resources/'core/library/*'),str(resources/'modes/java/libraries/net/library/*')])
records=[]
for angle in (-75,-45,-5,-.36,0,.36,5,45,75):
    for gain in (1,1.5,2,3,4):records.append(f'31 {gain} 0 0 {math.radians(angle):.17g} 0 0 .4 .4')
p=subprocess.run([str(resources/'jdk/bin/java.exe'),'-cp',cp,'ExperimentalPolicyParity',str(OUT/'unchanged_measured_leaves.csv')],input='\n'.join(records)+'\n',capture_output=True,text=True,check=True)
values=[list(map(int,row.split())) for row in p.stdout.splitlines()]
max_spread=0
for i in range(0,len(values),5):
    means=[sum(v)/2 for v in values[i:i+5]];spread=max(means)-min(means);max_spread=max(max_spread,spread)
    assert spread<=.5,'Gain changed mean PWM beyond integer rounding'
md=(ROOT/'docs/TREE2_DYNAMICS_CALIBRATION_AND_CONTROL_ANALYSIS.md').read_text(encoding='utf-8')
assert not any(ord(c)<32 and c not in '\r\n\t' for c in md)
for p in (ROOT/'tools').glob('*.py'):ast.parse(p.read_text(encoding='utf-8-sig'))
for p in (ROOT/'tests').glob('*.py'):ast.parse(p.read_text(encoding='utf-8-sig'))
result=dict(passed=True,closed_loop_trajectories_checked=checked,failures_retained=failed,control_period_samples_checked=samples,strict_goal_mm=5,
            fixed_angle_gain_pwm_cases=len(values),max_mean_pwm_spread_from_rounding=max_spread,report_control_characters=0,python_syntax_valid=True)
save_json(OUT/'final_validation.json',result)
print(json.dumps(result,indent=2))
