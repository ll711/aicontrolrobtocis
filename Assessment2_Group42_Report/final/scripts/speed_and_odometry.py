"""Independent checks of the twin's motor and odometry models on 25-26 Nov logs.
usage: python speed_and_odometry.py <seven_route_logs_dir> <tree2_physical_runs_dir> <out_dir>"""
import csv, math, json, sys, os, statistics as st
L7,P25,OUT=sys.argv[1:4]
MM=2*math.pi*16/358.3
def rows(f): return list(csv.DictReader(open(f,encoding='utf-8-sig')))
def seg(rs,t0,t1): 
    out=[];started=False
    for r in rs:
        t=int(float(r['t_ms']))
        if t0<=t<=t1: out.append(r); started=True
        elif started: break
    return out
def cal(p,left,mode):
    g,b,lo,hi=((3.8411934515949979,-29.623763378566704,22,41) if left else (3.6021909445710736,-23.596223709593474,25,41))
    if mode=='ideal': return 1.25*p
    if mode=='affine': return g*p+b
    if p<0: return 1.25*p
    if p>hi: return p*(g*hi+b)/hi
    if p<lo: return p*(g*lo+b)/lo
    return g*p+b
def steady(rs, skip_ms=500, want=None):
    """per-wheel speeds over consecutive samples with constant command, after skip_ms of that command"""
    out={'L':[],'R':[],'pL':[],'pR':[]}
    t_cmd=None; last=None
    for a,b in zip(rs,rs[1:]):
        pa=(int(float(a['left_pwm'])),int(float(a['right_pwm'])))
        ta,tb=int(float(a['t_ms'])),int(float(b['t_ms']))
        if want and not want(pa): t_cmd=None; continue
        if t_cmd is None: t_cmd=ta
        if ta-t_cmd<skip_ms or tb<=ta: continue
        dt=(tb-ta)/1000
        out['L'].append((int(b['encoder_left'])-int(a['encoder_left']))*MM/dt)
        out['R'].append((int(b['encoder_right'])-int(a['encoder_right']))*MM/dt)
        out['pL'].append(pa[0]); out['pR'].append(pa[1])
    return out
res={}
# 26 Nov straight: commands 44..46 forward
s=seg(rows(os.path.join(L7,'physical-straight.csv')),456411,458535)
o=steady(s,500,lambda p:p[0]>0 and p[1]>0)
# 26 Nov reverse
r=seg(rows(os.path.join(L7,'physical- reverse.csv')),3881,6909)
orv=steady(r,500,lambda p:p[0]<0 and p[1]<0)
# 25 Nov stall runs straight approach (first 0.70 s, command ~80)
A=rows(os.path.join(P25,'physical-1795627750891.csv')); B=rows(os.path.join(P25,'physical-1795627938649.csv'))
def approach(rs,t0):
    a=[x for x in rs if t0<=int(float(x['t_ms']))<=t0+700]
    return steady(a,200,lambda p:p[0]>50 and p[1]>50)
oa=approach(A,30539); ob=approach(B,26953)
def summ(o):
    d={}
    for w,left in (('L',True),('R',False)):
        v=st.median(o[w]); p=st.median(o['p'+w])
        d[w]=dict(n=len(o[w]),median_pwm=p,measured_mm_s=round(v,1),
                  ideal=round(cal(p,left,'ideal'),1),deployed=round(cal(p,left,'deployed'),1),affine=round(cal(p,left,'affine'),1))
    return d
res['straight_26nov']=summ(o); res['reverse_26nov']=summ(orv)
res['stallA_approach_25nov']=summ(oa); res['stallB_approach_25nov']=summ(ob)
# odometry geometry: integrate encoder counts with default vs individual geometry
def integ(rs,r_mm,b_mm,yaw0):
    k=2*math.pi*r_mm/358.3; yaw=yaw0
    for a,b in zip(rs,rs[1:]):
        dl=(int(b['encoder_left'])-int(a['encoder_left']))*k; dr=(int(b['encoder_right'])-int(a['encoder_right']))*k
        yaw+=(dr-dl)/b_mm
    return yaw
SEL={'closed_square':('physical-closed-square.csv',(66406,77395),'run-closed-square.csv',(5040,24240)),
     's_curve':('physical-s_curve.csv',(581159,591636),'run-s_curve.csv',(105990,120590)),
     'left_angle':('physical-left_angle.csv',(141255,146091),'run-left_angle.csv',(140160,147460)),
     'rotate_start':('physical-rotate_start.csv',(201679,204701),'run- rotate_start.csv',(67160,74610))}
wrap=lambda a:(a+180)%360-180
od={}
for k,(pf,pw,sf,sw) in SEL.items():
    p=seg(rows(os.path.join(L7,pf)),pw[0],pw[1]+750); sm=seg(rows(os.path.join(L7,sf)),sw[0],sw[1]+750)
    y0=float(p[0]['yaw_rad']); ys=math.degrees(float(sm[-1]['yaw_rad']))
    onboard=math.degrees(float(p[-1]['yaw_rad']))
    dflt=math.degrees(integ(p,16.0,90.0,y0)); calb=math.degrees(integ(p,16.85,86.89,y0))
    od[k]=dict(onboard_end=round(onboard,2),recomputed_default=round(dflt,2),recomputed_individual=round(calb,2),
               diff_onboard_vs_sim=round(wrap(onboard-ys),2),diff_individual_vs_sim=round(wrap(calb-ys),2))
res['odometry_geometry']=od
json.dump(res,open(os.path.join(OUT,'speed_odometry_checks.json'),'w'),indent=1)
print(json.dumps(res,indent=1))
