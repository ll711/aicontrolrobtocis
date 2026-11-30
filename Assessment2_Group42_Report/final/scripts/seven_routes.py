import csv, math, json, sys, os
D=sys.argv[1]; OUT=sys.argv[2]
R=[("closed_square","run-closed-square.csv",(5040,24240),"physical-closed-square.csv",(66406,77395)),
   ("left_angle","run-left_angle.csv",(140160,147460),"physical-left_angle.csv",(141255,146091)),
   ("s_curve","run-s_curve.csv",(105990,120590),"physical-s_curve.csv",(581159,591636)),
   ("straight","run-straight.csv",(35920,38970),"physical-straight.csv",(456411,458535)),
   ("crossing","run-crossing.csv",(96680,115130),"physical-crossing.csv",(1240894,1251491)),
   ("reverse","run- reverse.csv",(40410,47260),"physical- reverse.csv",(3881,6909)),
   ("rotate_start","run- rotate_start.csv",(67160,74610),"physical-rotate_start.csv",(201679,204701))]
def load(f):
    return list(csv.DictReader(open(os.path.join(D,f),encoding='utf-8-sig')))
def win(rows,w):
    t0,t1=w; T=[int(float(r['t_ms'])) for r in rows]
    # include one frame before start, samples to t1+750
    i1=next(i for i,t in enumerate(T) if t0<=t<=t1)       # first active frame (logs may restart t_ms)
    i0=max(0,i1-1)                                          # plus one frame before
    j=i1
    while j+1<len(T) and t0<=T[j+1]<=t1+750: j+=1          # contiguous to t_end+0.75 s
    return rows[i0:j+1]
def wrap(a): return (a+180)%360-180
res=[];traj={}
for name,sf,sw,pf,pw in R:
    s=win(load(sf),sw); p=win(load(pf),pw)
    se,pe=s[-1],p[-1]
    gap=math.hypot(float(se['x_mm'])-float(pe['x_mm']),float(se['y_mm'])-float(pe['y_mm']))
    hs=math.degrees(float(se['yaw_rad'])); hp=math.degrees(float(pe['yaw_rad']))
    # sim reverse time: tree1_action==REVERSE within window, dt 10ms
    st=[r for r in s[1:] if int(float(r['t_ms']))<=sw[1]]
    rev=sum(1 for r in st if r['tree1_action']=='REVERSE')*0.01
    acts={}
    for r in st: acts[r['tree1_action']]=acts.get(r['tree1_action'],0)+1
    # physical sustained double-negative: both pwm<0 for >=0.20 s
    pt=[r for r in p[1:] if int(float(r['t_ms']))<=pw[1]]
    runs=[];cur=None
    for r in pt:
        neg=int(float(r['left_pwm']))<0 and int(float(r['right_pwm']))<0
        t=int(float(r['t_ms']))
        if neg: cur=cur or [t,t]; cur[1]=t
        elif cur: runs.append(cur);cur=None
    if cur: runs.append(cur)
    pneg=sum(b-a for a,b in runs if b-a>=200)/1000
    # sim double-negative pwm
    sneg=sum(1 for r in st if int(float(r['left_pwm']))<0 and int(float(r['right_pwm']))<0)*0.01
    # path length of each trajectory
    def plen(rows): return sum(math.hypot(float(b['x_mm'])-float(a['x_mm']),float(b['y_mm'])-float(a['y_mm'])) for a,b in zip(rows,rows[1:]))
    # median equal positive command
    res.append(dict(route=name,sim_s=(sw[1]-sw[0])/1000,real_s=(pw[1]-pw[0])/1000,end_gap_mm=round(gap,2),
        sim_end=(float(se['x_mm']),float(se['y_mm']),round(hs,2)),real_end=(float(pe['x_mm']),float(pe['y_mm']),round(hp,2)),
        heading_diff_deg=round(wrap(hp-hs),2),sim_reverse_s=round(rev,2),sim_both_neg_s=round(sneg,2),real_both_neg_ge0p2_s=round(pneg,3),
        sim_len=round(plen(st),1),real_len=round(plen(pt),1),sim_goal_mm=float(se['goal_mm']),sim_status=se['status'],actions=acts,
        sim_rows=len(s),real_rows=len(p)))
    traj[name]=dict(sim=[(float(r['x_mm']),float(r['y_mm'])) for r in s],real=[(float(r['x_mm']),float(r['y_mm'])) for r in p])
json.dump(res,open(OUT+'/seven_route_metrics.json','w'),indent=1)
json.dump(traj,open(OUT+'/seven_route_traj.json','w'))
for r in res: print({k:r[k] for k in ['route','sim_s','real_s','end_gap_mm','heading_diff_deg','sim_reverse_s','sim_both_neg_s','real_both_neg_ge0p2_s','sim_len','real_len','sim_status']})
