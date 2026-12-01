/** Java mirror of StampC3_Template/Tree2MotorFeasibility.h (version 2).
 * FORWARD: keeps the Tree 2 difference; lifts the base out of the measured motor
 * dead zone when that keeps the requested curvature, otherwise pivots on the inner
 * wheel; counter-rotation requests turn in place (SPIN). REVERSE: same rules,
 * mirrored, with REVERSE limits (unverified placeholders). ROTATE: per-wheel floor.
 * Stalled wheels get a bounded boost until their encoder moves.
 * Constants and provenance: see the C++ header. Must stay numerically identical. */
public final class MotorFeasibility {
  public static final int LEFT_START=26, LEFT_SUSTAIN=22, RIGHT_START=27, RIGHT_SUSTAIN=25;
  // Reverse limits: mirrored forward values, bounded (not calibrated) by the route logs; see the C++ header.
  public static final int REV_LEFT_START=26, REV_LEFT_SUSTAIN=22, REV_RIGHT_START=27, REV_RIGHT_SUSTAIN=25;
  public static final int STALL_STEP=2, STALL_BOOST_MAX=10, STALL_CYCLES=3;
  /** Dead-zone compensation (mirror of tree2_feasibility::Compensation). -Dtree2.dz=false disables it;
   * -Dtree2.dz.* override single parameters (ablation). Defaults = TREE2_DZ_* macros. */
  public static final class Comp {
    public final boolean enabled, syncSpin; public final int stallCycles, stallStep, stallBoostMax, learnStep, learnMax, learnDecay, abortDecisions, wheelAbortDecisions;
    /** Real-vehicle feedback round (see C++ header): moving evidence, pivot fallback, compensation ceiling. */
    public final int movingCounts, pivotFallbackDecisions, pivotFallbackHold, compCeiling;
    Comp(boolean e,int c,int s,int m,int ls,int lm,int ld,boolean sy,int ab,int wa){this(e,c,s,m,ls,lm,ld,sy,ab,wa,1,0,0,0);}
    Comp(boolean e,int c,int s,int m,int ls,int lm,int ld,boolean sy,int ab,int wa,int mc,int pf,int ph,int cc){enabled=e;stallCycles=c;stallStep=s;stallBoostMax=m;learnStep=ls;learnMax=lm;learnDecay=ld;syncSpin=sy;abortDecisions=ab;wheelAbortDecisions=wa;
      movingCounts=mc;pivotFallbackDecisions=pf;pivotFallbackHold=ph;compCeiling=cc;}
    static int p(String k,int d){return Integer.parseInt(System.getProperty("tree2.dz."+k,String.valueOf(d)));}
    static Comp fromProperties(){
      if(!Boolean.parseBoolean(System.getProperty("tree2.dz","true"))) return NONE;
      return new Comp(true,p("stallCycles",2),p("stallStep",3),p("stallBoostMax",12),p("learnStep",2),p("learnMax",10),
                      p("learnDecay",40),Boolean.parseBoolean(System.getProperty("tree2.dz.syncSpin","true")),p("abortDecisions",60),p("wheelAbortDecisions",20),
                      p("movingCounts",2),p("pivotFallbackDecisions",2),p("pivotFallbackHold",10),p("compCeiling",45));
    }
  }
  public static final Comp NONE=new Comp(false,0,0,0,0,0,0,false,0,0);
  public static final Comp DEPLOYED=Comp.fromProperties();
  public static final int NOT_APPLIED=0, UNCHANGED=1, LIFTED=2, PIVOT=3, IDLE=4, SPIN=5, LIFT_FALLBACK=6;
  public static final String[] NAMES={"NOT_APPLIED","UNCHANGED","LIFT_DEADZONE","PIVOT_INFEASIBLE_CURVATURE","IDLE_ZERO_REQUEST","SPIN_IN_PLACE","LIFT_PIVOT_FALLBACK"};
  /** Encoder counts since the previous decision; forward positive. */
  public static final class Feedback {
    public final boolean valid; public final int left, right;
    public Feedback(boolean v,int l,int r){valid=v;left=l;right=r;}
  }
  public static final class State {
    public final int[] stalled=new int[2], boost=new int[2];
    public final int[][] learned=new int[2][2], smooth=new int[2][2]; public final boolean[][] wasMoving=new boolean[2][2];
    public int noMotion=0;
    public int pivotStall=0, pivotHold=0, lastPivotOuter=-1, infeasible=0;
    public void reset(){stalled[0]=stalled[1]=0;boost[0]=boost[1]=0; pivotStall=0;pivotHold=0;lastPivotOuter=-1;infeasible=0;
      for(int i=0;i<2;i++)for(int d=0;d<2;d++){learned[i][d]=0;smooth[i][d]=0;wasMoving[i][d]=false;} noMotion=0;}
  }
  public static final class Result {
    public int left,right,status=NOT_APPLIED,minLeft,minRight,boostLeft,boostRight;
    public boolean movingLeft,movingRight; public double baseMin,baseCap,curvatureRequested,curvatureLift;
    public int learnedLeft,learnedRight; public boolean synced,abort;
  }
  /** [start, sustain] per wheel; frame "along" = travel direction. */
  static final int[][] FWD={{LEFT_START,LEFT_SUSTAIN},{RIGHT_START,RIGHT_SUSTAIN}};
  static final int[][] REV={{REV_LEFT_START,REV_LEFT_SUSTAIN},{REV_RIGHT_START,REV_RIGHT_SUSTAIN}};
  static int round(double v,int limit){ v=Math.max(-limit,Math.min(limit,v)); return (int)Math.copySign(Math.floor(Math.abs(v)+0.5),v); }

  static int wheelMinimum(int i,int sign,int previous,Feedback fb,State st,int[][] along,int[][] against,boolean[] moving,Comp c){
    int[][] lim=sign>0?along:against; int[] w=lim[i]; int d=lim==REV?1:0; boolean dz=c.enabled && st!=null;
    int start=Math.max(w[0],w[1]), sustain=w[1];
    int commanded=sign*previous;
    int cycles=dz?c.stallCycles:STALL_CYCLES, step=dz?c.stallStep:STALL_STEP, boostMax=dz?c.stallBoostMax:STALL_BOOST_MAX;
    if(fb!=null && fb.valid){
      int movingMin=dz && c.movingCounts>1?c.movingCounts:1;
      int delta=sign*(i==0?fb.left:fb.right); moving[i]=delta>=movingMin;
      if(st!=null){
        if(moving[i]){st.stalled[i]=0;st.boost[i]=0;
          if(dz){st.wasMoving[i][d]=true; if(++st.smooth[i][d]>=c.learnDecay){st.smooth[i][d]=0; if(st.learned[i][d]>0)st.learned[i][d]--;}}}
        else if(commanded>=sustain){
          if(dz && st.wasMoving[i][d]){st.learned[i][d]=Math.min(c.learnMax,st.learned[i][d]+c.learnStep);st.smooth[i][d]=0;st.wasMoving[i][d]=false;}
          if(st.stalled[i]<255)st.stalled[i]++;
          if(dz && c.wheelAbortDecisions>0 && st.stalled[i]>=c.wheelAbortDecisions) st.noMotion=65535;
          if(st.stalled[i]>=cycles)st.boost[i]=Math.min(boostMax,st.boost[i]+step);
        } else {st.stalled[i]=0; if(dz)st.wasMoving[i][d]=false;}
      }
      if(dz){int s2=sustain+st.learned[i][d], st2=Math.max(start,s2); return (moving[i]?s2:st2)+st.boost[i];}
    } else moving[i]=commanded>=sustain;
    int learnedNow=dz?st.learned[i][d]:0;   // without valid feedback the learned floor still applies (as in C++)
    return (moving[i]?sustain+learnedNow:Math.max(start,sustain+learnedNow))+(st!=null?st.boost[i]:0);
  }
  static void trackNoMotion(int prevL,int prevR,Feedback fb,State st,Comp c,Result r){
    if(!c.enabled || st==null || fb==null || !fb.valid) return;
    if((prevL!=0 || prevR!=0) && fb.left==0 && fb.right==0){ if(st.noMotion<65535) st.noMotion++; } else st.noMotion=0;
    if(c.abortDecisions>0 && st.noMotion>=c.abortDecisions) r.abort=true;
  }
  static void escalateWheelStall(State st,Comp c,Result r){ if(c.enabled && st!=null && st.noMotion==65535) r.abort=true; }
  /** Compensation ceiling: a raised wheel never exceeds max(|nominal|, compCeiling). */
  static int ceiling(int out,int nominal,Comp c){
    if(!c.enabled || c.compCeiling<=0) return out;
    int a=Math.abs(out), n=Math.abs(nominal);
    if(a<=n || a<=c.compCeiling) return out;
    int lim=Math.max(n,c.compCeiling); return out<0?-lim:lim;
  }

  static Result rotation(int l0,int r0,int prevL,int prevR,Feedback fb,State st,int limit,int[][] along,int[][] against,Comp c){
    Result r=new Result(); r.left=l0; r.right=r0;
    trackNoMotion(prevL,prevR,fb,st,c,r);
    if(st!=null && c.enabled){st.infeasible=0;st.pivotStall=0;st.pivotHold=0;st.lastPivotOuter=-1;}
    if(l0==0 && r0==0){r.status=IDLE;return r;}
    int sl=l0>0?1:-1, sr=r0>0?1:-1; boolean[] mv=new boolean[2];
    r.minLeft=wheelMinimum(0,sl,prevL,fb,st,along,against,mv,c);
    r.minRight=wheelMinimum(1,sr,prevR,fb,st,along,against,mv,c);
    r.movingLeft=mv[0];r.movingRight=mv[1];
    boolean capL=false,capR=false;
    if(c.enabled && c.syncSpin && st!=null && fb!=null && fb.valid && sl!=sr && mv[0]!=mv[1]){
      int j=mv[0]?1:0; int cmd=j==0?sl*prevL:sr*prevR;
      if(cmd>=1){
        int add=Math.min(c.stallBoostMax,st.boost[j]+c.stallStep)-st.boost[j]; st.boost[j]+=add;
        if(j==0){r.minLeft+=add;capR=true;} else {r.minRight+=add;capL=true;}
        r.synced=true;
      }
    }
    escalateWheelStall(st,c,r);
    r.boostLeft=st!=null?st.boost[0]:0;r.boostRight=st!=null?st.boost[1]:0;
    if(st!=null && c.enabled){r.learnedLeft=st.learned[0][(sl>0?along:against)==REV?1:0];r.learnedRight=st.learned[1][(sr>0?along:against)==REV?1:0];}
    if(!r.synced && sl*l0>=r.minLeft && sr*r0>=r.minRight){r.status=UNCHANGED;return r;}
    int al=capL?r.minLeft:Math.max(sl*l0,r.minLeft), ar=capR?r.minRight:Math.max(sr*r0,r.minRight);
    r.left=round(sl*al,limit); r.right=round(sr*ar,limit);
    if(st!=null){r.left=ceiling(r.left,l0,c); r.right=ceiling(r.right,r0,c);}
    r.status=SPIN; return r;
  }
  /** ROTATE commands: per-wheel floor in each wheel's own direction. */
  public static Result allocateRotation(int l0,int r0,int prevL,int prevR,Feedback fb,State st,int limit){
    return rotation(l0,r0,prevL,prevR,fb,st,limit,FWD,REV,DEPLOYED);
  }
  public static Result allocateRotation(int l0,int r0,int prevL,int prevR,Feedback fb,State st,int limit,Comp c){
    return rotation(l0,r0,prevL,prevR,fb,st,limit,FWD,REV,c);
  }

  static Result along(double base,double difference,int prevL,int prevR,double straightCap,Feedback fb,State st,int limit,
                      boolean allowSpin,int[][] along,int[][] against,Comp c){
    int l0=round(base-difference/2.0,limit), r0=round(base+difference/2.0,limit);
    double magnitude=Math.abs(difference);
    double requested=base>1e-9?magnitude/(2.0*base):(magnitude>0?1e9:0.0);
    if(allowSpin && requested>1.0 && !(l0==0 && r0==0)){
      int turn=difference>0?1:-1;
      int innerAbs=Math.abs(turn>0?l0:r0), outerAbs=Math.abs(turn>0?r0:l0);
      int l=turn>0?-innerAbs:outerAbs, rr=turn>0?outerAbs:-innerAbs;
      Result r=rotation(l==0?(turn>0?-1:1):l, rr==0?(turn>0?1:-1):rr, prevL,prevR,fb,st,limit,along,against,c);
      r.curvatureRequested=requested;
      if(r.status==UNCHANGED && (r.left!=l0 || r.right!=r0)) r.status=SPIN;
      if(r.status==UNCHANGED){r.left=l0;r.right=r0;}
      return r;
    }
    Result r=new Result(); boolean[] mv=new boolean[2]; int[] min=new int[2]; int[] prev={prevL,prevR};
    trackNoMotion(prevL,prevR,fb,st,c,r);
    for(int i=0;i<2;i++) min[i]=wheelMinimum(i,1,prev[i],fb,st,along,against,mv,c);
    if(st!=null && c.enabled){int d=along==REV?1:0; r.learnedLeft=st.learned[0][d]; r.learnedRight=st.learned[1][d];}
    escalateWheelStall(st,c,r);
    r.movingLeft=mv[0];r.movingRight=mv[1];r.minLeft=min[0];r.minRight=min[1];
    r.boostLeft=st!=null?st.boost[0]:0;r.boostRight=st!=null?st.boost[1]:0;
    r.left=l0;r.right=r0;
    boolean track=st!=null && c.enabled;
    if(track && c.pivotFallbackDecisions>0){
      int o=st.lastPivotOuter;
      if(o>=0 && fb!=null && fb.valid && prev[o]>=1 && !mv[o]){ if(st.pivotStall<255) st.pivotStall++; }
      else if(o>=0) st.pivotStall=0;
    }
    if(l0==0 && r0==0) return finish(r,st,track,IDLE,-1);
    if(l0>=min[0] && r0>=min[1]) return finish(r,st,track,UNCHANGED,-1);
    double creep=Math.max(min[0],min[1]);
    r.baseMin=Math.max(min[0]+difference/2.0,min[1]-difference/2.0);
    r.baseCap=Math.max(straightCap,creep);
    r.curvatureRequested=requested;
    r.curvatureLift=r.baseMin>1e-9?magnitude/(2.0*r.baseMin):0.0;
    boolean liftWithinCap=r.baseMin<=r.baseCap+1e-9;
    boolean liftCloser=r.curvatureRequested<=1.0 && r.curvatureRequested*r.curvatureRequested<=r.curvatureLift+1e-12;
    if(liftWithinCap && (liftCloser || magnitude<0.5)){
      lift(r,difference,limit,min,l0,r0,track,c);
      return finish(r,st,track,LIFTED,-1);
    }
    if(track && c.pivotFallbackDecisions>0 && (st.pivotHold>0 || st.pivotStall>=c.pivotFallbackDecisions)){
      if(st.pivotHold==0){st.pivotHold=c.pivotFallbackHold; st.pivotStall=0;}
      st.pivotHold--;
      lift(r,difference,limit,min,l0,r0,track,c);
      return finish(r,st,track,LIFT_FALLBACK,-1);
    }
    int outer;
    if(difference>0){r.left=0;r.right=Math.max(round(difference,limit),min[1]); if(track) r.right=ceiling(r.right,r0,c); outer=1;}
    else{r.right=0;r.left=Math.max(round(-difference,limit),min[0]); if(track) r.left=ceiling(r.left,l0,c); outer=0;}
    return finish(r,st,track,PIVOT,outer);
  }
  static void lift(Result r,double difference,int limit,int[] min,int l0,int r0,boolean track,Comp c){
    int left=Math.max(round(r.baseMin-difference/2.0,limit),min[0]);
    int right=Math.max(round(r.baseMin+difference/2.0,limit),min[1]);
    if(track){left=ceiling(left,l0,c); right=ceiling(right,r0,c);}
    r.left=left; r.right=right;
  }
  static Result finish(Result r,State st,boolean track,int status,int pivotOuter){
    r.status=status;
    if(track){
      boolean inf=status==PIVOT || status==LIFT_FALLBACK;
      st.infeasible=inf?Math.min(65535,st.infeasible+1):0;
      st.lastPivotOuter=pivotOuter;
      if(!inf){st.pivotStall=0; st.pivotHold=0;}
    }
    return r;
  }
  public static Result allocateForward(double base,double difference,int prevL,int prevR,double straightCap,
                                       Feedback fb,State st,int limit) {
    return allocateForward(base,difference,prevL,prevR,straightCap,fb,st,limit,false);
  }
  public static Result allocateForward(double base,double difference,int prevL,int prevR,double straightCap,
                                       Feedback fb,State st,int limit,boolean allowSpin) {
    return along(base,difference,prevL,prevR,straightCap,fb,st,limit,allowSpin,FWD,REV,DEPLOYED);
  }
  public static Result allocateForward(double base,double difference,int prevL,int prevR,double straightCap,
                                       Feedback fb,State st,int limit,boolean allowSpin,Comp c) {
    return along(base,difference,prevL,prevR,straightCap,fb,st,limit,allowSpin,FWD,REV,c);
  }
  /** REVERSE request (base <= 0): mirror, allocate with reverse limits, mirror back. */
  public static Result allocateReverse(double base,double difference,int prevL,int prevR,double straightCap,
                                       Feedback fb,State st,int limit,boolean allowSpin) {
    Feedback m=fb==null?null:new Feedback(fb.valid,-fb.left,-fb.right);
    Result r=along(-base,-difference,-prevL,-prevR,straightCap,m,st,limit,allowSpin,REV,FWD,DEPLOYED);
    r.left=-r.left;r.right=-r.right;return r;
  }
}
