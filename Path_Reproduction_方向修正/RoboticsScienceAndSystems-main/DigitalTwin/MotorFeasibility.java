/** Java mirror of StampC3_Template/Tree2MotorFeasibility.h (version 2).
 * FORWARD: keeps the Tree 2 difference; lifts the base out of the measured motor
 * dead zone when that keeps the requested curvature, otherwise pivots on the inner
 * wheel; counter-rotation requests turn in place (SPIN). REVERSE: same rules,
 * mirrored, with REVERSE limits (unverified placeholders). ROTATE: per-wheel floor.
 * Stalled wheels get a bounded boost until their encoder moves.
 * Constants and provenance: see the C++ header. Must stay numerically identical. */
public final class MotorFeasibility {
  public static final int LEFT_START=26, LEFT_SUSTAIN=22, RIGHT_START=27, RIGHT_SUSTAIN=25;
  // UNVERIFIED reverse limits (mirrored forward values; no reverse ground data).
  public static final int REV_LEFT_START=26, REV_LEFT_SUSTAIN=22, REV_RIGHT_START=27, REV_RIGHT_SUSTAIN=25;
  public static final int STALL_STEP=2, STALL_BOOST_MAX=10, STALL_CYCLES=3;
  public static final int NOT_APPLIED=0, UNCHANGED=1, LIFTED=2, PIVOT=3, IDLE=4, SPIN=5;
  public static final String[] NAMES={"NOT_APPLIED","UNCHANGED","LIFT_DEADZONE","PIVOT_INFEASIBLE_CURVATURE","IDLE_ZERO_REQUEST","SPIN_IN_PLACE"};
  /** Encoder counts since the previous decision; forward positive. */
  public static final class Feedback {
    public final boolean valid; public final int left, right;
    public Feedback(boolean v,int l,int r){valid=v;left=l;right=r;}
  }
  public static final class State {
    public final int[] stalled=new int[2], boost=new int[2];
    public void reset(){stalled[0]=stalled[1]=0;boost[0]=boost[1]=0;}
  }
  public static final class Result {
    public int left,right,status=NOT_APPLIED,minLeft,minRight,boostLeft,boostRight;
    public boolean movingLeft,movingRight; public double baseMin,baseCap,curvatureRequested,curvatureLift;
  }
  /** [start, sustain] per wheel; frame "along" = travel direction. */
  static final int[][] FWD={{LEFT_START,LEFT_SUSTAIN},{RIGHT_START,RIGHT_SUSTAIN}};
  static final int[][] REV={{REV_LEFT_START,REV_LEFT_SUSTAIN},{REV_RIGHT_START,REV_RIGHT_SUSTAIN}};
  static int round(double v,int limit){ v=Math.max(-limit,Math.min(limit,v)); return (int)Math.copySign(Math.floor(Math.abs(v)+0.5),v); }

  static int wheelMinimum(int i,int sign,int previous,Feedback fb,State st,int[][] along,int[][] against,boolean[] moving){
    int[] w=(sign>0?along:against)[i]; int start=Math.max(w[0],w[1]), sustain=w[1];
    int commanded=sign*previous;
    if(fb!=null && fb.valid){
      int delta=sign*(i==0?fb.left:fb.right); moving[i]=delta>=1;
      if(st!=null){
        if(moving[i]){st.stalled[i]=0;st.boost[i]=0;}
        else if(commanded>=sustain){
          if(st.stalled[i]<255)st.stalled[i]++;
          if(st.stalled[i]>=STALL_CYCLES)st.boost[i]=Math.min(STALL_BOOST_MAX,st.boost[i]+STALL_STEP);
        } else st.stalled[i]=0;
      }
    } else moving[i]=commanded>=sustain;
    return (moving[i]?sustain:start)+(st!=null?st.boost[i]:0);
  }

  static Result rotation(int l0,int r0,int prevL,int prevR,Feedback fb,State st,int limit,int[][] along,int[][] against){
    Result r=new Result(); r.left=l0; r.right=r0;
    if(l0==0 && r0==0){r.status=IDLE;return r;}
    int sl=l0>0?1:-1, sr=r0>0?1:-1; boolean[] mv=new boolean[2];
    r.minLeft=wheelMinimum(0,sl,prevL,fb,st,along,against,mv);
    r.minRight=wheelMinimum(1,sr,prevR,fb,st,along,against,mv);
    r.movingLeft=mv[0];r.movingRight=mv[1];
    r.boostLeft=st!=null?st.boost[0]:0;r.boostRight=st!=null?st.boost[1]:0;
    if(sl*l0>=r.minLeft && sr*r0>=r.minRight){r.status=UNCHANGED;return r;}
    r.left=round(sl*Math.max(sl*l0,r.minLeft),limit); r.right=round(sr*Math.max(sr*r0,r.minRight),limit);
    r.status=SPIN; return r;
  }
  /** ROTATE commands: per-wheel floor in each wheel's own direction. */
  public static Result allocateRotation(int l0,int r0,int prevL,int prevR,Feedback fb,State st,int limit){
    return rotation(l0,r0,prevL,prevR,fb,st,limit,FWD,REV);
  }

  static Result along(double base,double difference,int prevL,int prevR,double straightCap,Feedback fb,State st,int limit,
                      boolean allowSpin,int[][] along,int[][] against){
    int l0=round(base-difference/2.0,limit), r0=round(base+difference/2.0,limit);
    double magnitude=Math.abs(difference);
    double requested=base>1e-9?magnitude/(2.0*base):(magnitude>0?1e9:0.0);
    if(allowSpin && requested>1.0 && !(l0==0 && r0==0)){
      int turn=difference>0?1:-1;
      int innerAbs=Math.abs(turn>0?l0:r0), outerAbs=Math.abs(turn>0?r0:l0);
      int l=turn>0?-innerAbs:outerAbs, rr=turn>0?outerAbs:-innerAbs;
      Result r=rotation(l==0?(turn>0?-1:1):l, rr==0?(turn>0?1:-1):rr, prevL,prevR,fb,st,limit,along,against);
      r.curvatureRequested=requested;
      if(r.status==UNCHANGED && (r.left!=l0 || r.right!=r0)) r.status=SPIN;
      if(r.status==UNCHANGED){r.left=l0;r.right=r0;}
      return r;
    }
    Result r=new Result(); boolean[] mv=new boolean[2]; int[] min=new int[2]; int[] prev={prevL,prevR};
    for(int i=0;i<2;i++) min[i]=wheelMinimum(i,1,prev[i],fb,st,along,against,mv);
    r.movingLeft=mv[0];r.movingRight=mv[1];r.minLeft=min[0];r.minRight=min[1];
    r.boostLeft=st!=null?st.boost[0]:0;r.boostRight=st!=null?st.boost[1]:0;
    r.left=l0;r.right=r0;
    if(l0==0 && r0==0){r.status=IDLE;return r;}
    if(l0>=min[0] && r0>=min[1]){r.status=UNCHANGED;return r;}
    double creep=Math.max(min[0],min[1]);
    r.baseMin=Math.max(min[0]+difference/2.0,min[1]-difference/2.0);
    r.baseCap=Math.max(straightCap,creep);
    r.curvatureRequested=requested;
    r.curvatureLift=r.baseMin>1e-9?magnitude/(2.0*r.baseMin):0.0;
    boolean liftWithinCap=r.baseMin<=r.baseCap+1e-9;
    boolean liftCloser=r.curvatureRequested<=1.0 && r.curvatureRequested*r.curvatureRequested<=r.curvatureLift+1e-12;
    if(liftWithinCap && (liftCloser || magnitude<0.5)){
      r.left=Math.max(round(r.baseMin-difference/2.0,limit),min[0]);
      r.right=Math.max(round(r.baseMin+difference/2.0,limit),min[1]);
      r.status=LIFTED;return r;
    }
    if(difference>0){r.left=0;r.right=Math.max(round(difference,limit),min[1]);}
    else{r.right=0;r.left=Math.max(round(-difference,limit),min[0]);}
    r.status=PIVOT;return r;
  }
  public static Result allocateForward(double base,double difference,int prevL,int prevR,double straightCap,
                                       Feedback fb,State st,int limit) {
    return allocateForward(base,difference,prevL,prevR,straightCap,fb,st,limit,false);
  }
  public static Result allocateForward(double base,double difference,int prevL,int prevR,double straightCap,
                                       Feedback fb,State st,int limit,boolean allowSpin) {
    return along(base,difference,prevL,prevR,straightCap,fb,st,limit,allowSpin,FWD,REV);
  }
  /** REVERSE request (base <= 0): mirror, allocate with reverse limits, mirror back. */
  public static Result allocateReverse(double base,double difference,int prevL,int prevR,double straightCap,
                                       Feedback fb,State st,int limit,boolean allowSpin) {
    Feedback m=fb==null?null:new Feedback(fb.valid,-fb.left,-fb.right);
    Result r=along(-base,-difference,-prevL,-prevR,straightCap,m,st,limit,allowSpin,REV,FWD);
    r.left=-r.left;r.right=-r.right;return r;
  }
}
