/** Java mirror of StampC3_Template/Tree2MotorFeasibility.h (FORWARD only).
 * Keeps the Tree 2 difference; lifts the base out of the measured motor dead
 * zone when that keeps the requested curvature, otherwise pivots on the inner wheel,
 * and raises a stalled wheel's minimum (bounded) until its encoder moves.
 * Constants and provenance: see the C++ header. Must stay numerically identical. */
public final class MotorFeasibility {
  public static final int LEFT_START=26, LEFT_SUSTAIN=22, RIGHT_START=27, RIGHT_SUSTAIN=25;
  public static final int STALL_STEP=2, STALL_BOOST_MAX=10, STALL_CYCLES=3;
  public static final int NOT_APPLIED=0, UNCHANGED=1, LIFTED=2, PIVOT=3, IDLE=4;
  public static final String[] NAMES={"NOT_APPLIED","UNCHANGED","LIFT_DEADZONE","PIVOT_INFEASIBLE_CURVATURE","IDLE_ZERO_REQUEST"};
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
  static int round(double v,int limit){ v=Math.max(-limit,Math.min(limit,v)); return (int)Math.copySign(Math.floor(Math.abs(v)+0.5),v); }
  public static Result allocateForward(double base,double difference,int prevL,int prevR,double straightCap,
                                       Feedback fb,State state,int limit) {
    Result r=new Result();
    int[] start={Math.max(LEFT_START,LEFT_SUSTAIN),Math.max(RIGHT_START,RIGHT_SUSTAIN)}, sustain={LEFT_SUSTAIN,RIGHT_SUSTAIN};
    int[] prev={prevL,prevR}; boolean[] moving=new boolean[2]; int[] min=new int[2];
    for(int i=0;i<2;i++){
      if(fb!=null && fb.valid){
        int delta=i==0?fb.left:fb.right; moving[i]=delta>=1;
        if(state!=null){
          if(moving[i]){state.stalled[i]=0;state.boost[i]=0;}
          else if(prev[i]>=sustain[i]){
            if(state.stalled[i]<255)state.stalled[i]++;
            if(state.stalled[i]>=STALL_CYCLES)state.boost[i]=Math.min(STALL_BOOST_MAX,state.boost[i]+STALL_STEP);
          } else state.stalled[i]=0;
        }
      } else moving[i]=prev[i]>=sustain[i];
      min[i]=(moving[i]?sustain[i]:start[i])+(state!=null?state.boost[i]:0);
    }
    r.movingLeft=moving[0];r.movingRight=moving[1];r.minLeft=min[0];r.minRight=min[1];
    r.boostLeft=state!=null?state.boost[0]:0;r.boostRight=state!=null?state.boost[1]:0;
    int l0=round(base-difference/2.0,limit), r0=round(base+difference/2.0,limit);
    r.left=l0;r.right=r0;
    if(l0==0 && r0==0){r.status=IDLE;return r;}
    if(l0>=min[0] && r0>=min[1]){r.status=UNCHANGED;return r;}
    double creep=Math.max(min[0],min[1]);
    r.baseMin=Math.max(min[0]+difference/2.0,min[1]-difference/2.0);
    r.baseCap=Math.max(straightCap,creep);
    double magnitude=Math.abs(difference);
    r.curvatureRequested=base>1e-9?magnitude/(2.0*base):(magnitude>0?1e9:0.0);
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
}
