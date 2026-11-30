/** Simulator-only ablation of the forward base-PWM chain.
 *   cos         : multiply base by clamp(cos(angle),0,1)
 *   speedScale  : multiply base by forwardSpeedScale (measured-forward-v1)
 *   feasibility : 0 off; 1 = version 1 (FORWARD lift / pivot / stall recovery only);
 *                 2 = version 2 (adds SPIN in place, ROTATE floor and mirrored REVERSE rules)
 *   forwardPwm, rotateLimit: 45/35 in the repository; the physical runs used 80/45 and 80/60.
 * With (1,1,0,45,35) this reproduces the original measured-forward-v1 adapter exactly. */
public final class AblationPolicy implements TwoTreeController.MotorPolicy {
  public static int lastStatus=0;
  final boolean cos,speedScale,feasibility,spin,reverse; final double forwardPwm,rotateLimit;
  public AblationPolicy(boolean c,boolean s,boolean f){this(c,s,f?1:0,45,35);}
  public AblationPolicy(boolean c,boolean s,int level,double p,double q){
    cos=c;speedScale=s;feasibility=level>=1;spin=level>=2;reverse=level>=2;forwardPwm=p;rotateLimit=q;}
  static double clamp(double x,double lo,double hi){return Math.max(lo,Math.min(hi,x));}
  /** Sets Decision.stallAbort when the controller build has it (the 127c76f build does not). */
  static void stallAbort(TwoTreeController.Decision out){
    try{out.getClass().getField("stallAbort").setBoolean(out,true);}catch(ReflectiveOperationException e){}
  }
  static int pwm(double x){x=clamp(x,-100,100);return (int)Math.copySign(Math.floor(Math.abs(x)+0.5),x);}
  public boolean apply(TwoTreeController.Decision out,int prevL,int prevR){return apply(out,prevL,prevR,null,null);}
  public boolean apply(TwoTreeController.Decision out,int prevL,int prevR,MotorFeasibility.Feedback fb,MotorFeasibility.State st){
    out.left=out.right=0;lastStatus=0;
    if(out.action==TreeModels.STOP){if(st!=null)st.reset();return true;}
    double a=out.angle%(2*Math.PI);
    if(a<=-Math.PI)a+=2*Math.PI;if(a>Math.PI)a-=2*Math.PI;
    if(out.action==TreeModels.ROTATE){
      double turn=clamp(45*a,-rotateLimit,rotateLimit);out.left=pwm(turn);out.right=pwm(-turn);
      out.preLeft=out.left;out.preRight=out.right;
      if(spin){
        MotorFeasibility.Result r=MotorFeasibility.allocateRotation(out.left,out.right,prevL,prevR,fb,st,100);
        if(r.abort){out.left=out.right=0;stallAbort(out);return false;}
        out.left=r.left;out.right=r.right;out.feasibility=r.status;lastStatus=r.status;
        out.minLeft=r.minLeft;out.minRight=r.minRight;out.boostLeft=r.boostLeft;out.boostRight=r.boostRight;
      } else if(st!=null) st.reset();
      return true;}
    if(Math.abs(prevL)>100 || Math.abs(prevR)>100)return false;
    int signal=out.action==TreeModels.FORWARD?1:-1;
    float difference=TreeModels.difference((float)a,signal,prevL,prevR);
    if(!Float.isFinite(difference))return false;
    double distance=clamp(Math.max(out.features[7],out.features[8])/TreeModels.LOOKAHEAD,0,1);
    if(!Double.isFinite(out.tree1Speed))return false;
    double demand=clamp(out.tree1Speed,0,1);
    double base=(signal>0?forwardPwm:-35)*(cos?clamp(Math.cos(a),0,1):1.0)*distance;
    if(demand!=1.0) base*=demand;
    if(signal>0 && speedScale) base*=TreeModels.forwardSpeedScale((float)a,difference);
    double limit=2*(100-Math.abs(base)),diff=clamp(difference,-limit,limit);
    out.left=pwm(base-diff/2);out.right=pwm(base+diff/2);
    out.preLeft=out.left;out.preRight=out.right;out.base=base;out.difference=difference;
    MotorFeasibility.Result r=null;
    if(feasibility && signal>0) r=MotorFeasibility.allocateForward(base,diff,prevL,prevR,forwardPwm*distance*demand,fb,st,100,spin);
    else if(reverse && signal<0) r=MotorFeasibility.allocateReverse(base,diff,prevL,prevR,35*distance*demand,fb,st,100,spin);
    else if(st!=null) st.reset();
    if(r!=null && r.abort){out.left=out.right=0;stallAbort(out);return false;}
    if(r!=null){
      out.left=r.left;out.right=r.right;out.feasibility=r.status;lastStatus=r.status;
      out.minLeft=r.minLeft;out.minRight=r.minRight;out.boostLeft=r.boostLeft;out.boostRight=r.boostRight;
    }
    return true;
  }
}
