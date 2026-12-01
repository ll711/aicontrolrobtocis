/** Java port of the deployed Tree1 geometry and Tree2 motor adapter.
 * SI units here; the course simulation converts its millimetre pose at entry. */
public final class TwoTreeController {
  /** Optional simulator-only motor experiment. The no-argument constructor
   * retains the deployed policy, including the tree2.legacy system switch. */
  public interface MotorPolicy {
    boolean apply(Decision out,int previousLeft,int previousRight);
    default boolean apply(Decision out,int previousLeft,int previousRight,MotorFeasibility.Feedback feedback,MotorFeasibility.State state) {
      return apply(out,previousLeft,previousRight);
    }
  }
  /** Mirrors TREE2_MOTOR_FEASIBILITY (default on; rollback builds use tree2.legacy or -Dtree2.feasibility=false). */
  public static final boolean FEASIBILITY=Boolean.parseBoolean(System.getProperty("tree2.feasibility",
    Boolean.getBoolean("tree2.legacy")?"false":"true"));
  /** Mirror TREE2_FEASIBILITY_SPIN / TREE2_FEASIBILITY_REVERSE (default on with the layer). */
  public static final boolean SPIN=FEASIBILITY && Boolean.parseBoolean(System.getProperty("tree2.feasibility.spin","true"));
  public static final boolean REVERSE_FEASIBILITY=FEASIBILITY && Boolean.parseBoolean(System.getProperty("tree2.feasibility.reverse","true"));
  private static final boolean KEEP_ROUTE_DIRECTION=Boolean.parseBoolean(System.getProperty("tree1.keepRouteDirection",
    FEASIBILITY && !Boolean.getBoolean("tree2.legacy")?"true":"false"));
  /** Mirror tree2_motor::FORWARD_PWM / REVERSE_PWM / ROTATE_PWM_LIMIT of the firmware build that runs on the
   * physical robot: env stampc3_pwm45 (-DTREE2_FORWARD_PWM=45 -DTREE2_REVERSE_PWM=35 -DTREE2_ROTATE_PWM_LIMIT=35).
   * Until 2026-12-01 these defaults were 80/35/60 (the default env stampc3), so GUI simulations drove forward at
   * 80 while the robot drove at 45. For the 80/35/60 build pass -Dtree2.forwardPwm=80 -Dtree2.rotatePwmLimit=60. */
  public static final double FORWARD_PWM=Double.parseDouble(System.getProperty("tree2.forwardPwm","45")),
    REVERSE_PWM=Double.parseDouble(System.getProperty("tree2.reversePwm","35")),
    ROTATE_PWM_LIMIT=Double.parseDouble(System.getProperty("tree2.rotatePwmLimit","35"));
  /** Mirror of tree1_embedded::HeadingFeedbackConfig (Tree1PathController.h). Each part is
   * disabled by its neutral value; -Dtree1.feedback=false gives off(). Properties
   * tree1.fb.* override single parameters for ablation runs. */
  public static final class HeadingFeedback {
    public double gateDeg=0, exitDeg=0, exitRateDegS=0, predictS=0;
    public boolean hysteresis=false;
    public int maxRotateDecisions=0;
    public double cornerPreviewM=0, cornerMinScale=1, lookaheadTimeS=0, lookaheadMaxM=0;
    public double nominalDtS=0.05, maxValidRateRadS=10, nearGoalM=0.05;
    /** Endpoint approach speed demand: scale = clamp(goal / endZoneM, endMinScale, 1) (0 = off). */
    public double endZoneM=0, endMinScale=1;
    /** Final-approach watchdog: safe STOP after this many decisions inside nearGoalM (0 = off). */
    public int finalMaxDecisions=0;
    /** Rotation-end settle band when nearly stopped (TREE1_FB_SETTLE_RESIDUAL_DEG; 0 = off). */
    public double settleResidualDeg=0;
    /** Tree 2 -> Tree 1 feasibility feedback (TREE1_FB_FEAS_*; feasDecisions 0 = off). */
    public int feasDecisions=0, feasSlowDecisions=0, feasMinHold=0, feasCooldown=0;
    public double feasSpeedMps=0;
    public static HeadingFeedback off() { return new HeadingFeedback(); }
    private static double p(String k,double d) { return Double.parseDouble(System.getProperty("tree1.fb."+k,String.valueOf(d))); }
    public static HeadingFeedback fromProperties() {
      if(!Boolean.parseBoolean(System.getProperty("tree1.feedback",String.valueOf(KEEP_ROUTE_DIRECTION)))) return new HeadingFeedback();
      return deployed();
    }
    /** Deployed parameters (TREE1_FB_* defaults), each overridable by -Dtree1.fb.*. */
    public static HeadingFeedback deployed() {
      HeadingFeedback c=new HeadingFeedback();
      c.gateDeg=p("gateDeg",40); c.exitDeg=p("exitDeg",8); c.exitRateDegS=p("exitRateDegS",30);
      c.hysteresis=Boolean.parseBoolean(System.getProperty("tree1.fb.hysteresis","true"));
      c.predictS=p("predictS",0.11); c.maxRotateDecisions=(int)p("maxRotateDecisions",100);
      c.cornerPreviewM=p("cornerPreviewM",0.03); c.cornerMinScale=p("cornerMinScale",0.6);
      c.lookaheadTimeS=p("lookaheadTimeS",0.2); c.lookaheadMaxM=p("lookaheadMaxM",0.04);
      c.endZoneM=p("endZoneM",0.08); c.endMinScale=p("endMinScale",0.35);
      c.finalMaxDecisions=(int)p("finalMaxDecisions",200);
      c.settleResidualDeg=p("settleResidualDeg",15);
      c.feasDecisions=(int)p("feasDecisions",6); c.feasSpeedMps=p("feasSpeedMps",0.010);
      c.feasSlowDecisions=(int)p("feasSlowDecisions",4); c.feasMinHold=(int)p("feasMinHold",4);
      c.feasCooldown=(int)p("feasCooldown",20);
      return c;
    }
  }
  public static final int SUP_NONE=0, SUP_GATE=1, SUP_HOLD=2, SUP_SETTLED=3, SUP_RELEASED=4, SUP_COAST=5, SUP_FINAL_TIMEOUT=6, SUP_FEASIBILITY=7;
  public HeadingFeedback headingFeedback=HeadingFeedback.fromProperties();
  private double previousYaw=0; private long previousTimeMs=0;
  private boolean havePreviousTime=false, rotating=false;
  private int rotateDecisions=0;
  private int slowDecisions=0, feasHold=0, feasCooldownLeft=0; private boolean feasRotation=false;
  /** Committed preview target: with hysteresis the target index never moves back along the route. */
  private int latchedTarget=0;
  private boolean haveLatch=false;
  private int finalDecisions=0;
  public final MotorFeasibility.State motionState=new MotorFeasibility.State();
  private final MotorPolicy experimentalMotorPolicy;
  public TwoTreeController() { this(null); }
  public TwoTreeController(MotorPolicy policy) { experimentalMotorPolicy=policy; }
  public static final int CAPACITY=4096;
  private final double[] px=new double[CAPACITY], py=new double[CAPACITY], arc=new double[CAPACITY];
  private int count=0, progress=0;
  private double previousX, previousY, credit;
  private boolean havePrevious=false;
  private boolean routeReverse=false;
  private int finishDecisions=0;
  private static final int MAX_FINISH_DECISIONS=10;
  private static final double FINISH_SLACK_M=0.0005;
  /** Runtime copy of the direction lock (default from tree1.keepRouteDirection), so the
   * GUI and experiments can compare controller generations in one JVM. The firmware
   * fixes it at compile time with TREE1_KEEP_ROUTE_DIRECTION. */
  private boolean keepRouteDirection=KEEP_ROUTE_DIRECTION;
  private double angularTie() { return keepRouteDirection?1e-12:0; }
  /** Controller generations for visual / experimental comparison. */
  public enum Variant { ORIGINAL, DIRECTION_FIX, LATEST }
  /** ORIGINAL = 127c76f Tree1 (per-step direction, no supervisor; trace-identical to the
   * 127c76f sources), DIRECTION_FIX = route-direction lock only, LATEST = lock + heading
   * feedback with the deployed (or tree1.fb.*) parameters. Call before a run. */
  public void setVariant(Variant v) {
    keepRouteDirection=v!=Variant.ORIGINAL;
    headingFeedback=v==Variant.LATEST?HeadingFeedback.deployed():HeadingFeedback.off();
    reset();
  }
  public Variant variant() {
    if(!keepRouteDirection) return Variant.ORIGINAL;
    return headingFeedback.gateDeg>0 || headingFeedback.hysteresis ? Variant.LATEST : Variant.DIRECTION_FIX;
  }
  public String error="no path loaded";
  public static final class Decision {
    public int action=TreeModels.STOP, left=0, right=0, progress=0, target=0;
    public double angle=0, targetX=0, targetY=0;
    public double[] features=new double[11];
    public boolean terminal=false, valid=false;
    // Diagnostics (mirror of tree2_motor::Diagnostics).
    public int preLeft=0, preRight=0, feasibility=MotorFeasibility.NOT_APPLIED, minLeft=0, minRight=0, boostLeft=0, boostRight=0;
    public double base=0, difference=0, speedScale=1;
    // Heading-feedback supervisor (mirror of tree1_embedded::Output).
    public double tree1Speed=1, headingRate=0, predicted=0, lookahead=0;
    /** Tree 1 target body heading, clockwise radians, before any supervisor shaping. */
    public double targetHeading=0;
    public boolean rateValid=false;
    public int supervisor=SUP_NONE;
    /** Feasibility feedback diagnostics (mirror of tree1_embedded::Output). */
    public double speedMps=0; public boolean feasibilityRotation=false; public int feasibilityCooldown=0;
    /** Dead-zone compensation stall abort (no encoder motion while driven): the run must stop. */
    public boolean stallAbort=false;
    public String name() { return new String[]{"FORWARD","REVERSE","ROTATE","STOP"}[action]; }
  }
  private static double clamp(double x,double lo,double hi) { return Math.max(lo,Math.min(hi,x)); }
  private double wrap(double a) {
    a=(a+Math.PI)%(2*Math.PI); if(a<0) a+=2*Math.PI;
    a-=Math.PI;
    return keepRouteDirection && a>=Math.PI-angularTie() ? -Math.PI : a;
  }
  private static double wrapPlain(double a) {
    a=(a+Math.PI)%(2*Math.PI); if(a<0) a+=2*Math.PI; return a-Math.PI;
  }
  private static int pwm(double x) {
    x=clamp(x,-100,100);
    return (int)Math.copySign(Math.floor(Math.abs(x)+0.5),x);
  }
  public void reset() {
    progress=0; havePrevious=false; credit=0; finishDecisions=0; motionState.reset();
    previousYaw=0; havePreviousTime=false; rotating=false; rotateDecisions=0; haveLatch=false; finalDecisions=0;
    slowDecisions=0; feasHold=0; feasCooldownLeft=0; feasRotation=false;
  }
  public boolean ready() { return count>=2; }
  public int sampleCount() { return count; }
  private boolean fail(String reason) { count=0; reset(); error=reason; return false; }
  private boolean append(double x,double y) {
    if(count>=CAPACITY) return fail("path exceeds sample capacity");
    arc[count]=count==0?0:arc[count-1]+Math.hypot(x-px[count-1],y-py[count-1]);
    px[count]=x; py[count]=y; count++; return true;
  }
  public boolean loadPath(double[][] points) {
    count=0; reset();
    if(points==null || points.length<2 || points.length>256) return fail("path needs 2..256 points");
    double total=0;
    for(int i=0;i<points.length;i++) {
      if(points[i]==null || points[i].length!=2 || !Double.isFinite(points[i][0]) ||
         !Double.isFinite(points[i][1]) || Math.abs(points[i][0])>10 || Math.abs(points[i][1])>10)
        return fail("invalid coordinate");
      if(i>0) total+=Math.hypot(points[i][0]-points[i-1][0],points[i][1]-points[i-1][1]);
    }
    if(total>4.0+1e-9) return fail("route exceeds 4 metres");
    double x=points[0][0],y=points[0][1],next=TreeModels.SPACING;
    append(x,y); boolean distinct=false;
    for(int i=1;i<points.length;i++) {
      double bx=points[i][0],by=points[i][1],length=Math.hypot(bx-x,by-y);
      if(length<=1e-12) continue;
      distinct=true; double travelled=0;
      while(travelled+next<=length) {
        travelled+=next; double t=travelled/length;
        if(!append(x+t*(bx-x),y+t*(by-y))) return false;
        next=TreeModels.SPACING;
      }
      next-=length-travelled; x=bx; y=by;
    }
    if(!distinct) return fail("path needs distinct points");
    if(Math.hypot(px[count-1]-x,py[count-1]-y)>1e-12 && !append(x,y)) return false;
    error=""; return ready();
  }
  public Decision step(double x,double y,double yaw,int prevL,int prevR) { return step(x,y,yaw,prevL,prevR,null); }
  public Decision step(double x,double y,double yaw,int prevL,int prevR,MotorFeasibility.Feedback feedback) {
    return step(x,y,yaw,prevL,prevR,feedback,-1);
  }
  /** tMs >= 0: decision time in ms (mirrors Tree1PathController::stepAt); negative: nominal period. */
  public Decision step(double x,double y,double yaw,int prevL,int prevR,MotorFeasibility.Feedback feedback,long tMs) {
    final boolean haveTime=tMs>=0;
    final HeadingFeedback fb=headingFeedback;
    Decision out=new Decision();
    if(!ready() || !Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(yaw)) {
      error="invalid path or pose"; return out;
    }
    double length=arc[count-1];
    double margin=TreeModels.SPACING<length/2?2*TreeModels.SPACING:length;
    double limit=Math.min(Math.max(TreeModels.LOOKAHEAD,margin),length);
    double allowance=havePrevious?credit+2*Math.hypot(x-previousX,y-previousY):limit;
    if(!Double.isFinite(allowance)) { error="pose movement overflow";return out; }
    int nextProgress=progress,end=Math.min(count,progress+TreeModels.SEARCH_WINDOW+1);
    double best=Double.POSITIVE_INFINITY;
    for(int i=progress;i<end;i++) {
      if(havePrevious && arc[i]-arc[progress]>allowance+1e-12) break;
      double dx=px[i]-x,dy=py[i]-y,d=dx*dx+dy*dy;
      if(!Double.isFinite(d)) { error="pose/path distance overflow";return out; }
      if(!havePrevious && d>best) break;
      if(d<best) { best=d; nextProgress=i; }
    }
    // Heading rate from successive odometry headings (invalid -> no rate feedback).
    double rateCw=0,speed=0; boolean rateValid=false;
    if(havePrevious) {
      double nominal=fb.nominalDtS,dt=nominal; boolean dtOk=true;
      if(haveTime) { dtOk=havePreviousTime; dt=(tMs-previousTimeMs)/1000.0; }
      dtOk=dtOk && Double.isFinite(nominal) && nominal>0 && dt>=0.5*nominal && dt<=3.0*nominal;
      if(dtOk) {
        double rate=-wrapPlain(yaw-previousYaw)/dt;
        if(Double.isFinite(rate) && Math.abs(rate)<=fb.maxValidRateRadS) {
          rateCw=rate; speed=Math.hypot(previousX-x,previousY-y)/dt; rateValid=Double.isFinite(speed);
          if(!rateValid) { rateCw=0; speed=0; }
        }
      }
    }
    double preview=TreeModels.LOOKAHEAD;
    if(fb.lookaheadTimeS>0 && rateValid) {
      double longest=fb.lookaheadMaxM>preview?fb.lookaheadMaxM:preview, wanted=speed*fb.lookaheadTimeS;
      preview=wanted<preview?preview:(wanted>longest?longest:wanted);
    }
    int target=count-1; double travelled=0;
    for(int i=nextProgress+1;i<count;i++) {
      travelled+=Math.hypot(px[i]-px[i-1],py[i]-py[i-1]);
      if(travelled+1e-12>=preview) { target=i; break; }
    }
    // Keep a sharp bend from folding the preview onto the current position.
    // Only the target moves; the progress index still follows the original path.
    // With hysteresis the preview target never moves back along the route: a hairpin
    // cannot alternate between a point before and after the bend. Then fold-back
    // extension is applied from the committed target as well.
    if(fb.hysteresis && haveLatch && latchedTarget<count && latchedTarget>target) target=latchedTarget;
    // At an acute bend the nearest-point progress can stay on the incoming leg while the
    // robot already stands on the outgoing one; with hysteresis the extension may then
    // reach 4 L so that the target never closes onto the robot (tree STOP leaf <= 7 mm).
    double extend=(fb.hysteresis?4:2)*TreeModels.LOOKAHEAD;
    if(keepRouteDirection && arc[count-1]-arc[nextProgress]>2*TreeModels.LOOKAHEAD) {
      while(target+1<count && arc[target+1]-arc[nextProgress]<=extend &&
            Math.hypot(px[target]-x,py[target]-y)<TreeModels.LOOKAHEAD/2) target++;
    }
    double vx=px[target]-x,vy=py[target]-y,d=Math.hypot(vx,vy);
    int ti=Math.min(nextProgress,count-2);
    double tx=px[ti+1]-px[ti],ty=py[ti+1]-py[ti],len=Math.hypot(tx,ty);
    if(len<=1e-12) { tx=1;ty=0; } else { tx/=len;ty/=len; }
    double heading=-yaw,tangent=-Math.atan2(ty,tx),tangentError=wrap(tangent-heading);
    boolean reverse=Math.abs(tangentError)>Math.PI/2+angularTie();
    double travel=d>1e-12?-Math.atan2(vy,vx):tangent;
    double angle=wrap(travel+(reverse?Math.PI:0)-heading);
    double goal=Math.hypot(x-px[count-1],y-py[count-1]),remaining=arc[count-1]-arc[nextProgress];
    out.features=new double[]{vx,vy,d,tx,ty,angle,tangentError,goal,remaining,Math.abs(angle),Math.abs(tangentError)};
    for(double f:out.features) if(!Double.isFinite(f)) { error="invalid geometry"; return out; }
    out.action=TreeModels.action(out.features);
    out.terminal=goal<=TreeModels.GOAL_TOLERANCE && remaining<=TreeModels.GOAL_TOLERANCE;
    if(out.terminal) out.action=TreeModels.STOP;
    boolean proposedReverse=out.action==TreeModels.REVERSE || (out.action==TreeModels.ROTATE && reverse);
    // Mirror the embedded controller's start-pose choice for XY-only routes.
    double rotateThreshold=Math.toRadians(TreeModels.ROTATE_THRESHOLD_DEG);
    if(keepRouteDirection && !havePrevious) routeReverse=Math.abs(tangentError)>Math.PI-rotateThreshold+angularTie();
    reverse=keepRouteDirection ? routeReverse : proposedReverse;
    double directedAngle=wrap(wrap(travel+(reverse?Math.PI:0))-heading);
    double finishBand=TreeModels.GOAL_TOLERANCE+Math.min(TreeModels.SPACING,TreeModels.GOAL_TOLERANCE);
    if(keepRouteDirection && out.action==TreeModels.STOP && !out.terminal && havePrevious &&
       target==count-1 && finishDecisions<MAX_FINISH_DECISIONS &&
       goal<=finishBand && remaining<=finishBand && Math.abs(directedAngle)<=rotateThreshold) {
      double previousGoal=Math.hypot(previousX-px[count-1],previousY-py[count-1]);
      // With hysteresis a slow final approach (endpoint demand) may ENTER the band from a
      // decision in which the robot only pivoted; not moving away by more than about two
      // encoder counts (0.5 mm) is enough to start. Once inside, motion away still stops.
      if(goal<previousGoal-1e-12 || (finishDecisions>0 && goal<=previousGoal) ||
         (fb.hysteresis && finishDecisions==0 && goal<=previousGoal+FINISH_SLACK_M)) {
        ++finishDecisions;
        out.action=reverse?TreeModels.REVERSE:TreeModels.FORWARD;
      }
    }
    out.angle=out.action==TreeModels.STOP?0:directedAngle;
    out.targetHeading=out.action==TreeModels.STOP?heading:wrap(travel+(reverse?Math.PI:0));
    if(out.action!=TreeModels.STOP && reverse!=proposedReverse) {
      if(Math.abs(out.angle)>rotateThreshold) out.action=TreeModels.ROTATE;
      else out.action=reverse?TreeModels.REVERSE:TreeModels.FORWARD;
    }
    // ---- Heading-feedback supervisor (mirror of Tree1PathController.cpp) ----
    double delta=out.angle, predicted=delta;
    if(fb.predictS>0 && rateValid && out.action!=TreeModels.STOP) predicted=wrapPlain(delta-rateCw*fb.predictS);
    int supervisor=SUP_NONE;
    double gate=fb.gateDeg*Math.PI/180.0, exitBand=fb.exitDeg*Math.PI/180.0;
    boolean nearGoal=target==count-1 && goal<fb.nearGoalM;
    boolean supervise=out.action!=TreeModels.STOP && !out.terminal && !nearGoal;
    boolean finalTimeout=false;
    if(fb.finalMaxDecisions>0 && nearGoal && out.action!=TreeModels.STOP && !out.terminal &&
       ++finalDecisions>fb.finalMaxDecisions) {
      // Final-approach watchdog: an approach that cannot settle (orbit around the goal)
      // ends in a safe, non-terminal STOP instead of running until the route timeout.
      out.action=TreeModels.STOP; out.angle=0; out.targetHeading=heading; supervise=false; finalTimeout=true;
    }
    boolean feasOn=fb.feasDecisions>0 && fb.hysteresis;
    if(feasOn) {
      if(rateValid && speed<fb.feasSpeedMps) { if(slowDecisions<65535) slowDecisions++; } else slowDecisions=0;
      if(feasCooldownLeft>0) feasCooldownLeft--;
    }
    if(!supervise) { rotating=false; rotateDecisions=0; feasRotation=false; feasHold=0; }
    else {
      boolean travelMode=out.action==TreeModels.FORWARD || out.action==TreeModels.REVERSE;
      boolean rotate=out.action==TreeModels.ROTATE;
      if(gate>0 && travelMode && Math.abs(delta)>gate) { rotate=true; supervisor=SUP_GATE; }
      else if(feasOn && travelMode && !rotating && feasCooldownLeft==0 && motionState.infeasible>=fb.feasDecisions &&
              slowDecisions>=fb.feasSlowDecisions && Math.abs(delta)>exitBand) {
        // Tree 2 cannot execute the requested curvature and the robot is not moving.
        rotate=true; supervisor=SUP_FEASIBILITY; feasRotation=true; feasHold=fb.feasMinHold;
      }
      if(fb.hysteresis) {
        if(rotate) rotating=true;
        if(rotating) {
          boolean holding=feasRotation && feasHold>0;
          if(holding) feasHold--;
          boolean rateOk=!rateValid || fb.exitRateDegS<=0 || Math.abs(rateCw)<=fb.exitRateDegS*Math.PI/180.0;
          boolean residual=fb.settleResidualDeg>0 && fb.exitRateDegS>0 && rateValid &&
            Math.abs(rateCw)<=fb.exitRateDegS*Math.PI/180.0 && Math.abs(delta)<=fb.settleResidualDeg*Math.PI/180.0;
          if(out.action!=TreeModels.ROTATE && (Math.abs(predicted)<=exitBand || (residual && !holding)) && rateOk) {
            rotating=false; rotateDecisions=0; rotate=false; supervisor=SUP_SETTLED;
            if(feasRotation) { feasRotation=false; feasHold=0; feasCooldownLeft=fb.feasCooldown; }
          } else if(fb.maxRotateDecisions>0 && ++rotateDecisions>fb.maxRotateDecisions) {
            rotating=false; rotateDecisions=0; rotate=out.action==TreeModels.ROTATE; supervisor=SUP_RELEASED;
            if(feasRotation) { feasRotation=false; feasHold=0; feasCooldownLeft=fb.feasCooldown; }
          } else {
            rotate=true; if(supervisor==SUP_NONE) supervisor=SUP_HOLD;
          }
        }
      }
      if(rotate && (fb.hysteresis || gate>0 || fb.predictS>0)) {
        out.action=TreeModels.ROTATE;
        if(Math.abs(predicted)<=exitBand || (predicted>0)!=(delta>0)) { delta=0; supervisor=SUP_COAST; }
        else delta=predicted;
      } else if(rotate) out.action=TreeModels.ROTATE;
    }
    if(finalTimeout) supervisor=SUP_FINAL_TIMEOUT;
    out.angle=out.action==TreeModels.STOP?0:delta;
    double tree1Speed=1.0;
    if(fb.cornerPreviewM>0 && fb.cornerMinScale<1 && (out.action==TreeModels.FORWARD || out.action==TreeModels.REVERSE)) {
      int j=ti;
      while(j+2<count && arc[j]-arc[nextProgress]<fb.cornerPreviewM) j++;
      double ax=px[j+1]-px[j],ay=py[j+1]-py[j];
      if(Math.hypot(ax,ay)>1e-12) {
        // Heading change still required at the preview point: the smaller of the path
        // bend and the bend relative to the robot's own travel direction, so a robot
        // that already turned in place at the corner is not held at corner speed.
        double turn=Math.abs(wrapPlain(Math.atan2(ay,ax)-Math.atan2(ty,tx)));
        turn=Math.min(turn,Math.abs(wrapPlain(Math.atan2(ay,ax)-(yaw+(reverse?Math.PI:0)))));
        double floor=fb.cornerMinScale>0?fb.cornerMinScale:0, fraction=turn>=Math.PI/2?1.0:turn/(Math.PI/2);
        tree1Speed=1.0-(1.0-floor)*fraction;
      }
    }
    // Endpoint approach demand: slow the final approach so that one decision period plus
    // actuation latency cannot carry the robot through the 5 mm goal disc. FORWARD only:
    // reverse travel already runs at the fixed, low reverse PWM (35).
    if(fb.endZoneM>0 && fb.endMinScale<1 && out.action==TreeModels.FORWARD && remaining<fb.endZoneM) {
      double floor=fb.endMinScale>0?fb.endMinScale:0;
      tree1Speed=Math.min(tree1Speed,clamp(goal/fb.endZoneM,floor,1));
    }
    if(fb.hysteresis && out.action!=TreeModels.STOP) { latchedTarget=target; haveLatch=true; }
    else if(out.action==TreeModels.STOP) haveLatch=false;
    out.tree1Speed=tree1Speed; out.headingRate=rateCw; out.rateValid=rateValid;
    out.predicted=predicted; out.lookahead=preview; out.supervisor=supervisor;
    out.speedMps=speed; out.feasibilityRotation=feasRotation; out.feasibilityCooldown=feasCooldownLeft;
    out.progress=nextProgress;out.target=target;out.targetX=px[target];out.targetY=py[target];
    if(!havePrevious) credit=limit;
    // With hysteresis, unused credit (earned only by movement) may build up to 4 x the
    // normal cap, so progress can follow a robot that turned in place at an acute bend
    // and left on the outgoing leg while the incoming leg was still nearest.
    else credit=clamp(allowance-(arc[nextProgress]-arc[progress]),0,fb.hysteresis?Math.min(4*limit,length):limit);
    previousX=x;previousY=y;havePrevious=true;progress=nextProgress;
    previousYaw=yaw; previousTimeMs=tMs; havePreviousTime=haveTime;
    out.valid=motors(out,prevL,prevR,feedback);
    error=out.valid?"":(out.stallAbort?"motor stall: no encoder motion while driven (safe stop)":"invalid motor input");
    return out;
  }
  private boolean motors(Decision out,int prevL,int prevR,MotorFeasibility.Feedback feedback) {
    if(experimentalMotorPolicy!=null) return experimentalMotorPolicy.apply(out,prevL,prevR,feedback,motionState);
    if(out.action==TreeModels.STOP) { motionState.reset(); return true; }
    // Mirror of tree2_motor::predict(decision, left, right, command): a call without encoder
    // feedback has no per-run motion state either (stateless allocation, as in C++).
    final MotorFeasibility.State motionState=feedback==null?null:this.motionState;
    double a=out.angle%(2*Math.PI);
    if(a<=-Math.PI) a+=2*Math.PI; if(a>Math.PI) a-=2*Math.PI;
    if(out.action==TreeModels.ROTATE) {
      double turn=clamp(45*a,-ROTATE_PWM_LIMIT,ROTATE_PWM_LIMIT);out.left=pwm(turn);out.right=pwm(-turn);
      out.preLeft=out.left;out.preRight=out.right;
      if(SPIN) {
        MotorFeasibility.Result r=MotorFeasibility.allocateRotation(out.left,out.right,prevL,prevR,feedback,motionState,100);
        if(r.abort){out.left=out.right=0;out.stallAbort=true;return false;}
        out.left=r.left;out.right=r.right;out.feasibility=r.status;
        out.minLeft=r.minLeft;out.minRight=r.minRight;out.boostLeft=r.boostLeft;out.boostRight=r.boostRight;
      } else if(motionState!=null) motionState.reset();
      return true;
    }
    if(Math.abs(prevL)>100 || Math.abs(prevR)>100) return false;
    int signal=out.action==TreeModels.FORWARD?1:-1;
    float difference=TreeModels.difference((float)a,signal,prevL,prevR);
    if(!Float.isFinite(difference)) return false;
    double distance=clamp(Math.max(out.features[7],out.features[8])/TreeModels.LOOKAHEAD,0,1);
    if(!Double.isFinite(out.tree1Speed)) return false;
    double demand=clamp(out.tree1Speed,0,1);
    double base=(signal>0?FORWARD_PWM:-REVERSE_PWM)*clamp(Math.cos(a),0,1)*distance;
    if(demand!=1.0) base*=demand;
    if(signal>0) { out.speedScale=TreeModels.forwardSpeedScale((float)a,difference); base*=out.speedScale; }
    double limit=2*(100-Math.abs(base)),diff=clamp(difference,-limit,limit);
    out.left=pwm(base-diff/2);out.right=pwm(base+diff/2);
    out.preLeft=out.left;out.preRight=out.right;out.base=base;out.difference=difference;
    if(FEASIBILITY) {
      MotorFeasibility.Result r=null;
      if(signal>0) r=MotorFeasibility.allocateForward(base,diff,prevL,prevR,FORWARD_PWM*distance*demand,feedback,motionState,100,SPIN);
      else if(REVERSE_FEASIBILITY) r=MotorFeasibility.allocateReverse(base,diff,prevL,prevR,REVERSE_PWM*distance*demand,feedback,motionState,100,SPIN);
      else if(motionState!=null) motionState.reset();
      if(r!=null && r.abort){out.left=out.right=0;out.stallAbort=true;return false;}
      if(r!=null) {
        out.left=r.left;out.right=r.right;out.feasibility=r.status;
        out.minLeft=r.minLeft;out.minRight=r.minRight;out.boostLeft=r.boostLeft;out.boostRight=r.boostRight;
      }
    }
    return true;
  }
}
