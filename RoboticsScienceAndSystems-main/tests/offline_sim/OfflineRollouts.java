import java.io.*;
import java.util.*;

/** Headless closed-loop rollouts of the real DigitalTwin PDE physics/controller.
 * Same scenarios, 10 ms physics, 50 ms control, 300 s timeout and strict 5 mm
 * scoring as tests/ProcessingDynamicsExperiments.java. Never talks to hardware.
 *
 * args: policy dynamics outputFolder
 *   policy   = deployed | ablation:<cos 0/1>:<speedScale 0/1>:<feasibility 0/1/2>[:<forwardPwm>:<rotateLimit>]
 *   dynamics = ideal | calibrated | deadzone (deadzone parameters via -Dstiction.*)
 */
public class OfflineRollouts {
  static final double DEG=Math.PI/180.0;
  static double[][] route(double... xy){double[][] p=new double[xy.length/2][2];
    for(int i=0;i<p.length;i++){p[i][0]=xy[2*i];p[i][1]=xy[2*i+1];}return p;}
  static double[][] corner(double turnDeg,double run){double a=turnDeg*DEG;
    return route(0,0,run,0,run+run*Math.cos(a),run*Math.sin(a));}
  static final String[] NAMES={"straight","right_angle","closed_square","s_curve","crossing","reverse","rotate_start","duplicates",
    "cw_90","cw_75","ccw_75","small_plus_5","small_minus_5","zigzag_turns","turn_then_straight","near_goal_offset","rotate_start_90"};
  static final float[] YAW={0,0,0,0,0,(float)Math.PI,0,0, 0,0,0,0,0,0,0,0,(float)(Math.PI/2)};
  static final double[][][] ROUTES={
    {{0,0},{300,0}},
    {{0,0},{200,0},{200,180}},
    {{0,0},{200,0},{200,160},{0,160},{0,0}},
    {{0,0},{100,40},{180,-40},{260,40},{340,0}},
    {{0,0},{180,180},{0,180},{180,0},{300,0}},
    {{0,0},{300,0}},
    {{0,0},{0,300}},
    {{0,0},{0,0},{150,0},{150,0},{150,150}},
    corner(-90,200),corner(-75,200),corner(75,200),corner(-5,250),corner(5,250),
    route(0,0,150,0,150+150*Math.cos(60*DEG),150*Math.sin(60*DEG),
      150+150*Math.cos(60*DEG)+150*Math.cos(-60*DEG),150*Math.sin(60*DEG)+150*Math.sin(-60*DEG),
      150+150*Math.cos(60*DEG)+150*Math.cos(-60*DEG)+150,150*Math.sin(60*DEG)+150*Math.sin(-60*DEG)),
    route(0,0,180,0,180,180,420,180),
    route(0,0,300,0,420,4),
    route(0,0,250,0)};

  static TwoTreeController.MotorPolicy policy(String spec){
    if(spec.equals("deployed")) return null;
    String[] p=spec.split(":");
    if((p.length!=4 && p.length!=6) || !p[0].equals("ablation")) throw new IllegalArgumentException(spec);
    double fp=p.length==6?Double.parseDouble(p[4]):45, rl=p.length==6?Double.parseDouble(p[5]):35;
    return new AblationPolicy(p[1].equals("1"),p[2].equals("1"),Integer.parseInt(p[3]),fp,rl);
  }
  static void sample(PrintWriter t,DigitalTwin.RobotSimulation_c r,DigitalTwin.Controller_c c){
    t.printf(Locale.US,"%d,%.9f,%.9f,%.9f,%.0f,%.0f,%s,%d,%d,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.6f,%.6f,%d,%d,%d,%d,%d,%d,%d,%d%n",
      r.getMillis(),r.odometry.pose.x,r.odometry.pose.y,r.odometry.pose.theta,
      r.motors.left.pwm,r.motors.right.pwm,c.decision.name(),c.decision.progress,c.decision.target,
      c.decision.angle,c.decision.features[7]*1000,c.decision.features[8]*1000,
      c.decision.targetX*1000,c.decision.targetY*1000,r.motors.left.speedMmPerMs*1000,
      r.motors.right.speedMmPerMs*1000,r.odometry.encoders.left,r.odometry.encoders.right,
      c.decision.feasibility,c.running?1:0,c.decision.preLeft,c.decision.preRight,c.decision.minLeft,c.decision.minRight,
      c.decision.boostLeft,c.decision.boostRight);
  }
  public static void main(String[] a) throws Exception {
    String spec=a[0],dynamics=a[1];File folder=new File(a[2]);folder.mkdirs();
    int passes=0;
    try(PrintWriter summary=new PrintWriter(new File(folder,"summary.csv"));
        PrintWriter routes=new PrintWriter(new File(folder,"routes.csv"))){
      routes.println("scenario,vertex,x_mm,y_mm,initial_yaw_rad");
      summary.println("scenario,success,terminal,seconds,goal_error_mm,remaining_mm,reason,physics_steps,unsupported_left_fraction,unsupported_right_fraction,negative_left_fraction,negative_right_fraction,stiction_blocked_left_steps,stiction_blocked_right_steps");
      for(int s=0;s<NAMES.length;s++){
        double[][] pts=ROUTES[s];
        for(int j=0;j<pts.length;j++)routes.printf(Locale.US,"%s,%d,%.12f,%.12f,%.12f%n",NAMES[s],j,pts[j][0],pts[j][1],YAW[s]);
        DigitalTwin app=new DigitalTwin();
        PImage image=new PImage(420,297,1);Arrays.fill(image.pixels,0xffffffff);
        DigitalTwin.RobotSimulation_c r=app.new RobotSimulation_c(16,90,image,135,0);
        r.motors.setMode(dynamics);
        DigitalTwin.Controller_c c=app.new Controller_c();
        TwoTreeController.MotorPolicy pol=policy(spec);
        if(pol!=null) c.core=new TwoTreeController(pol);
        AblationPolicy.lastStatus=0;
        r.resetForRun(0,0,YAW[s],0,0);
        ArrayList<PVector> path=new ArrayList<>();for(double[] p:pts)path.add(new PVector((float)p[0],(float)p[1]));
        if(!c.loadRoute(path))throw new AssertionError(c.status);
        c.setSignal(1);long step=0;
        try(PrintWriter trace=new PrintWriter(new File(folder,NAMES[s]+".csv"))){
          trace.println("t_ms,x_mm,y_mm,yaw,left_pwm,right_pwm,action,progress,target,angle_rad,goal_mm,remaining_mm,target_x_mm,target_y_mm,left_mm_s,right_mm_s,left_count,right_count,feasibility_status,running,pre_left,pre_right,min_left,min_right,boost_left,boost_right");
          sample(trace,r,c);
          while(c.running && step<30000){
            r.advanceTime(10);c.update(r);r.updatePhysics(10);step++;
            if(Math.abs(r.motors.left.pwm)>100 || Math.abs(r.motors.right.pwm)>100)throw new AssertionError("PWM bounds");
            if(step%5==0 || !c.running)sample(trace,r,c);
          }
        }
        double[] end=pts[pts.length-1];
        double err=Math.hypot(r.odometry.pose.x-end[0],r.odometry.pose.y-end[1]);
        boolean success=!c.running && c.decision.terminal && err<=5.0;
        if(success)passes++;
        long n=Math.max(1,r.motors.physicsUpdates);
        summary.printf(Locale.US,"%s,%b,%b,%.2f,%.9f,%.9f,%s,%d,%.9f,%.9f,%.9f,%.9f,%d,%d%n",NAMES[s],success,c.decision.terminal,step/100.,err,c.decision.features[8]*1000,
          c.running?"timeout":c.status,step,(double)r.motors.unsupportedLeft/n,(double)r.motors.unsupportedRight/n,
          (double)r.motors.negativeLeft/n,(double)r.motors.negativeRight/n,r.motors.stiction.stalledLeft,r.motors.stiction.stalledRight);
      }
    }
    System.out.printf(Locale.US,"%s %s strict passes=%d/%d%n",spec,dynamics,passes,NAMES.length);
  }
}
