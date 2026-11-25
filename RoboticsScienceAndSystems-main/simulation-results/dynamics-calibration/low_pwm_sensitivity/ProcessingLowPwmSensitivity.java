import processing.core.*;
import java.util.*;
import java.io.*;
import java.nio.file.*;

/** Real Processing 4 compiled PDE physics, original Tree1, strict 5 mm scoring.
 * One JVM per policy keeps static legacy switches isolated. Full control-period
 * trajectories include the initial and final sample, even for failed rollouts.
 */
public class ProcessingLowPwmSensitivity {
  static float[][] loadLeaves(String path) throws Exception {
    List<float[]> values=new ArrayList<>();
    for(String line:Files.readAllLines(Path.of(path))) {
      String[] p=line.split(",");values.add(new float[]{Float.parseFloat(p[0]),Float.parseFloat(p[1]),Float.parseFloat(p[2])});
    }
    return values.toArray(new float[0][]);
  }
  static void sample(PrintWriter trace,DigitalTwin.RobotSimulation_c r,DigitalTwin.Controller_c c) {
    trace.printf(Locale.US,"%d,%.9f,%.9f,%.9f,%.0f,%.0f,%s,%d,%d,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.6f,%.6f%n",
      r.getMillis(),r.odometry.pose.x,r.odometry.pose.y,r.odometry.pose.theta,
      r.motors.left.pwm,r.motors.right.pwm,c.decision.name(),c.decision.progress,c.decision.target,
      c.decision.angle,c.decision.features[7]*1000,c.decision.features[8]*1000,
      c.decision.targetX*1000,c.decision.targetY*1000,r.motors.left.speedMmPerMs*1000,
      r.motors.right.speedMmPerMs*1000,r.odometry.encoders.left,r.odometry.encoders.right);
  }
  public static void main(String[] args) throws Exception {
    String kind=args[0],dynamics=args[1];int mask=Integer.parseInt(args[2]);float gain=Float.parseFloat(args[3]);
    File folder=new File(args[4]);folder.mkdirs();float[][] leaves=loadLeaves(args[5]);
    List<ProcessingControlTests.Scenario> scenarios=new ArrayList<>();
    for(int i=0;i<ProcessingSimulationTests.ROUTES.length;i++)
      scenarios.add(new ProcessingControlTests.Scenario(ProcessingSimulationTests.NAMES[i],
        i==5?(float)Math.PI:0,ProcessingSimulationTests.ROUTES[i]));
    scenarios.addAll(Arrays.asList(ProcessingControlTests.SCENARIOS));
    int passes=0;
    try(PrintWriter summary=new PrintWriter(new File(folder,"summary.csv"));
        PrintWriter routes=new PrintWriter(new File(folder,"routes.csv"))) {
      routes.println("scenario,vertex,x_mm,y_mm,initial_yaw_rad");
      summary.println("scenario,success,terminal,seconds,goal_error_mm,remaining_mm,reason,physics_steps,unsupported_left_fraction,unsupported_right_fraction,negative_left_fraction,negative_right_fraction");
      for(ProcessingControlTests.Scenario s:scenarios) {
        for(int j=0;j<s.points.length;j++)routes.printf(Locale.US,"%s,%d,%.12f,%.12f,%.12f%n",s.name,j,s.points[j][0],s.points[j][1],s.initialYaw);
        DigitalTwin app=new DigitalTwin();
        app.g=new processing.awt.PGraphicsJava2D();app.g.setParent(app);app.g.setSize(1,1);
        PImage image=new PImage(420,297,PConstants.RGB);Arrays.fill(image.pixels,0xffffffff);
        DigitalTwin.RobotSimulation_c r=app.new RobotSimulation_c(16,90,image,135,0);
        r.motors=app.new MotorsModel_c() {
          @Override public void update() {
            super.update();
            if(Boolean.getBoolean("test.lowPwmIdeal")) {
              if(left.pwm>0 && left.pwm<MotorCalibration.LEFT[2])left.update(maximumWheelSpeedMmPerMs);
              if(right.pwm>0 && right.pwm<MotorCalibration.RIGHT[2])right.update(maximumWheelSpeedMmPerMs);
            }
          }
        };
        r.motors.setMode(dynamics);
        DigitalTwin.Controller_c c=app.new Controller_c();
        if(kind.equals("factorial") || kind.equals("raw")) {
          ExperimentalTree2Policy policy=new ExperimentalTree2Policy(leaves,(mask&1)!=0,(mask&2)!=0,
            (mask&4)!=0,(mask&8)!=0,(mask&16)!=0,gain);
          policy.rawOnly=kind.equals("raw");c.core=new TwoTreeController(policy);
        } else if(!kind.equals("deployed") && !kind.equals("legacy")) throw new IllegalArgumentException(kind);
        r.resetForRun(0,0,s.initialYaw,0,0);
        ArrayList<PVector> path=new ArrayList<>();for(double[] p:s.points)path.add(new PVector((float)p[0],(float)p[1]));
        if(!c.loadRoute(path))throw new AssertionError(c.status);
        c.setSignal(1);long step=0;
        try(PrintWriter trace=new PrintWriter(new File(folder,s.name+".csv"))) {
          trace.println("t_ms,x_mm,y_mm,yaw,left_pwm,right_pwm,action,progress,target,angle_rad,goal_mm,remaining_mm,target_x_mm,target_y_mm,left_mm_s,right_mm_s,left_count,right_count");
          sample(trace,r,c);
          while(c.running && step<30000) {
            r.advanceTime(10);c.update(r);r.updatePhysics(10);step++;
            if(Math.abs(r.motors.left.pwm)>100 || Math.abs(r.motors.right.pwm)>100)throw new AssertionError("PWM bounds");
            if(step%5==0 || !c.running)sample(trace,r,c);
          }
        }
        double[] end=s.points[s.points.length-1];
        double err=Math.hypot(r.odometry.pose.x-end[0],r.odometry.pose.y-end[1]);
        boolean success=!c.running && c.decision.terminal && err<=5.0;
        if(success)passes++;
        long n=r.motors.physicsUpdates;
        summary.printf(Locale.US,"%s,%b,%b,%.2f,%.9f,%.9f,%s,%d,%.9f,%.9f,%.9f,%.9f%n",s.name,success,c.decision.terminal,step/100.,err,c.decision.features[8]*1000,
          c.running?"timeout":c.status,step,(double)r.motors.unsupportedLeft/n,(double)r.motors.unsupportedRight/n,
          (double)r.motors.negativeLeft/n,(double)r.motors.negativeRight/n);
      }
    }
    System.out.printf(Locale.US,"%s %s mask=%d gain=%.2f strict passes=%d/%d%n",kind,dynamics,mask,gain,passes,scenarios.size());
    if(passes!=scenarios.size())System.exit(2);
  }
}
