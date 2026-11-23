import processing.core.*;
import java.util.*;
import java.io.*;
import java.nio.file.*;

/** Open-loop identical PWM replay through the real Processing motor/odometry
 * classes. Commands use zero-order hold, applied on the next 10 ms tick.
 * Observed encoder-derived pose is input data, never simulated ground truth.
 */
public class ProcessingMotorReplay {
  public static void main(String[] args) throws Exception {
    List<String> lines=Files.readAllLines(Path.of(args[0]));
    double[][] schedule=new double[lines.size()-1][];
    for(int i=1;i<lines.size();i++) {
      String[] p=lines.get(i).split(",");schedule[i-1]=new double[p.length];
      for(int j=0;j<p.length;j++)schedule[i-1][j]=Double.parseDouble(p[j]);
    }
    DigitalTwin app=new DigitalTwin();app.g=new processing.awt.PGraphicsJava2D();app.g.setParent(app);app.g.setSize(1,1);
    PImage image=new PImage(420,297,PConstants.RGB);Arrays.fill(image.pixels,0xffffffff);
    DigitalTwin.RobotSimulation_c r=app.new RobotSimulation_c(16,90,image,135,0);
    r.motors.setMode(args[1]);r.resetForRun(0,0,(float)schedule[0][3],0,0);
    try(PrintWriter out=new PrintWriter(args[2])) {
      out.println("t_ms,left_pwm,right_pwm,left_mm_s,right_mm_s,x_mm,y_mm,yaw,left_count,right_count");
      int index=0;int duration=(int)Math.ceil(schedule[schedule.length-1][0]/10)*10;
      for(int t=0;t<=duration;t+=10) {
        int intervalStart=Math.max(0,t-10);
        while(index+1<schedule.length && schedule[index+1][0]<=intervalStart)index++;
        r.setMotorPWM((float)schedule[index][1],(float)schedule[index][2]);
        if(t>0){r.advanceTime(10);r.updatePhysics(10);}
        out.printf(Locale.US,"%d,%.0f,%.0f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f%n",t,
          r.motors.left.pwm,r.motors.right.pwm,r.motors.left.speedMmPerMs*1000,r.motors.right.speedMmPerMs*1000,
          r.odometry.pose.x,r.odometry.pose.y,r.odometry.pose.theta,r.odometry.encoders.left,r.odometry.encoders.right);
      }
    }
  }
}
