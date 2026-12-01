import java.io.*;
import java.util.*;

/** Open-loop replay of logged physical motor commands through the DigitalTwin
 * motor/odometry models (ideal | calibrated | deadzone). Starts from the logged
 * pose at START, holds each logged command until the next log row (10 ms
 * physics), and prints the model yaw/encoders at every log timestamp.
 * args: physical.csv dynamics out.csv */
public class PhysicalCommandReplay {
  public static void main(String[] a) throws Exception {
    List<double[]> rows=new ArrayList<>();
    try(BufferedReader in=new BufferedReader(new FileReader(a[0]))){
      String line=in.readLine();
      while((line=in.readLine())!=null){
        if(line.trim().isEmpty())continue;
        String[] f=line.split(",");double[] v=new double[f.length];
        for(int i=0;i<f.length;i++)v[i]=Double.parseDouble(f[i]);rows.add(v);
      }
    }
    int start=-1,end=-1;
    for(int i=0;i<rows.size();i++){if(rows.get(i)[13]==1){if(start<0)start=i;end=i;}}
    DigitalTwin app=new DigitalTwin();
    PImage image=new PImage(420,297,1);Arrays.fill(image.pixels,0xffffffff);
    DigitalTwin.RobotSimulation_c r=app.new RobotSimulation_c(16,90,image,135,0);
    r.motors.setMode(a[1]);
    double[] s0=rows.get(start-1);
    r.resetForRun((float)s0[1],(float)s0[2],(float)s0[3],0,0);
    try(PrintWriter out=new PrintWriter(a[2])){
      out.println("t_ms,left_pwm,right_pwm,model_x_mm,model_y_mm,model_yaw_rad,model_left_count,model_right_count,model_left_mm_s,model_right_mm_s,logged_yaw_rad,logged_left_count,logged_right_count");
      double t=s0[0]; double[] el={s0[6],s0[7]};
      for(int i=start;i<=end+1 && i<rows.size();i++){
        double[] cmd=rows.get(i-1), now=rows.get(i);
        r.setMotorPWM((float)cmd[4],(float)cmd[5]);
        while(t+10<=now[0]+1e-9){r.updatePhysics(10);t+=10;}
        out.printf(Locale.US,"%d,%d,%d,%.4f,%.4f,%.6f,%.3f,%.3f,%.3f,%.3f,%.6f,%d,%d%n",(long)now[0],(int)cmd[4],(int)cmd[5],
          r.odometry.pose.x,r.odometry.pose.y,r.odometry.pose.theta,r.odometry.encoders.left,r.odometry.encoders.right,
          r.motors.left.speedMmPerMs*1000,r.motors.right.speedMmPerMs*1000,now[3],(long)(now[6]-el[0]),(long)(now[7]-el[1]));
      }
    }
  }
}
