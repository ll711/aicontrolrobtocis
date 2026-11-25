import java.io.*;
import java.util.*;
import java.nio.file.*;

public class UserRouteReplay {
  public static void main(String[] args) throws Exception {
    Map<String,ArrayList<PVector>> paths = new LinkedHashMap<>();
    for (String line: Files.readAllLines(Path.of(args[0]))) {
      if(line.startsWith("route,") || line.isBlank()) continue;
      String[] fields=line.split(",");
      paths.computeIfAbsent(fields[0],k->new ArrayList<>()).add(new PVector(Float.parseFloat(fields[1]),Float.parseFloat(fields[2])));
    }
    File folder=new File(args[1]);folder.mkdirs();
    int forward=Integer.parseInt(args[2]),turn=Integer.parseInt(args[3]);
    for (Map.Entry<String,ArrayList<PVector>> entry:paths.entrySet()) {
      String name=entry.getKey();
      DigitalTwin app=new DigitalTwin();
      PImage image=new PImage(420,297,1);Arrays.fill(image.pixels,0xffffffff);
      DigitalTwin.RobotSimulation_c robot=app.new RobotSimulation_c(16,90,image,135,0);
      robot.motors.setMode(args[4]);
      DigitalTwin.Controller_c c=app.new Controller_c();
      c.core=new TwoTreeController(new AblationPolicy(true,true,2,forward,turn));
      robot.resetForRun(0,0,0,0,0);
      if(!c.loadRoute(entry.getValue()))throw new AssertionError(c.status);
      c.setSignal(1);
      try(PrintWriter out=new PrintWriter(new File(folder,name+".csv"))) {
        out.println("t_ms,x_mm,y_mm,yaw_rad,tree1_action,left_pwm,right_pwm,progress,remaining_mm,terminal");
        for(int i=0;c.running && i<30000;i++){
          robot.advanceTime(10);c.update(robot);robot.updatePhysics(10);
          if(i%5==4 || !c.running)
            out.printf(Locale.US,"%d,%.9f,%.9f,%.9f,%s,%.0f,%.0f,%d,%.9f,%b%n",robot.getMillis(),
              robot.odometry.pose.x,robot.odometry.pose.y,robot.odometry.pose.theta,c.decision.name(),
              robot.motors.left.pwm,robot.motors.right.pwm,c.decision.progress,c.decision.features[8]*1000,c.decision.terminal);
        }
      }
    }
  }
}
