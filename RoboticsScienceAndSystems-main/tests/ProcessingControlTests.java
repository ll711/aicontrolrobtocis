import processing.core.*;
import java.io.*;
import java.util.*;

/** Targeted closed-loop control scenarios run through the compiled DigitalTwin classes.
 *
 * Focuses on turn direction sign conventions, small-angle corrections, consecutive
 * turns, recovery after a turn and fine corrections close to the endpoint. Every
 * scenario uses the same 10 ms physics / 50 ms control cycle as the sketch.
 */
public class ProcessingControlTests {
  static final class Scenario {
    final String name; final float initialYaw; final double[][] points;
    Scenario(String name, float initialYaw, double[][] points) {
      this.name = name; this.initialYaw = initialYaw; this.points = points;
    }
  }
  static final double DEG = Math.PI / 180.0;

  static double[][] route(double... xy) {
    double[][] points = new double[xy.length / 2][2];
    for (int i = 0; i < points.length; i++) { points[i][0] = xy[2 * i]; points[i][1] = xy[2 * i + 1]; }
    return points;
  }

  /** A straight 200 mm run followed by a turn of the given exterior angle. */
  static double[][] cornerThenStraight(double turnDegrees, double runMm) {
    double angle = turnDegrees * DEG;
    return route(0, 0, runMm, 0,
      runMm + runMm * Math.cos(angle), runMm * Math.sin(angle));
  }

  static final Scenario[] SCENARIOS = {
    new Scenario("cw_90", 0, cornerThenStraight(-90, 200)),
    new Scenario("cw_75", 0, cornerThenStraight(-75, 200)),
    new Scenario("ccw_75", 0, cornerThenStraight(75, 200)),
    new Scenario("small_plus_5", 0, cornerThenStraight(-5, 250)),
    new Scenario("small_minus_5", 0, cornerThenStraight(5, 250)),
    new Scenario("zigzag_turns", 0, route(0, 0, 150, 0,
      150 + 150 * Math.cos(60 * DEG), 150 * Math.sin(60 * DEG),
      150 + 150 * Math.cos(60 * DEG) + 150 * Math.cos(-60 * DEG),
      150 * Math.sin(60 * DEG) + 150 * Math.sin(-60 * DEG),
      150 + 150 * Math.cos(60 * DEG) + 150 * Math.cos(-60 * DEG) + 150,
      150 * Math.sin(60 * DEG) + 150 * Math.sin(-60 * DEG))),
    new Scenario("turn_then_straight", 0, route(0, 0, 180, 0, 180, 180, 420, 180)),
    new Scenario("near_goal_offset", 0, route(0, 0, 300, 0, 420, 4)),
    new Scenario("rotate_start_90", (float)(Math.PI / 2), route(0, 0, 250, 0))
  };

  public static void main(String[] args) throws Exception {
    File folder = new File(args[0]);
    folder.mkdirs();
    int successes = 0;
    try (PrintWriter summary = new PrintWriter(new File(folder, "control_summary.csv"))) {
      summary.println("scenario,success,terminal,seconds,goal_error_mm,remaining_mm,reason,"
        + "forward_rows,rotate_rows,stop_rows,reverse_rows,pwm_sign_flips");
      for (Scenario scenario : SCENARIOS) {
        DigitalTwin app = new DigitalTwin();
        app.g = new processing.awt.PGraphicsJava2D();
        app.g.setParent(app); app.g.setSize(1, 1);
        PImage image = new PImage(420, 297, PConstants.RGB);
        Arrays.fill(image.pixels, 0xffffffff);
        DigitalTwin.RobotSimulation_c robot = app.new RobotSimulation_c(16, 90, image, 135, 0);
        DigitalTwin.Controller_c control = app.new Controller_c();
        robot.resetForRun(0, 0, scenario.initialYaw, 0, 0);
        ArrayList<PVector> points = new ArrayList<>();
        for (double[] p : scenario.points) points.add(new PVector((float)p[0], (float)p[1]));
        if (!control.loadRoute(points)) throw new AssertionError(scenario.name + ": " + control.status);
        control.setSignal(1);
        int forwardRows = 0, rotateRows = 0, stopRows = 0, reverseRows = 0, flips = 0;
        int previousSign = 0;
        long step = 0;
        try (PrintWriter trace = new PrintWriter(new File(folder, scenario.name + ".csv"))) {
          trace.println("t_ms,x_mm,y_mm,yaw_rad,left_pwm,right_pwm,tree1_action,"
            + "angle_rad,goal_mm,remaining_mm,progress");
          while (control.running && step < 30000) {
            robot.advanceTime(10); control.update(robot); robot.updatePhysics(10); step++;
            if (Math.abs(robot.motors.left.pwm) > 100 || Math.abs(robot.motors.right.pwm) > 100)
              throw new AssertionError("PWM bounds in " + scenario.name);
            if (step % 5 == 0) {
              String action = control.decision.name();
              if ("FORWARD".equals(action)) forwardRows++;
              else if ("ROTATE".equals(action)) rotateRows++;
              else if ("REVERSE".equals(action)) reverseRows++;
              else stopRows++;
              int difference = (int)robot.motors.right.pwm - (int)robot.motors.left.pwm;
              int sign = Integer.signum(difference);
              if (sign != 0) {
                if (previousSign != 0 && sign != previousSign) flips++;
                previousSign = sign;
              }
              trace.printf(Locale.US, "%d,%.9f,%.9f,%.9f,%.0f,%.0f,%s,%.9f,%.6f,%.6f,%d%n",
                robot.getMillis(), robot.odometry.pose.x, robot.odometry.pose.y,
                robot.odometry.pose.theta, robot.motors.left.pwm, robot.motors.right.pwm,
                action, control.decision.angle,
                control.decision.features[7] * 1000.0,
                control.decision.features[8] * 1000.0, control.decision.progress);
            }
          }
        }
        double[] end = scenario.points[scenario.points.length - 1];
        double error = Math.hypot(robot.odometry.pose.x - end[0], robot.odometry.pose.y - end[1]);
        boolean success = !control.running && control.decision.terminal && error <= 5.1;
        if (success) successes++;
        String row = String.format(Locale.US, "%s,%b,%b,%.2f,%.6f,%.6f,%s,%d,%d,%d,%d,%d",
          scenario.name, success, control.decision.terminal, step / 100.0, error,
          control.decision.features[8] * 1000.0,
          control.running ? "timeout" : control.status, forwardRows, rotateRows, stopRows,
          reverseRows, flips);
        summary.println(row);
        System.out.println(row);
      }
    }
    System.out.println("Control scenario success: " + successes + "/" + SCENARIOS.length);
    if (successes != SCENARIOS.length) System.exit(2);
  }
}
