import java.io.*;
import java.nio.file.*;
import java.util.*;

/** Headless run of the GUI simulation loop (Simulator.updateRobotModel: advanceTime -> Controller_c.update ->
 * RobotSimulation_c.updatePhysics) with a PhysicalEnvironment, for the equivalence check against
 * tests/offline_sim/FeedbackRollouts. One decision row per 50 ms, written before the physics step, exactly
 * where FeedbackRollouts writes its trace.
 * args: routes.csv twin(uncalibrated|calibrated) environment(ideal|physical) profile(data|s1130) outFolder */
public class GuiEnvRollouts {
  public static void main(String[] a) throws Exception {
    Map<String, List<double[]>> routes = new LinkedHashMap<>();
    for (String line : Files.readAllLines(Paths.get(a[0]))) {
      line = line.replace("﻿", "").trim();
      if (line.isEmpty() || line.startsWith("route,")) continue;
      String[] f = line.split(",");
      routes.computeIfAbsent(f[0], k -> new ArrayList<>()).add(new double[]{Double.parseDouble(f[1]), Double.parseDouble(f[2])});
    }
    File out = new File(a[4]); out.mkdirs();
    int passes = 0;
    try (PrintWriter summary = new PrintWriter(new File(out, "summary.csv"))) {
      summary.println("scenario,success,terminal,seconds,goal_error_mm,reason,decisions");
      for (Map.Entry<String, List<double[]>> e : routes.entrySet()) {
        String name = "team_" + e.getKey();
        // same per-route seed as FeedbackRollouts: pert.seed ^ route name hash
        PhysicalEnvironment env = PhysicalEnvironment.create(a[1], a[2], a[3], 20261130L ^ name.hashCode());
        DigitalTwin app = new DigitalTwin();
        PImage image = new PImage(420, 297, 1); Arrays.fill(image.pixels, 0xffffffff);
        DigitalTwin.RobotSimulation_c r = app.new RobotSimulation_c((float) env.plantRadius, (float) env.plantSeparation, image, 135, 0);
        r.env = env;
        if (env.physical) r.motors.setMode("calibrated");
        DigitalTwin.Controller_c c = app.new Controller_c();
        r.resetForRun(0, 0, 0, 0, 0);
        ArrayList<PVector> path = new ArrayList<>();
        for (double[] p : e.getValue()) path.add(new PVector((float) ((float) p[0] / 1.0), (float) ((float) p[1] / 1.0)));
        if (!c.loadRoute(path)) throw new AssertionError(c.status);
        c.setSignal(1);
        long step = 0; int decisions = 0;
        try (PrintWriter trace = new PrintWriter(new File(out, name + ".csv"))) {
          trace.println("t_ms,x_mm,y_mm,yaw,est_x_mm,est_y_mm,est_yaw,action,left_cmd,right_cmd,left_count,right_count");
          while (c.running && step < 30000) {
            r.advanceTime(10);
            long before = c.lastModelMs;
            c.update(r);
            if (c.lastModelMs != before) {
              decisions++;
              trace.printf(Locale.US, "%d,%.6f,%.6f,%.9f,%.6f,%.6f,%.9f,%s,%d,%d,%d,%d%n", r.getMillis(), r.odometry.pose.x, r.odometry.pose.y,
                r.odometry.pose.theta, env.physical ? env.ex : r.odometry.pose.x, env.physical ? env.ey : r.odometry.pose.y,
                env.physical ? env.eth : r.odometry.pose.theta, c.decision.name(), c.decision.valid ? c.decision.left : 0,
                c.decision.valid ? c.decision.right : 0, (long) Math.floor(r.odometry.encoders.left), (long) Math.floor(r.odometry.encoders.right));
            }
            r.updatePhysics(10); step++;
          }
        }
        double[] end = e.getValue().get(e.getValue().size() - 1);
        double err = Math.hypot(r.odometry.pose.x - end[0], r.odometry.pose.y - end[1]);
        boolean success = !c.running && c.decision.terminal && err <= 5.0;
        if (success) passes++;
        summary.printf(Locale.US, "%s,%b,%b,%.2f,%.6f,%s,%d%n", name, success, c.decision.terminal, step / 100.0, err,
          c.running ? "timeout" : c.status, decisions);
      }
    }
    System.out.printf(Locale.US, "GUI loop %s %s %s passes=%d/%d%n", a[1], a[2], a[3], passes, routes.size());
  }
}
