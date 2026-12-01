import java.io.*;
import java.util.*;

/** Open-loop replay of logged physical motor commands through ONE Digital Twin plant
 * (uncalibrated or calibrated). Compatibility layer for the "Not calibrated" study:
 * the same code as tests/offline_sim/PhysicalCommandReplay.java except that the plant
 * geometry (wheel radius, wheel separation) is an argument instead of the hard-coded
 * 16 / 90 mm. No parameter is fitted here.
 *
 * Each logged command is held until the next log row (10 ms physics). Start = the row
 * before the first row with t_ms >= t0; end = last row with t_ms <= t1 plus 750 ms.
 * The twin starts from the logged pose and the logged encoder counts.
 *
 * args: physical.csv dynamics(ideal|calibrated) out.csv radius_mm separation_mm t0_ms t1_ms */
public class TwinReplay {
  public static void main(String[] a) throws Exception {
    List<double[]> rows = new ArrayList<>();
    try (BufferedReader in = new BufferedReader(new FileReader(a[0]))) {
      String line = in.readLine();
      while ((line = in.readLine()) != null) {
        if (line.trim().isEmpty()) continue;
        String[] f = line.split(",");
        double[] v = new double[f.length];
        for (int i = 0; i < f.length; i++) v[i] = Double.parseDouble(f[i]);
        rows.add(v);
      }
    }
    float radius = Float.parseFloat(a[3]), separation = Float.parseFloat(a[4]);
    long t0 = Long.parseLong(a[5]), t1 = Long.parseLong(a[6]);
    int first = -1, last = -1;
    for (int i = 0; i < rows.size() && first < 0; i++) {
      double t = rows.get(i)[0];
      if (t >= t0 && t <= t1) first = i;
    }
    if (first < 0) throw new IllegalArgumentException("no log row inside the window");
    last = first;  // contiguous rows only (some logs restart t_ms)
    while (last + 1 < rows.size() && rows.get(last + 1)[0] >= rows.get(last)[0] && rows.get(last + 1)[0] <= t1 + 750) last++;
    int start = Math.max(0, first - 1);
    DigitalTwin app = new DigitalTwin();
    PImage image = new PImage(420, 297, 1); Arrays.fill(image.pixels, 0xffffffff);
    DigitalTwin.RobotSimulation_c r = app.new RobotSimulation_c(radius, separation, image, 135, 0);
    r.motors.setMode(a[1]);
    double[] s0 = rows.get(start);
    r.resetForRun((float) s0[1], (float) s0[2], (float) s0[3], (float) s0[6], (float) s0[7]);
    try (PrintWriter out = new PrintWriter(a[2])) {
      out.println("t_ms,left_pwm,right_pwm,model_x_mm,model_y_mm,model_yaw_rad,model_left_count,model_right_count,"
        + "model_left_mm_s,model_right_mm_s,logged_x_mm,logged_y_mm,logged_yaw_rad,logged_left_count,logged_right_count");
      double t = s0[0];
      out.printf(Locale.US, "%d,%d,%d,%.4f,%.4f,%.6f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.6f,%d,%d%n", (long) s0[0], 0, 0,
        r.odometry.pose.x, r.odometry.pose.y, r.odometry.pose.theta, r.odometry.encoders.left, r.odometry.encoders.right,
        0.0, 0.0, s0[1], s0[2], s0[3], (long) s0[6], (long) s0[7]);
      for (int i = start + 1; i <= last && i < rows.size(); i++) {
        double[] cmd = rows.get(i - 1), now = rows.get(i);
        r.setMotorPWM((float) cmd[4], (float) cmd[5]);
        while (t + 10 <= now[0] + 1e-9) { r.updatePhysics(10); t += 10; }
        out.printf(Locale.US, "%d,%d,%d,%.4f,%.4f,%.6f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.6f,%d,%d%n", (long) now[0], (int) cmd[4], (int) cmd[5],
          r.odometry.pose.x, r.odometry.pose.y, r.odometry.pose.theta, r.odometry.encoders.left, r.odometry.encoders.right,
          r.motors.left.speedMmPerMs * 1000, r.motors.right.speedMmPerMs * 1000, now[1], now[2], now[3], (long) now[6], (long) now[7]);
      }
    }
  }
}
