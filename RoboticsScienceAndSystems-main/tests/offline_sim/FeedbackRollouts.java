import java.io.*;
import java.lang.reflect.*;
import java.nio.file.*;
import java.util.*;

/** Headless closed-loop rollouts of the DigitalTwin with a separated TRUE state and
 * SENSOR (controller) state.
 *
 * Uses the real DigitalTwin motor/odometry classes and TwoTreeController. The control
 * loop mirrors DigitalTwin/Controller.pde (10 ms physics, 50 ms decisions, integer
 * encoder feedback); with every perturbation off and est=exact it reproduces
 * OfflineRollouts trace-for-trace. The controller never reads the true pose unless
 * est=exact is requested (historical comparability only). Never talks to hardware.
 *
 * args: policy dynamics outputFolder
 *   policy   = deployed | ablation:<cos>:<speedScale>:<feasibility 0/1/2>:<forwardPwm>:<rotateLimit>
 *   dynamics = ideal | calibrated | deadzone (dead zone via -Dstiction.*)
 * properties (all optional; defaults reproduce the historical harness):
 *   variant = ORIGINAL | DIRECTION_FIX | LATEST   TwoTreeController.setVariant (if the class has it)
 *   truth.radius / truth.separation   true robot geometry in mm (default 16 / 90)
 *   est = exact | counts               controller pose: true float pose (historical) or
 *                                      integer-count odometry exactly like the firmware
 *   est.radius / est.separation        geometry of the counts estimator (default 16 / 90)
 *   est.leftScale / est.rightScale     per-wheel encoder distance error of the estimator
 *   pert.yawNoiseDeg / pert.xyNoiseMm  Gaussian noise on the controller pose (per decision)
 *   pert.yawBiasDeg / pert.yawDriftDegS constant offset / linear drift of the sensed heading
 *   pert.glitchProb / pert.glitchDeg   single-decision heading spikes
 *   pert.delayDecisions                controller sees pose and counts k decisions late
 *   pert.jitterMs                      decision period drawn from {50-j, 50, 50+j}
 *   pert.actuationDelayMs              motor command reaches the wheels this much later
 *   pert.leftGain                      left wheel speed multiplier (actuation asymmetry)
 *   pert.reverseMirror=k               negative PWM speed = -k * forward map (non-ideal models)
 *   pert.slipProb / pert.slipMax       per 10 ms step and wheel: true travel x (1 - U(0,max));
 *                                      the encoder still counts the commanded rotation
 *   pert.dropoutProb                   per decision: encoder read fails -> firmware safe stop
 *   pert.seed                          random seed (default 20261130)
 *   dz.model=on                        SIM-ONLY extended wheel model (see WheelDZ): direction-specific
 *                                      start / sustain thresholds, breakaway time, random break-away tail,
 *                                      first-order speed lag (coast). Parameters dz.* (defaults = the
 *                                      real-data medians of experiments/tree2_deadzone_compensation).
 *   dz.<wheel>.pivot.start/.sustain    LOAD-DEPENDENT thresholds (real-vehicle feedback round): used while
 *   dz.<wheel>.spin.start/.sustain     the OTHER wheel is commanded 0 (one-wheel pivot) or the opposite
 *                                      sign (spin in place). Defaults = the straight thresholds, so the
 *                                      model is unchanged unless they are set. Interval values from the
 *                                      2026-11-30 ground logs: experiments/real_vehicle_feedback_control_v2.
 *   start.x_mm / start.y_mm            robot start position (default 0, 0) for reconstructed ground routes
 *   routes = bench | team | all        team vertices from -Dteam.routes=<csv>
 */
public class FeedbackRollouts {
  static double prop(String k, double d) { return Double.parseDouble(System.getProperty(k, String.valueOf(d))); }

  /** SIM-ONLY wheel dead-zone model (a hypothesis with data-derived defaults, not a calibration).
   * Forward speed map = DigitalTwin MotorCalibration; reverse = mirrored forward map x dz.reverseScale
   * (route logs: reverse speed 0.9-1.0 x forward). A wheel at rest needs |PWM| >= its break-away threshold
   * (start + random tail drawn once per rest period) held for dz.breakawayMs; a turning wheel keeps turning
   * while |PWM| >= sustain in the same direction. Speed follows the map with time constant dz.tauMs
   * (coast after a zero command). */
  static final class WheelDZ {
    final double startF, sustainF, startR, sustainR, tailProb, tailMax, breakMs, tauMs, revScale; final boolean left;
    final double startP, sustainP, startS, sustainS;  // one-wheel pivot / spin-in-place (load-dependent)
    double tail;
    boolean moving = false; int sign = 0; double held = 0, v = 0, thrF, thrR, stuckMs = 0; final Random rng;
    WheelDZ(String w, boolean left, Random rng) {
      this.left = left; this.rng = rng;
      startF = prop("dz." + w + ".fwd.start", left ? 23 : 25); sustainF = prop("dz." + w + ".fwd.sustain", left ? 20 : 23);
      startR = prop("dz." + w + ".rev.start", startF); sustainR = prop("dz." + w + ".rev.sustain", sustainF);
      tailProb = prop("dz." + w + ".tailProb", left ? 0.07 : 0.15); tailMax = prop("dz.tailMax", 11);
      breakMs = prop("dz.breakawayMs", 30); tauMs = prop("dz.tauMs", 25); revScale = prop("dz.reverseScale", 1.0);
      startP = prop("dz." + w + ".pivot.start", Double.NaN); sustainP = prop("dz." + w + ".pivot.sustain", Double.NaN);
      startS = prop("dz." + w + ".spin.start", Double.NaN); sustainS = prop("dz." + w + ".spin.sustain", Double.NaN);
      newRest();
    }
    void newRest() {
      thrF = startF + (rng.nextDouble() < tailProb ? 1 + rng.nextDouble() * (tailMax - 1) : 0);
      thrR = startR + (rng.nextDouble() < tailProb ? 1 + rng.nextDouble() * (tailMax - 1) : 0);
      tail = (thrF - startF);
      held = 0;
    }
    /** Load case from the pair of commands: 0 straight/arc, 1 one-wheel pivot (other wheel at 0), 2 spin. */
    static int loadCase(double pwm, double other) {
      if (pwm == 0) return 0;
      if (other == 0) return 1;
      return (pwm > 0) != (other > 0) ? 2 : 0;
    }
    double startFor(int s, int lc) {
      if (lc == 1 && !Double.isNaN(startP)) return startP + tail;
      if (lc == 2 && !Double.isNaN(startS)) return startS + tail;
      return s > 0 ? thrF : thrR;
    }
    double sustainFor(int s, int lc) {
      if (lc == 1 && !Double.isNaN(sustainP)) return sustainP;
      if (lc == 2 && !Double.isNaN(sustainS)) return sustainS;
      return s > 0 ? sustainF : sustainR;
    }
    /** @return wheel travel in mm during dt ms */
    double step(double pwm, double dt) { return step(pwm, pwm, dt); }
    double step(double pwm, double other, double dt) {
      int s = pwm > 0 ? 1 : pwm < 0 ? -1 : 0; double m = Math.abs(pwm);
      int lc = loadCase(pwm, other);
      if (moving && (s != sign || m < sustainFor(sign, lc))) { moving = false; newRest(); }
      if (!moving) {
        if (s != 0 && m >= startFor(s, lc)) { held += dt; if (held >= breakMs) { moving = true; sign = s; } }
        else held = 0;
        if (s != 0 && !moving) stuckMs += dt;
      }
      double target = 0;
      if (moving) target = s > 0 ? MotorCalibration.speedMmS(m, left) : -revScale * MotorCalibration.speedMmS(m, left);
      v += (target - v) * (1 - Math.exp(-dt / tauMs));
      if (!moving && Math.abs(v) < 0.5) v = 0;
      return v * dt / 1000.0;
    }
  }

  static final class Route { String name; double[][] pts; float yaw; Route(String n,double[][] p,float y){name=n;pts=p;yaw=y;} }

  static List<Route> routes() throws IOException {
    String which = System.getProperty("routes", "all");
    List<Route> out = new ArrayList<>();
    if (!which.equals("team"))
      for (int s = 0; s < OfflineRollouts.NAMES.length; s++)
        out.add(new Route(OfflineRollouts.NAMES[s], OfflineRollouts.ROUTES[s], OfflineRollouts.YAW[s]));
    if (!which.equals("bench")) {
      Map<String, List<double[]>> team = new LinkedHashMap<>();
      for (String line : Files.readAllLines(Paths.get(System.getProperty("team.routes")))) {
        line = line.replace("﻿", "").trim();
        if (line.isEmpty() || line.startsWith("route,")) continue;
        String[] f = line.split(",");
        team.computeIfAbsent(f[0], k -> new ArrayList<>()).add(new double[]{Double.parseDouble(f[1]), Double.parseDouble(f[2])});
      }
      for (Map.Entry<String, List<double[]>> e : team.entrySet())
        out.add(new Route("team_" + e.getKey(), e.getValue().toArray(new double[0][]), 0f));
    }
    return out;
  }

  // Optional fields (absent in the 127c76f baseline build) are read reflectively.
  static double fd(Object o, String f, double def) {
    try { return ((Number) o.getClass().getField(f).get(o)).doubleValue(); } catch (ReflectiveOperationException e) { return def; }
  }
  static boolean fb(Object o, String f) {
    try { return o.getClass().getField(f).getBoolean(o); } catch (ReflectiveOperationException e) { return false; }
  }

  public static void main(String[] a) throws Exception {
    String spec = a[0], dynamics = a[1]; File folder = new File(a[2]); folder.mkdirs();
    final float truthR = (float) prop("truth.radius", 16), truthB = (float) prop("truth.separation", 90);
    final boolean counts = System.getProperty("est", "exact").equals("counts");
    final double estR = prop("est.radius", 16), estB = prop("est.separation", 90), cpr = 358.3;
    final double estLs = prop("est.leftScale", 1), estRs = prop("est.rightScale", 1);
    final double yawNoise = Math.toRadians(prop("pert.yawNoiseDeg", 0)), xyNoise = prop("pert.xyNoiseMm", 0);
    final double yawBias = Math.toRadians(prop("pert.yawBiasDeg", 0)), yawDrift = Math.toRadians(prop("pert.yawDriftDegS", 0));
    final double glitchProb = prop("pert.glitchProb", 0), glitch = Math.toRadians(prop("pert.glitchDeg", 30));
    final int delay = (int) prop("pert.delayDecisions", 0), jitter = (int) prop("pert.jitterMs", 0);
    final int actDelay = (int) prop("pert.actuationDelayMs", 0);
    final double leftGain = prop("pert.leftGain", 1), reverseMirror = prop("pert.reverseMirror", 0);
    final double slipProb = prop("pert.slipProb", 0), slipMax = prop("pert.slipMax", 0);
    final double dropoutProb = prop("pert.dropoutProb", 0);
    final boolean dzModel = System.getProperty("dz.model", "off").equals("on");
    final boolean slip = slipProb > 0 && slipMax > 0;
    final String variant = System.getProperty("variant", "");
    Method timedStep = null, setVariant = null;
    for (Method m : TwoTreeController.class.getMethods()) {
      if (m.getName().equals("step") && m.getParameterCount() == 7) timedStep = m;
      if (m.getName().equals("setVariant")) setVariant = m;
    }
    if (!variant.isEmpty() && setVariant == null) throw new IllegalStateException("this controller build has no setVariant");
    int passes = 0;
    List<Route> rs = routes();
    try (PrintWriter summary = new PrintWriter(new File(folder, "summary.csv"));
         PrintWriter routesOut = new PrintWriter(new File(folder, "routes.csv"))) {
      routesOut.println("scenario,vertex,x_mm,y_mm,initial_yaw_rad");
      summary.println("scenario,success,success_est,terminal,seconds,goal_error_mm,goal_error_est_mm,remaining_mm,reason,decisions,timed_step,step_us_mean,step_us_max,safe_stop,stuck_ms_left,stuck_ms_right");
      for (Route route : rs) {
        double[][] pts = route.pts;
        for (int j = 0; j < pts.length; j++)
          routesOut.printf(Locale.US, "%s,%d,%.12f,%.12f,%.12f%n", route.name, j, pts[j][0], pts[j][1], route.yaw);
        Random rng = new Random((long) prop("pert.seed", 20261130) ^ route.name.hashCode());
        DigitalTwin app = new DigitalTwin();
        PImage image = new PImage(420, 297, 1); Arrays.fill(image.pixels, 0xffffffff);
        DigitalTwin.RobotSimulation_c r = app.new RobotSimulation_c(truthR, truthB, image, 135, 0);
        r.motors.setMode(dynamics);
        TwoTreeController core = spec.equals("deployed") ? new TwoTreeController() : new TwoTreeController(OfflineRollouts.policy(spec));
        if (!variant.isEmpty()) {
          Class<?> vc = Class.forName("TwoTreeController$Variant");
          setVariant.invoke(core, Enum.valueOf(vc.asSubclass(Enum.class), variant));
        }
        AblationPolicy.lastStatus = 0;
        r.resetForRun((float) prop("start.x_mm", 0), (float) prop("start.y_mm", 0), route.yaw, 0, 0);  // same start as OfflineRollouts and UserRouteReplay
        double[][] m = new double[pts.length][2];
        for (int j = 0; j < pts.length; j++) { m[j][0] = (float) pts[j][0] / 1000.0d; m[j][1] = (float) pts[j][1] / 1000.0d; }
        if (!core.loadPath(m)) throw new AssertionError(core.error);
        core.reset();
        final float mmPerCount = (float) (2 * Math.PI * truthR / cpr);
        float encL = 0, encR = 0;
        WheelDZ dzL = dzModel ? new WheelDZ("left", true, rng) : null, dzR = dzModel ? new WheelDZ("right", false, rng) : null;            // encoder accumulators when slip separates them from true travel
        double ex = r.odometry.pose.x, ey = r.odometry.pose.y, eth = r.odometry.pose.theta;
        long prevCL = 0, prevCR = 0;
        ArrayDeque<double[]> history = new ArrayDeque<>();
        ArrayDeque<long[]> pending = new ArrayDeque<>();  // actuation delay queue: {due_ms, left, right}
        boolean running = true, countsValid = false, safeStop = false; long decisionL = 0, decisionR = 0;
        long lastUpdate = 0, lastModel = 0, period = 50, step = 0; int decisions = 0;
        int cmdL = 0, cmdR = 0;
        double stepNsSum = 0, stepNsMax = 0;
        TwoTreeController.Decision d = new TwoTreeController.Decision();
        String status = "Running";
        double prevTx = r.odometry.pose.x, prevTy = r.odometry.pose.y, prevTth = r.odometry.pose.theta;
        try (PrintWriter trace = new PrintWriter(new File(folder, route.name + ".csv"))) {
          trace.println("t_ms,x_mm,y_mm,yaw,est_x_mm,est_y_mm,est_yaw,target_heading_ccw,action,supervisor,angle_rad,predicted_rad,rate_cw_rad_s,rate_valid,tree1_speed,lookahead_mm,progress,target,target_x_mm,target_y_mm,goal_mm,remaining_mm,left_pwm,right_pwm,left_cmd,right_cmd,left_mm_s,right_mm_s,left_count,right_count,feasibility_status,v_true_mm_s,w_true_rad_s,step_us,running,left_stuck,right_stuck");
          // With actuation delay, commands already sent (including the final STOP) still play out.
          while ((running || !pending.isEmpty()) && step < 30000) {
            r.advanceTime(10); step++;
            long now = r.getMillis();
            // --- controller (mirror of Controller.pde) ---
            if (now - lastUpdate >= 10) {
              lastUpdate = now;
              long cl = (long) Math.floor(slip ? encL : r.odometry.encoders.left), cr = (long) Math.floor(slip ? encR : r.odometry.encoders.right);
              if (counts) {  // firmware odometry update every 10 ms cycle
                double dl = (cl - prevCL) * 2 * Math.PI * estR / cpr * estLs, dr = (cr - prevCR) * 2 * Math.PI * estR / cpr * estRs;
                prevCL = cl; prevCR = cr;
                double dist = (dl + dr) / 2;
                ex += dist * Math.cos(eth); ey += dist * Math.sin(eth); eth += (dr - dl) / estB;
              }
              if (running && now - lastModel >= period) {
                lastModel = now;
                if (jitter > 0) period = 50 + (rng.nextInt(3) - 1) * jitter;
                if (dropoutProb > 0 && rng.nextDouble() < dropoutProb) {
                  // Firmware: encoder acquisition failure -> stopWithError (motors 0, route must be re-uploaded).
                  running = false; safeStop = true; status = "encoder failure: safe stop"; cmdL = cmdR = 0;
                  if (actDelay > 0) pending.addLast(new long[]{now + actDelay, 0, 0}); else r.setMotorPWM(0, 0);
                } else {
                double px, py, pth;
                if (counts) { px = ex; py = ey; pth = eth; }
                else { px = r.odometry.pose.x; py = r.odometry.pose.y; pth = r.odometry.pose.theta; }
                history.addLast(new double[]{px, py, pth, cl, cr});
                while (history.size() > delay + 1) history.removeFirst();
                double[] seen = history.peekFirst();
                double sx = seen[0], sy = seen[1], sth = seen[2];
                if (yawBias != 0 || yawDrift != 0) sth += yawBias + yawDrift * now / 1000.0;
                if (yawNoise > 0) sth += rng.nextGaussian() * yawNoise;
                if (glitchProb > 0 && rng.nextDouble() < glitchProb) sth += glitch;
                if (xyNoise > 0) { sx += rng.nextGaussian() * xyNoise; sy += rng.nextGaussian() * xyNoise; }
                long fl = (long) seen[3], fr = (long) seen[4];
                MotorFeasibility.Feedback feedback = new MotorFeasibility.Feedback(countsValid, (int) (fl - decisionL), (int) (fr - decisionR));
                decisionL = fl; decisionR = fr; countsValid = true;
                // Tree2 uses the last WRITTEN command (firmware getLeftMotorPWM), not the delayed one.
                int pl = actDelay > 0 ? cmdL : (int) r.motors.left.pwm, pr = actDelay > 0 ? cmdR : (int) r.motors.right.pwm;
                long t0 = System.nanoTime();
                if (timedStep != null)
                  d = (TwoTreeController.Decision) timedStep.invoke(core, sx / 1000.0d, sy / 1000.0d, sth, pl, pr, feedback, now);
                else d = core.step(sx / 1000.0d, sy / 1000.0d, sth, pl, pr, feedback);
                double ns = System.nanoTime() - t0; stepNsSum += ns; stepNsMax = Math.max(stepNsMax, ns);
                decisions++;
                int outL = d.valid ? d.left : 0, outR = d.valid ? d.right : 0;
                if (!d.valid) { running = false; status = core.error; }
                else if (d.action == TreeModels.STOP) { running = false; status = d.terminal ? "Reached endpoint" : "Tree1 STOP before geometric endpoint"; }
                cmdL = outL; cmdR = outR;
                if (actDelay > 0) pending.addLast(new long[]{now + actDelay, outL, outR}); else r.setMotorPWM(outL, outR);
                double dx = r.odometry.pose.x - prevTx, dy = r.odometry.pose.y - prevTy, th = r.odometry.pose.theta;
                double v = Math.hypot(dx, dy) / 0.05;
                if (dx * Math.cos(th) + dy * Math.sin(th) < 0) v = -v;
                double w = (th - prevTth) / 0.05;
                prevTx = r.odometry.pose.x; prevTy = r.odometry.pose.y; prevTth = th;
                trace.printf(Locale.US, "%d,%.6f,%.6f,%.9f,%.6f,%.6f,%.9f,%.9f,%s,%d,%.9f,%.9f,%.6f,%d,%.6f,%.3f,%d,%d,%.4f,%.4f,%.6f,%.6f,%d,%d,%d,%d,%.4f,%.4f,%d,%d,%d,%.3f,%.6f,%.2f,%d,%d,%d%n",
                  now, r.odometry.pose.x, r.odometry.pose.y, r.odometry.pose.theta, sx, sy, sth, -fd(d, "targetHeading", Double.NaN), d.name(),
                  (int) fd(d, "supervisor", 0), d.angle, fd(d, "predicted", d.angle), fd(d, "headingRate", 0), fb(d, "rateValid") ? 1 : 0,
                  fd(d, "tree1Speed", 1), fd(d, "lookahead", 0.02) * 1000, d.progress, d.target, d.targetX * 1000, d.targetY * 1000,
                  d.features[7] * 1000, d.features[8] * 1000, (int) r.motors.left.pwm, (int) r.motors.right.pwm, outL, outR,
                  r.motors.left.speedMmPerMs * 1000, r.motors.right.speedMmPerMs * 1000, cl, cr, d.feasibility, v, w, ns / 1000.0, running ? 1 : 0,
                  dzL != null && !dzL.moving && r.motors.left.pwm != 0 ? 1 : 0, dzR != null && !dzR.moving && r.motors.right.pwm != 0 ? 1 : 0);
                }
              }
            }
            // --- actuation (optionally delayed) ---
            while (!pending.isEmpty() && pending.peekFirst()[0] <= now) { long[] c = pending.removeFirst(); r.setMotorPWM(c[1], c[2]); }
            // --- physics (mirror of RobotSimulation_c.updatePhysics, with true geometry) ---
            r.motors.update();
            if (dzModel) {  // replace the wheel speeds by the extended dead-zone model
              r.motors.left.speedMmPerMs = (float) (dzL.step(r.motors.left.pwm, r.motors.right.pwm, 10) / 10.0);
              r.motors.right.speedMmPerMs = (float) (dzR.step(r.motors.right.pwm, r.motors.left.pwm, 10) / 10.0);
            }
            if (reverseMirror > 0 && !dynamics.equals("ideal") && !dzModel) {  // the ideal model is already symmetric
              if (r.motors.left.pwm < 0 && r.motors.left.speedMmPerMs != 0)
                r.motors.left.speedMmPerMs = (float) (-reverseMirror * MotorCalibration.speedMmS(-r.motors.left.pwm, true) / 1000.0);
              if (r.motors.right.pwm < 0 && r.motors.right.speedMmPerMs != 0)
                r.motors.right.speedMmPerMs = (float) (-reverseMirror * MotorCalibration.speedMmS(-r.motors.right.pwm, false) / 1000.0);
            }
            float ld = (float) (r.motors.left.speedMmPerMs * leftGain) * 10, rd = r.motors.right.speedMmPerMs * 10;
            if (slip) {  // encoders follow the wheel rotation; the body moves less
              encL += ld / mmPerCount; encR += rd / mmPerCount;
              if (rng.nextDouble() < slipProb) ld *= (float) (1 - rng.nextDouble() * slipMax);
              if (rng.nextDouble() < slipProb) rd *= (float) (1 - rng.nextDouble() * slipMax);
            }
            r.odometry.update(ld, rd, truthB);
          }
        }
        double[] end = pts[pts.length - 1];
        double err = Math.hypot(r.odometry.pose.x - end[0], r.odometry.pose.y - end[1]);
        double errEst = Math.hypot((counts ? ex : r.odometry.pose.x) - end[0], (counts ? ey : r.odometry.pose.y) - end[1]);
        boolean stoppedAtEnd = !running && d.terminal && !safeStop;
        boolean success = stoppedAtEnd && err <= 5.0;
        if (success) passes++;
        summary.printf(Locale.US, "%s,%b,%b,%b,%.2f,%.6f,%.6f,%.6f,%s,%d,%b,%.3f,%.3f,%b,%.1f,%.1f%n", route.name, success, stoppedAtEnd && errEst <= 5.0,
          d.terminal, step / 100.0, err, errEst, d.features[8] * 1000, running ? "timeout" : status, decisions, timedStep != null,
          decisions > 0 ? stepNsSum / decisions / 1000.0 : 0, stepNsMax / 1000.0, safeStop,
          dzL != null ? dzL.stuckMs : 0.0, dzR != null ? dzR.stuckMs : 0.0);
      }
    }
    System.out.printf(Locale.US, "%s %s passes=%d/%d%n", spec, dynamics, passes, rs.size());
  }
}
