import java.util.*;

/** Physical environment for the Digital Twin (Not calibrated study, 2026-12-01).
 *
 * Selects ONE of the two twins and ONE environment:
 *   twin        uncalibrated : plant and odometry estimator r = 16.00 mm, B = 90.00 mm  (commit 0a54d0eb3)
 *               calibrated   : plant and odometry estimator r = 16.85 mm, B = 86.888 mm (commit 8bbd9cc02)
 *   environment ideal        : the original course simulation (linear ideal motors, controller reads the
 *                              simulated true pose, no dead zone / delay / asymmetry)
 *               physical     : every effect below, all values taken from recorded data (sources in brackets)
 *     - motor speed map      : MotorCalibration (controldata PWM -> encoder speed fit, 57b0a63)
 *     - dead zone            : start / sustain thresholds, 30 ms break-away, 25 ms speed lag, break-away tail
 *                              (profile "data": medians of the team route logs, tree2_deadzone_compensation;
 *                               profile "s1130": 2026-11-30 interval lower bounds, load dependent)
 *     - reverse speed        : 0.9 x forward map (route logs)
 *     - actuation delay      : 50 ms (command -> yaw-rate lag 40-60 ms)
 *     - left/right asymmetry : left speed x 1.059 (controldata gains 3.96 / 3.74)
 *     - odometry             : integer encoder counts integrated with the twin's estimator geometry (firmware)
 *
 * The wheel model is a verbatim copy of tests/offline_sim/FeedbackRollouts.WheelDZ, and the update order is
 * the same as FeedbackRollouts, so a GUI run and a headless run with the same seed are identical decision by
 * decision (checked by scripts/check_gui_equivalence.py). Nothing here is fitted. */
public final class PhysicalEnvironment {
  public static final double CPR = 358.3;
  public final String twin, environment, profile;
  public final boolean physical;
  public final double plantRadius, plantSeparation, estRadius, estSeparation;
  public final int actuationDelayMs;
  public final double leftGain;
  public final long seed;
  final Map<String, Double> p = new HashMap<>();

  Random rng;
  public WheelDZ dzL, dzR;
  final ArrayDeque<long[]> pending = new ArrayDeque<>();
  public int cmdL = 0, cmdR = 0;
  public double ex, ey, eth;
  long prevCL = 0, prevCR = 0;

  private static String setting(String property, String env, String fallback) {
    String v = System.getProperty(property, "");
    if (v.isEmpty()) { String e = System.getenv(env); if (e != null) v = e.trim(); }
    return v.isEmpty() ? fallback : v.toLowerCase(Locale.ROOT);
  }

  /** Settings: -Ddigitaltwin.twin / DIGITALTWIN_TWIN, -Ddigitaltwin.env / DIGITALTWIN_ENV,
   * -Ddigitaltwin.profile / DIGITALTWIN_PHYS_PROFILE. Defaults: calibrated, physical, data. */
  public static PhysicalEnvironment fromSettings() {
    return create(setting("digitaltwin.twin", "DIGITALTWIN_TWIN", "calibrated"),
                  setting("digitaltwin.env", "DIGITALTWIN_ENV", "physical"),
                  setting("digitaltwin.profile", "DIGITALTWIN_PHYS_PROFILE", "data"), 20261130L);
  }

  public static PhysicalEnvironment create(String twin, String environment, String profile, long seed) {
    return new PhysicalEnvironment(twin, environment, profile, seed);
  }

  private PhysicalEnvironment(String twin, String environment, String profile, long seed) {
    if (!twin.equals("uncalibrated") && !twin.equals("calibrated")) throw new IllegalArgumentException("twin: uncalibrated | calibrated");
    if (!environment.equals("ideal") && !environment.equals("physical")) throw new IllegalArgumentException("environment: ideal | physical");
    if (!profile.equals("data") && !profile.equals("s1130")) throw new IllegalArgumentException("profile: data | s1130");
    this.twin = twin; this.environment = environment; this.profile = profile; this.seed = seed;
    physical = environment.equals("physical");
    boolean cal = twin.equals("calibrated");
    plantRadius = cal ? 16.85 : 16.0; plantSeparation = cal ? 86.888 : 90.0;
    estRadius = plantRadius; estSeparation = plantSeparation;
    actuationDelayMs = physical ? 50 : 0;
    leftGain = physical ? 1.059 : 1.0;
    p.put("dz.reverseScale", 0.9);
    if (profile.equals("s1130")) {
      p.put("dz.left.fwd.start", 47.0); p.put("dz.right.fwd.start", 41.0);
      for (String w : new String[]{"left", "right"}) {
        p.put("dz." + w + ".pivot.start", 42.0); p.put("dz." + w + ".pivot.sustain", 27.0);
        p.put("dz." + w + ".spin.start", 40.0); p.put("dz." + w + ".spin.sustain", 30.0);
        p.put("dz." + w + ".tailProb", 0.0);
      }
    }
  }

  public String label() {
    return twin + " twin (r " + plantRadius + " mm, B " + plantSeparation + " mm) | " + environment
      + (physical ? " environment, profile " + profile + ": measured motors, dead zone, 50 ms delay, L/R 1.059, reverse 0.9, encoder odometry" : " environment (course model)");
  }

  double prop(String k, double d) { Double v = p.get(k); return v == null ? d : v; }

  /** New run: fresh random stream, wheel rest states, empty command queue, estimator at the true start pose. */
  public void reset(double x, double y, double theta, long leftCount, long rightCount, long runSeed) {
    rng = new Random(runSeed);
    if (physical) { dzL = new WheelDZ("left", true, rng); dzR = new WheelDZ("right", false, rng); }
    pending.clear(); cmdL = cmdR = 0;
    ex = x; ey = y; eth = theta; prevCL = leftCount; prevCR = rightCount;
  }
  public void reset(double x, double y, double theta, long leftCount, long rightCount) { reset(x, y, theta, leftCount, rightCount, seed); }

  /** Command written by the controller at time now; returns true if it must be applied immediately. */
  public boolean command(long now, int left, int right) {
    cmdL = left; cmdR = right;
    if (actuationDelayMs <= 0) return true;
    pending.addLast(new long[]{now + actuationDelayMs, left, right});
    return false;
  }
  /** Last command that became due at time now, or null. */
  public long[] due(long now) {
    long[] c = null;
    while (!pending.isEmpty() && pending.peekFirst()[0] <= now) c = pending.removeFirst();
    return c;
  }
  /** Firmware odometry from integer encoder counts (estimator geometry of this twin). */
  public void estimate(long cl, long cr) {
    double dl = (cl - prevCL) * 2 * Math.PI * estRadius / CPR * 1.0, dr = (cr - prevCR) * 2 * Math.PI * estRadius / CPR * 1.0;
    prevCL = cl; prevCR = cr;
    double dist = (dl + dr) / 2;
    ex += dist * Math.cos(eth); ey += dist * Math.sin(eth); eth += (dr - dl) / estSeparation;
  }

  /** Verbatim copy of FeedbackRollouts.WheelDZ (SIM-ONLY dead-zone wheel model); parameters from this profile. */
  public final class WheelDZ {
    final double startF, sustainF, startR, sustainR, tailProb, tailMax, breakMs, tauMs, revScale; final boolean left;
    final double startP, sustainP, startS, sustainS;
    double tail;
    public boolean moving = false; int sign = 0; double held = 0, v = 0, thrF, thrR; public double stuckMs = 0; final Random rng;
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
    int loadCase(double pwm, double other) {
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
    public double step(double pwm, double other, double dt) {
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
}
