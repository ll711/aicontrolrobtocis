#!/usr/bin/env python3
"""Apply the physical environment (simulation/gui/DigitalTwin/PhysicalEnvironment.java + the RobotSimulation /
Controller / Simulator glue) to the ORIGINAL project's Processing Simulation, RoboticsScienceAndSystems-main/DigitalTwin,
on the user's request of 2026-12-01 ("全部改成物理环境"). Default after this change: calibrated twin + physical
environment; keys 1-4 still switch to the other three combinations. DigitalTwin.pde (the user's TCP logger and its
log directory) is NOT touched. Each file keeps its own line endings. Refuses to run twice (each patch must match once).

  python scripts/apply_physical_environment_to_project.py
"""
import shutil
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
DST = HERE.parent / "RoboticsScienceAndSystems-main/DigitalTwin"
SRC = HERE / "simulation/gui/DigitalTwin"

PATCHES = {
"RobotSimulation.pde": [
('''  MotorsModel_c motors = new MotorsModel_c();''','''  MotorsModel_c motors = new MotorsModel_c();
  /** Twin geometry and ideal / physical environment (PhysicalEnvironment.java, 2026-12-01).
   * null or environment "ideal" = the original course behaviour of this class. */
  PhysicalEnvironment env = null;'''),
('''  void setMotorPWM(float leftPwm, float rightPwm) {
    motors.setPWM(leftPwm, rightPwm);
  }''','''  void setMotorPWM(float leftPwm, float rightPwm) {
    if (env != null && env.physical) {
      // Physical environment: the command reaches the wheels after the actuation delay.
      if (env.command(simulationMillis, (int) leftPwm, (int) rightPwm)) motors.setPWM(leftPwm, rightPwm);
      return;
    }
    motors.setPWM(leftPwm, rightPwm);
  }

  /** Last PWM written by the controller (the firmware reports this, not the delayed wheel value). */
  int lastCommandLeft() { return env != null && env.physical && env.actuationDelayMs > 0 ? env.cmdL : (int) motors.left.pwm; }
  int lastCommandRight() { return env != null && env.physical && env.actuationDelayMs > 0 ? env.cmdR : (int) motors.right.pwm; }'''),
('''    odometry.reset(x, y, theta, leftEncoder, rightEncoder);
    setMotorPWM(0, 0);''','''    odometry.reset(x, y, theta, leftEncoder, rightEncoder);
    motors.setPWM(0, 0);
    if (env != null) env.reset(x, y, theta, (long) Math.floor(leftEncoder), (long) Math.floor(rightEncoder));'''),
('''  void updatePhysics(int dtMs) {
    motors.update();''','''  void updatePhysics(int dtMs) {
    if (env != null && env.physical) {
      // Same order and arithmetic as tests/offline_sim/FeedbackRollouts (dz.model=on).
      long[] due = env.due(simulationMillis);
      if (due != null) motors.setPWM(due[1], due[2]);
      motors.update();
      motors.left.speedMmPerMs = (float) (env.dzL.step(motors.left.pwm, motors.right.pwm, dtMs) / dtMs);
      motors.right.speedMmPerMs = (float) (env.dzR.step(motors.right.pwm, motors.left.pwm, dtMs) / dtMs);
      float leftTravel = (float) (motors.left.speedMmPerMs * env.leftGain) * dtMs;
      float rightTravel = motors.right.speedMmPerMs * dtMs;
      odometry.update(leftTravel, rightTravel, wheelSeparationMm);
      return;
    }
    motors.update();'''),
],
"Controller.pde": [
('''  void setSignal(int requested) {
    if(requested==0) { reset(); return; }
    if(core.ready() && !running) { core.reset();signal=1;running=true;status="Running"; }
  }''','''  /** Physical environment of the robot being controlled (null: original behaviour). */
  PhysicalEnvironment env=null;
  void setSignal(int requested) {
    if(requested==0) { reset(); return; }
    if(core.ready() && !running) { core.reset();signal=1;running=true;status="Running"; startEnvironment=true; }
  }
  boolean startEnvironment=false;'''),
('''    robot.getSurfaceSensors();robot.getEncoders();robot.getPose();''','''    robot.getSurfaceSensors();robot.getEncoders();robot.getPose();
    env=robot.env;
    boolean physical=env!=null && env.physical;
    if(physical && startEnvironment) {
      // New run: fresh wheel rest states and random stream, estimator at the current pose and counts.
      env.reset(robot.odometry.pose.x,robot.odometry.pose.y,robot.odometry.pose.theta,
        (long)Math.floor(robot.odometry.encoders.left),(long)Math.floor(robot.odometry.encoders.right));
    }
    startEnvironment=false;
    // Firmware odometry: integer encoder counts every 10 ms with the twin's estimator geometry.
    if(physical) env.estimate((long)Math.floor(robot.odometry.encoders.left),(long)Math.floor(robot.odometry.encoders.right));'''),
('''    decision=core.step(p.x/1000.0d,p.y/1000.0d,p.theta,
      (int)robot.motors.left.pwm,(int)robot.motors.right.pwm,feedback,now);''','''    if(physical)
      decision=core.step(env.ex/1000.0d,env.ey/1000.0d,env.eth,robot.lastCommandLeft(),robot.lastCommandRight(),feedback,now);
    else
      decision=core.step(p.x/1000.0d,p.y/1000.0d,p.theta,
        (int)robot.motors.left.pwm,(int)robot.motors.right.pwm,feedback,now);'''),
],
"Simulator.pde": [
('''    robot = new RobotSimulation_c(16.0, 90.00, surfaceImage,
      surfaceOffsetX, surfaceOffsetY);
    controller = new Controller_c();''','''    robot = createRobot(PhysicalEnvironment.fromSettings());
    controller = new Controller_c();'''),
('''  /** @brief Updates TCP, advances fixed-step model time, and records graphs. */''','''  /** The simulated robot for one twin and one environment (PhysicalEnvironment.java). Default: calibrated
   * twin (r 16.85 mm, B 86.888 mm) in the physical environment. */
  RobotSimulation_c createRobot(PhysicalEnvironment environment) {
    RobotSimulation_c r = new RobotSimulation_c((float) environment.plantRadius, (float) environment.plantSeparation,
      surfaceImage, surfaceOffsetX, surfaceOffsetY);
    r.env = environment;
    if (environment.physical) r.motors.setMode("calibrated");
    println("Digital Twin: " + environment.label());
    return r;
  }

  /** Keys 1-4 (simulation stopped): 1 uncalibrated/ideal, 2 uncalibrated/physical, 3 calibrated/ideal,
   * 4 calibrated/physical. The pose returns to the origin; load the route into the simulation again. */
  void selectTwin(char pressedKey) {
    if (!simulationMode || controller.running) return;
    String twin = pressedKey == '1' || pressedKey == '2' ? "uncalibrated" : "calibrated";
    String environment = pressedKey == '1' || pressedKey == '3' ? "ideal" : "physical";
    robot = createRobot(PhysicalEnvironment.create(twin, environment, robot.env.profile, robot.env.seed));
    controller.reset();
    robot.resetForRun(0, 0, 0, 0, 0);
  }

  /** @brief Updates TCP, advances fixed-step model time, and records graphs. */'''),
('''    if (pressedKey == 'g' || pressedKey == 'G') showTelemetry = !showTelemetry;''','''    if (pressedKey >= '1' && pressedKey <= '4') selectTwin(pressedKey);
    if (pressedKey == 'g' || pressedKey == 'G') showTelemetry = !showTelemetry;'''),
('''    return simulationMode?"Two-tree simulation: "+controller.status+" | 10 ms physics / 50 ms control"''','''    return simulationMode?"Two-tree simulation: "+controller.status+" | "+robot.env.twin+" twin, "+robot.env.environment
      +" environment (keys 1-4 switch)"'''),
],
}


def main():
    backup = HERE / "historical_source/project_DigitalTwin_before_physical_environment"
    backup.mkdir(parents=True, exist_ok=True)
    for name, pairs in PATCHES.items():
        p = DST / name
        raw = p.read_bytes().decode("utf-8")
        crlf = "\r\n" in raw
        s = raw.replace("\r\n", "\n")
        for a, b in pairs:
            if s.count(a) != 1:
                raise SystemExit(f"{name}: patch does not match exactly once (already applied?): {a[:60]!r}")
            s = s.replace(a, b)
        (backup / name).write_bytes(raw.encode("utf-8"))
        p.write_bytes((s.replace("\n", "\r\n") if crlf else s).encode("utf-8"))
        print("patched", name, "(CRLF)" if crlf else "(LF)")
    shutil.copyfile(SRC / "PhysicalEnvironment.java", DST / "PhysicalEnvironment.java")
    print("added PhysicalEnvironment.java")


if __name__ == "__main__":
    main()
