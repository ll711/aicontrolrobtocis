import java.util.*;
public class DigitalTwin extends PAppletStub {
/**
 * @brief Ideal paired motor-response model for the simulated robot.
 * @note This deliberately linear mapping is a starting assumption, not a
 * calibrated model of the physical motors.
 */
class MotorsModel_c {
  // Explicit opt-in. Default remains Original Ideal Dynamics. The empirical
  // mode has no identified reverse/low-PWM dynamics; counters expose fallback.
  String dynamicsMode = "ideal";
  long physicsUpdates = 0, unsupportedLeft = 0, unsupportedRight = 0;
  long negativeLeft = 0, negativeRight = 0;
  // Optional dead-zone/static-friction hypothesis (mode "deadzone" only).
  MotorStiction stiction = new MotorStiction();
  MotorsModel_c() {
    String mode=System.getProperty("digitaltwin.dynamics", "");
    if(mode.length()==0) mode=System.getenv("DIGITALTWIN_DYNAMICS");
    setMode(mode==null || mode.length()==0 ? "ideal" : mode);
  }
  void setMode(String mode) {
    if(!mode.equals("ideal") && !mode.equals("calibrated") && !mode.equals("deadzone"))
      throw new IllegalArgumentException("dynamics must be ideal, calibrated or deadzone");
    dynamicsMode=mode;
    stiction=new MotorStiction();
    physicsUpdates=unsupportedLeft=unsupportedRight=negativeLeft=negativeRight=0;
  }
  // Deliberately simple starting assumption for student-led refinement.
  final float maximumWheelSpeedMmPerMs = 0.25f;
  MotorModel_c left = new MotorModel_c();
  MotorModel_c right = new MotorModel_c();

  /** @brief Stores requested left and right PWM values after limiting them. */
  void setPWM(float leftPwm, float rightPwm) {
    left.setPWM(leftPwm);
    right.setPWM(rightPwm);
  }

  /** @brief Updates both ideal wheel-speed estimates for the current PWM. */
  void update() {
    physicsUpdates++;
    if(dynamicsMode.equals("calibrated") || dynamicsMode.equals("deadzone")) {
      if(!MotorCalibration.supported(left.pwm,true)) unsupportedLeft++;
      if(!MotorCalibration.supported(right.pwm,false)) unsupportedRight++;
      if(left.pwm<0) negativeLeft++;
      if(right.pwm<0) negativeRight++;
      left.speedMmPerMs=(float)(MotorCalibration.speedMmS(left.pwm,true)/1000.0f);
      right.speedMmPerMs=(float)(MotorCalibration.speedMmS(right.pwm,false)/1000.0f);
      if(dynamicsMode.equals("deadzone")) {
        if(!stiction.left(left.pwm)) left.speedMmPerMs=0;
        if(!stiction.right(right.pwm)) right.speedMmPerMs=0;
      }
      return;
    }
    left.update(maximumWheelSpeedMmPerMs);
    right.update(maximumWheelSpeedMmPerMs);
  }
}

/** @brief Ideal response model for one motor. */
class MotorModel_c {
  float pwm = 0;
  float speedMmPerMs = 0;

  /** @brief Limits and stores a requested PWM value in [-200, +200]. */
  void setPWM(float value) { pwm = constrain(value, -200, 200); }

  /** @brief Maps the requested PWM linearly to wheel speed.
   * @param maximumSpeed Maximum wheel speed in mm/ms.
   */
  void update(float maximumSpeed) {
    speedMmPerMs = map(pwm, -200, 200, -maximumSpeed, maximumSpeed);
  }
}
/** @brief Cached left and right encoder counts. */
class RobotEncoders_c {
  float left = 0;
  float right = 0;
}

/** @brief Robot pose in world coordinates: x/y in mm and heading in radians. */
class RobotPose_c {
  float x = 0;
  float y = 0;
  float theta = 0;
}

/**
 * @brief Ideal differential-drive pose and encoder model.
 * @details The model integrates wheel travel over each fixed simulation step.
 * It makes no claim that its geometry or encoder resolution is calibrated to
 * a physical robot.
 */
class OdometryModel_c {
  final float mmPerEncoderCount;
  RobotEncoders_c encoders = new RobotEncoders_c();
  RobotPose_c pose = new RobotPose_c();

  /**
   * @param wheelRadiusMm Wheel radius used to convert revolutions to mm.
   * @param encoderCountsPerRevolution Encoder resolution used for count output.
   */
  OdometryModel_c(float wheelRadiusMm, float encoderCountsPerRevolution) {
    mmPerEncoderCount = TWO_PI * wheelRadiusMm / encoderCountsPerRevolution;
  }

  /** @brief Sets the complete pose and encoder state for a new run. */
  void reset(float x, float y, float theta, float leftEncoder,
    float rightEncoder) {
    pose.x = x;
    pose.y = y;
    pose.theta = theta;
    encoders.left = leftEncoder;
    encoders.right = rightEncoder;
  }

  /**
   * @brief Integrates one differential-drive motion increment.
   * @param leftDistance Left wheel travel in mm over the step.
   * @param rightDistance Right wheel travel in mm over the step.
   * @param wheelSeparationMm Distance between wheels in mm.
   */
  void update(float leftDistance, float rightDistance, float wheelSeparationMm) {
    float distance = (leftDistance + rightDistance) / 2.0f;
    float deltaTheta = (rightDistance - leftDistance) / wheelSeparationMm;
    pose.x += distance * cos(pose.theta);
    pose.y += distance * sin(pose.theta);
    pose.theta += deltaTheta;
    encoders.left += leftDistance / mmPerEncoderCount;
    encoders.right += rightDistance / mmPerEncoderCount;
  }
}
/**
 * @brief Top-level model of the robot, excluding the environment.
 * @details Coordinates independent motor, surface-sensor, and odometry
 * models. Its public methods deliberately mirror the subset of Robot_c used
 * by Controller_c, while the model components remain visible for revision.
 */
class RobotSimulation_c {
  /** @brief Radius used only to draw the robot body, in mm. */
  final float bodyRadiusMm = 50.0f;
  final float wheelRadiusMm;
  final float wheelSeparationMm;
  final float encoderCountsPerRevolution = 358.3f;

  /** @brief Simulated clock, advanced explicitly in milliseconds. */
  long simulationMillis = 0;
  PImage surfaceImage;
  final float surfaceOffsetX;
  final float surfaceOffsetY;
  RobotSurface_c surface = new RobotSurface_c();
  MotorsModel_c motors = new MotorsModel_c();
  /** Not calibrated study: twin geometry and ideal / physical environment (PhysicalEnvironment.java).
   * null or environment "ideal" = the original course behaviour of this class. */
  PhysicalEnvironment env = null;
  OdometryModel_c odometry;
  SurfaceSensorModel_c[] sensors = new SurfaceSensorModel_c[5];

  /**
   * @param wheelRadiusMmIn Wheel radius used by the odometry model, in mm.
   * @param wheelSeparationMmIn Distance between wheels, in mm.
   * @param surfaceIn Environment image sampled by the five surface sensors.
   * @param surfaceOffsetXIn Surface-image x offset in world millimetres.
   * @param surfaceOffsetYIn Surface-image y offset in world millimetres.
   */
  RobotSimulation_c(float wheelRadiusMmIn, float wheelSeparationMmIn,
    PImage surfaceIn, float surfaceOffsetXIn, float surfaceOffsetYIn) {
    wheelRadiusMm = wheelRadiusMmIn;
    wheelSeparationMm = wheelSeparationMmIn;
    surfaceImage = surfaceIn;
    surfaceOffsetX = surfaceOffsetXIn;
    surfaceOffsetY = surfaceOffsetYIn;
    odometry = new OdometryModel_c(wheelRadiusMm, encoderCountsPerRevolution);
    sensors[0] = new SurfaceSensorModel_c("DN1", 45, 45);
    sensors[1] = new SurfaceSensorModel_c("DN2", 45, 14);
    sensors[2] = new SurfaceSensorModel_c("DN3", 45, 0);
    sensors[3] = new SurfaceSensorModel_c("DN4", 45, -14);
    sensors[4] = new SurfaceSensorModel_c("DN5", 45, -45);
    odometry.reset(0.0f,0.0f, -PI/2.0f, 0.0f, 0.0f);
  }

  /** @return Current simulated time in milliseconds. */
  long getMillis() { return simulationMillis; }
  /** @brief Advances the simulated clock.
   * @param dtMs Positive elapsed model time in milliseconds.
   */
  void advanceTime(int dtMs) { simulationMillis += dtMs; }

  /** @brief Samples all five ideal surface sensors into surface.reading. */
  void getSurfaceSensors() {
    RobotPose_c pose = odometry.pose;
    for (int i = 0; i < sensors.length; i++) {
      surface.reading[i] = sensors[i].sample(surfaceImage, surfaceOffsetX,
        surfaceOffsetY, pose.x, pose.y, pose.theta);
    }
  }

  /** @brief Compatibility method; encoder values update during physics steps. */
  void getEncoders() { }
  /** @brief Compatibility method; pose values update during physics steps. */
  void getPose() { }

  /** @brief Stores requested left and right motor PWM values.
   * @param leftPwm Requested left PWM, nominally -200 to +200.f
   * @param rightPwm Requested right PWM, nominally -200 to +200.f
   */
  void setMotorPWM(float leftPwm, float rightPwm) {
    if (env != null && env.physical) {
      // Physical environment: the command reaches the wheels after the actuation delay.
      if (env.command(simulationMillis, (int) leftPwm, (int) rightPwm)) motors.setPWM(leftPwm, rightPwm);
      return;
    }
    motors.setPWM(leftPwm, rightPwm);
  }

  /** Last PWM written by the controller (the firmware reports this, not the delayed wheel value). */
  int lastCommandLeft() { return env != null && env.physical && env.actuationDelayMs > 0 ? env.cmdL : (int) motors.left.pwm; }
  int lastCommandRight() { return env != null && env.physical && env.actuationDelayMs > 0 ? env.cmdR : (int) motors.right.pwm; }

  /** @brief Resets pose and encoder state for a controlled run.
   * @param x Initial x position in mm.
   * @param y Initial y position in mm.
   * @param theta Initial heading in radians.
   * @param leftEncoder Initial left encoder count.
   * @param rightEncoder Initial right encoder count.
   */
  void resetForRun(float x, float y, float theta, float leftEncoder,
    float rightEncoder) {
    odometry.reset(x, y, theta, leftEncoder, rightEncoder);
    motors.setPWM(0, 0);
    if (env != null) env.reset(x, y, theta, (long) Math.floor(leftEncoder), (long) Math.floor(rightEncoder));
  }

  /** @brief Advances motor response and differential-drive odometry.
   * @param dtMs Fixed simulation step in milliseconds.
   */
  void updatePhysics(int dtMs) {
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
    motors.update();
    float leftDistance = motors.left.speedMmPerMs * dtMs;
    float rightDistance = motors.right.speedMmPerMs * dtMs;
    odometry.update(leftDistance, rightDistance, wheelSeparationMm);
  }

  /** @return The current five-channel ideal surface-sensor readings. */
  float[] sensorReadings() { return surface.reading; }

  void draw() {
    RobotPose_c pose = odometry.pose;
    pushMatrix();
    translate(pose.x, pose.y);
    rotate(pose.theta);
    fill(190, 205, 220);
    stroke(40);
    strokeWeight(2);
    ellipse(0, 0, bodyRadiusMm, bodyRadiusMm);
    stroke(40, 100, 220);
    strokeWeight(3);
    line(0, 0, bodyRadiusMm * .72f, 0);
    fill(40, 100, 220);
    noStroke();
    triangle(bodyRadiusMm * .92f, 0, bodyRadiusMm * .62f, bodyRadiusMm * .14f,
      bodyRadiusMm * .62f, -bodyRadiusMm * .14f);
    for (int i = 0; i < sensors.length; i++) sensors[i].draw(surface.reading[i]);
    popMatrix();
  }
}
/** Same frozen trees and 50 ms motor decision cycle as the C++ robot. */
class Controller_c {
  final int UPDATE_INTERVAL_MS=10, MODEL_INTERVAL_MS=50;
  TwoTreeController core=new TwoTreeController();
  TwoTreeController.Decision decision=new TwoTreeController.Decision();
  int signal=0;
  boolean running=false;
  long lastUpdateMs=0,lastModelMs=0;
  // Integer encoder counts at the previous decision (firmware-equivalent feedback).
  long decisionLeftCount=0,decisionRightCount=0;
  boolean decisionCountsValid=false;
  String status="Load a route to simulate";
  void reset() {
    signal=0; running=false; core.reset();
    decision=new TwoTreeController.Decision();
    lastUpdateMs=lastModelMs=0;
    decisionCountsValid=false;
    status=core.ready()?"Ready":"Load a route to simulate";
  }
  boolean loadRoute(ArrayList<PVector> points) {
    reset();
    double[][] route=new double[points.size()][2];
    for(int i=0;i<points.size();i++) {
      route[i][0]=points.get(i).x/1000.0d;route[i][1]=points.get(i).y/1000.0d;
    }
    boolean loaded=core.loadPath(route);
    status=loaded?"Ready":core.error;return loaded;
  }
  int getSignal() { return signal; }
  /** Physical environment of the robot being controlled (null: original behaviour). */
  PhysicalEnvironment env=null;
  void setSignal(int requested) {
    if(requested==0) { reset(); return; }
    if(core.ready() && !running) { core.reset();signal=1;running=true;status="Running"; startEnvironment=true; }
  }
  boolean startEnvironment=false;
  void update(RobotSimulation_c robot) {
    long now=robot.getMillis();
    if(now-lastUpdateMs<UPDATE_INTERVAL_MS) return;
    lastUpdateMs=now;
    robot.getSurfaceSensors();robot.getEncoders();robot.getPose();
    env=robot.env;
    boolean physical=env!=null && env.physical;
    if(physical && startEnvironment) {
      // New run: fresh wheel rest states and random stream, estimator at the current pose and counts.
      env.reset(robot.odometry.pose.x,robot.odometry.pose.y,robot.odometry.pose.theta,
        (long)Math.floor(robot.odometry.encoders.left),(long)Math.floor(robot.odometry.encoders.right));
    }
    startEnvironment=false;
    // Firmware odometry: integer encoder counts every 10 ms with the twin's estimator geometry.
    if(physical) env.estimate((long)Math.floor(robot.odometry.encoders.left),(long)Math.floor(robot.odometry.encoders.right));
    if(!running) { robot.setMotorPWM(0,0);return; }
    if(now-lastModelMs<MODEL_INTERVAL_MS) return;
    lastModelMs=now;
    RobotPose_c p=robot.odometry.pose;
    long leftCount=(long)Math.floor(robot.odometry.encoders.left), rightCount=(long)Math.floor(robot.odometry.encoders.right);
    MotorFeasibility.Feedback feedback=new MotorFeasibility.Feedback(decisionCountsValid,
      (int)(leftCount-decisionLeftCount),(int)(rightCount-decisionRightCount));
    decisionLeftCount=leftCount;decisionRightCount=rightCount;decisionCountsValid=true;
    if(physical)
      decision=core.step(env.ex/1000.0d,env.ey/1000.0d,env.eth,robot.lastCommandLeft(),robot.lastCommandRight(),feedback,now);
    else
      decision=core.step(p.x/1000.0d,p.y/1000.0d,p.theta,
        (int)robot.motors.left.pwm,(int)robot.motors.right.pwm,feedback,now);
    if(!decision.valid) { running=false;status=core.error;robot.setMotorPWM(0,0);return; }
    robot.setMotorPWM(decision.left,decision.right);
    if(decision.action==TreeModels.STOP) {
      running=false;
      status=decision.terminal?"Reached endpoint":"Tree1 STOP before geometric endpoint";
    } else status=decision.name();
  }
}
/** @brief Cached five-channel surface-sensor data exposed to the controller. */
class RobotSurface_c {
  float[] reading = {400, 400, 400, 400, 400};
}

/**
 * @brief Ideal image-sampling model for one downward-facing surface sensor.
 * @details Local coordinates are in mm in the robot frame. The source image
 * is treated as 1 pixel per mm, centred on its configured world offset, with
 * image y inverted relative to world y.
 */
class SurfaceSensorModel_c {
  String name;
  float localX;
  float localY;

  /**
   * @param nameIn Human-readable channel name, such as DN1.
   * @param radiusMm Sensor distance from the robot centre, in mm.
   * @param angleDegrees Sensor angle in the robot frame, in degrees.
   */
  SurfaceSensorModel_c(String nameIn, float radiusMm, float angleDegrees) {
    name = nameIn;
    localX = radiusMm * cos(radians(angleDegrees));
    localY = radiusMm * sin(radians(angleDegrees));
  }

  /**
   * @brief Converts an image brightness sample into an ideal sensor reading.
   * @param image Surface image, centred on the supplied world offset.
   * @param surfaceOffsetX Surface-image x offset in world millimetres.
   * @param surfaceOffsetY Surface-image y offset in world millimetres.
   * @param robotX Robot x position in mm.
   * @param robotY Robot y position in mm.
   * @param robotTheta Robot heading in radians.
   * @return 2000 for black, 400 for white or a location outside the image.
   */
  float sample(PImage image, float surfaceOffsetX, float surfaceOffsetY,
    float robotX, float robotY, float robotTheta) {
    float worldX = robotX + localX * cos(robotTheta) - localY * sin(robotTheta);
    float worldY = robotY + localX * sin(robotTheta) + localY * cos(robotTheta);
    int pixelX = floor(image.width / 2.0f + worldX - surfaceOffsetX);
    int pixelY = floor(image.height / 2.0f - worldY + surfaceOffsetY);
    if (pixelX < 0 || pixelX >= image.width || pixelY < 0 || pixelY >= image.height) {
      return 400;
    }
    return map(brightness(image.get(pixelX, pixelY)), 0, 255, 2000, 400);
  }

  /** @brief Draws a small sensor marker in the robot frame.
   * @param reading Current ideal sensor reading, used to set marker shade.
   */
  void draw(float reading) {
    pushStyle();
    fill(map(reading, 400, 2000, 220, 20));
    stroke(20);
    rectMode(CENTER);
    rect(localX, localY, 3, 3);
    popStyle();
  }
}
}
