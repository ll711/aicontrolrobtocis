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
  final float maximumWheelSpeedMmPerMs = 0.25;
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
      left.speedMmPerMs=(float)(MotorCalibration.speedMmS(left.pwm,true)/1000.0);
      right.speedMmPerMs=(float)(MotorCalibration.speedMmS(right.pwm,false)/1000.0);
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
