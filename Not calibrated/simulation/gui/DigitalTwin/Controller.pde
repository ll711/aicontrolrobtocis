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
