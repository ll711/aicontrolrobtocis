/**
 * @brief Owns the standalone application: timing, robot model, view, and TCP.
 * @details World positions use millimetres, with +x forward/right and +y
 * upward. Rendering may run at a variable frame rate; model/controller
 * updates use a fixed 10 ms interval.
 */
class Simulator {
  /** @brief Number of milliseconds visible in each telemetry graph. */
  final int graphWindowMs = 5000;
  final int graphSamplePeriodMs = 20;
  // Mirrors the physical robot's 10 ms update interval.
  final int simulationUpdateIntervalMs = 10;
  final int maximumCatchUpSteps = 10;
  /** @brief Default StampC3 access-point address for live comparison. */
  final String tcpHost = "192.168.4.1";
  final int tcpPort = 80;
  final int tcpRetryPeriodMs = 2000;
  final int tcpConnectTimeoutMs = 250;
  final float minimumZoom = 0.25;
  final float maximumZoom = 4.0;

  /** @brief Surface-image centre in world coordinates, in mm. */
  final float surfaceOffsetX;
  final float surfaceOffsetY;

  PImage surfaceImage;
  // Cache only the currently visible part of the 1 px/mm map. This avoids
  // redrawing the complete source image at 1:1 scale.
  PImage surfaceViewportCache;
  int surfaceCacheX = -1;
  int surfaceCacheY = -1;
  int surfaceCacheWidth = 0;
  int surfaceCacheHeight = 0;
  PApplet applet;
  /** @brief Robot-only Digital Twin model; the surface image is its environment. */
  RobotSimulation_c robot;
  Controller_c controller;
  RouteEditor_c routeEditor;
  TimeSeriesGraph motorGraph;
  TimeSeriesGraph sensorGraph;
  TimeSeriesGraph encoderGraph;

  boolean showTelemetry = false;
  boolean simulationMode = true;
  boolean trackRobot = false;
  long lastTcpTimestampMs = -1;
  float zoom = 1.0;
  float viewCentreX = 0.0;
  float viewCentreY = 0.0;

  int lastGraphSampleMs = 0;
  int lastSimulationUpdateMs = 0;
  int simulationAccumulatorMs = 0;
  int lastTcpAttemptMs = -tcpRetryPeriodMs;

  Client telemetryClient;
  TCPTelemetry_c tcpTelemetry = new TCPTelemetry_c();
  String tcpStatus = "TCP: not connected";
  String lastTcpLine = "";
  volatile boolean tcpAttemptInProgress = false;
  volatile boolean tcpAttemptFailed = false;
  volatile Socket pendingTcpSocket = null;

  /** @brief Optional run trace, enabled with -Ddigitaltwin.trace=PATH or DIGITALTWIN_TRACE. */
  final String tracePath = resolveTracePath();
  PrintWriter traceWriter;
  boolean traceOpenAttempted = false;
  int traceRow = 0;

  /**
   * @brief Creates the supplied baseline Digital Twin application.
   * @param appletIn Parent Processing application used for networking.
   * @param surfaceOffsetXIn Surface-image x offset in world millimetres.
   * @param surfaceOffsetYIn Surface-image y offset in world millimetres.
   */
  Simulator(PApplet appletIn, float surfaceOffsetXIn, float surfaceOffsetYIn) {
    applet = appletIn;
    surfaceOffsetX = surfaceOffsetXIn;
    surfaceOffsetY = surfaceOffsetYIn;
    ellipseMode(RADIUS);
    strokeJoin(ROUND);
    surfaceImage = loadSurfaceImage();
    robot = createRobot(PhysicalEnvironment.fromSettings());
    controller = new Controller_c();
    controller.reset();
    robot.resetForRun(0,0,0,0,0);
    lastSimulationUpdateMs = millis();

    motorGraph = new TimeSeriesGraph("Motor PWM", graphWindowMs, true);
    motorGraph.addSeries("Sim L", color(220, 70, 70));
    motorGraph.addSeries("Sim R", color(70, 100, 220));
    motorGraph.addSeries("TCP L", color(145, 60, 190));
    motorGraph.addSeries("TCP R", color(20, 150, 150));
    sensorGraph = new TimeSeriesGraph("Surface sensors", graphWindowMs, false);
    for (int i = 0; i < 5; i++) sensorGraph.addSeries("Sim " + (i + 1), sensorColour(i));
    for (int i = 0; i < 5; i++) sensorGraph.addSeries("TCP " + (i + 1), tcpSensorColour(i));
    encoderGraph = new TimeSeriesGraph("Encoder counts", graphWindowMs, false);
    encoderGraph.addSeries("Sim L", color(220, 70, 70));
    encoderGraph.addSeries("Sim R", color(70, 100, 220));
    encoderGraph.addSeries("TCP L", color(145, 60, 190));
    encoderGraph.addSeries("TCP R", color(20, 150, 150));
    routeEditor = new RouteEditor_c(this);
  }

  /** The simulated robot for one twin and one environment (PhysicalEnvironment.java). Default: calibrated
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

  /** @brief Updates TCP, advances fixed-step model time, and records graphs. */
  void update() {
    updateTcpConnection();
    routeEditor.update();
    updateRobotModel();

    if (trackRobot) {
      viewCentreX = !simulationMode && tcpTelemetry.isRecent(millis()) ? tcpTelemetry.x : robot.odometry.pose.x;
      viewCentreY = !simulationMode && tcpTelemetry.isRecent(millis()) ? tcpTelemetry.y : robot.odometry.pose.y;
    }
    recordTelemetry();
  }

  /**
   * @brief Accumulates elapsed wall-clock time into fixed model updates.
   * @note Long pauses are capped to prevent an unbounded catch-up simulation.
   */
  void updateRobotModel() {
    int now = millis();
    int elapsedMs = now - lastSimulationUpdateMs;
    lastSimulationUpdateMs = now;

    // Do not try to replay an unbounded amount of time after a breakpoint or
    // long application pause.
    elapsedMs = min(elapsedMs, simulationUpdateIntervalMs * maximumCatchUpSteps);
    simulationAccumulatorMs += elapsedMs;

    int steps = 0;
    while (simulationAccumulatorMs >= simulationUpdateIntervalMs
      && steps < maximumCatchUpSteps) {
      robot.advanceTime(simulationUpdateIntervalMs);
      controller.update(robot);
      robot.updatePhysics(simulationUpdateIntervalMs);
      simulationAccumulatorMs -= simulationUpdateIntervalMs;
      steps++;
      recordTraceRow();
    }
  }

  /**
   * @brief Resolves the optional trace target from a system property or env var.
   * @details Processing's --run launcher starts the sketch in a child JVM, so an
   * external driver is more reliable with an environment variable.
   */
  String resolveTracePath() {
    String path = System.getProperty("digitaltwin.trace", "").trim();
    if (path.length() == 0) {
      String fromEnvironment = System.getenv("DIGITALTWIN_TRACE");
      if (fromEnvironment != null) path = fromEnvironment.trim();
    }
    return path;
  }

  /**
   * @brief Appends one control-cycle row to the optional run trace.
   * @details The row is written after the controller decision and the resulting
   * motor command, matching the columns of the headless rollout harness.
   */
  void recordTraceRow() {
    if (tracePath.length() == 0) return;
    if (!traceOpenAttempted) {
      traceOpenAttempted = true;
      try {
        traceWriter = createWriter(tracePath);
        traceWriter.println("t_ms,x_mm,y_mm,yaw_rad,tree1_action,left_pwm,right_pwm,"
          + "diff_pwm,progress,samples,goal_mm,remaining_mm,running,status");
      }
      catch (Exception error) {
        traceWriter = null;
        println("trace disabled: " + error);
      }
    }
    if (traceWriter == null) return;
    RobotPose_c pose = robot.odometry.pose;
    double goalMm = controller.decision.features[7] * 1000.0;
    double remainingMm = controller.decision.features[8] * 1000.0;
    traceWriter.println(String.format(java.util.Locale.US,
      "%d,%.6f,%.6f,%.9f,%s,%.0f,%.0f,%.0f,%d,%d,%.6f,%.6f,%b,%s",
      robot.getMillis(), pose.x, pose.y, pose.theta, controller.decision.name(),
      robot.motors.left.pwm, robot.motors.right.pwm,
      robot.motors.right.pwm - robot.motors.left.pwm,
      controller.decision.progress, controller.core.sampleCount(),
      goalMm, remainingMm, controller.running, controller.status));
    // Flush every row so a killed window still leaves usable data behind.
    traceWriter.flush();
    traceRow++;
  }

  /** @brief Renders the surface, simulated robot, optional ghost, and UI. */
  void draw() {

    background(180);
    updateSurfaceViewportCache();

    pushMatrix();
    translate(width / 2.0, height / 2.0);
    scale(zoom, -zoom);
    translate(-viewCentreX, -viewCentreY);
    imageMode(CENTER);
    drawSurfaceViewportCache();
    routeEditor.drawWorld();
    robot.draw();
    if (tcpTelemetry.timestampMs >= 0) drawGhost();

    popMatrix();

    drawStatus();
    if (showTelemetry) drawTelemetryPanel();
    routeEditor.drawPanel();
  }

  void updateSurfaceViewportCache() {
    // Convert the visible world rectangle to source-image pixels. The image
    // is centred on the configured offset, and its y axis is opposite the
    // world y axis.
    float halfViewWidth = width / (2.0 * zoom);
    float halfViewHeight = height / (2.0 * zoom);
    int visibleX0 = floor(surfaceImage.width / 2.0
      + viewCentreX - surfaceOffsetX - halfViewWidth);
    int visibleX1 = ceil(surfaceImage.width / 2.0
      + viewCentreX - surfaceOffsetX + halfViewWidth);
    int visibleY0 = floor(surfaceImage.height / 2.0
      - viewCentreY + surfaceOffsetY - halfViewHeight);
    int visibleY1 = ceil(surfaceImage.height / 2.0
      - viewCentreY + surfaceOffsetY + halfViewHeight);

    visibleX0 = constrain(visibleX0, 0, surfaceImage.width);
    visibleX1 = constrain(visibleX1, 0, surfaceImage.width);
    visibleY0 = constrain(visibleY0, 0, surfaceImage.height);
    visibleY1 = constrain(visibleY1, 0, surfaceImage.height);
    if (visibleX1 <= visibleX0 || visibleY1 <= visibleY0) {
      surfaceViewportCache = null;
      return;
    }

    boolean cacheContainsView = surfaceViewportCache != null
      && visibleX0 >= surfaceCacheX
      && visibleY0 >= surfaceCacheY
      && visibleX1 <= surfaceCacheX + surfaceCacheWidth
      && visibleY1 <= surfaceCacheY + surfaceCacheHeight;
    if (cacheContainsView) return;

    // The margin lets the robot move or the view pan a little before a new
    // crop is made. It keeps cache creation out of the normal draw path.
    int cacheMargin = ceil(constrain(max(halfViewWidth, halfViewHeight) * 0.15,
      40, 250));
    surfaceCacheX = max(0, visibleX0 - cacheMargin);
    surfaceCacheY = max(0, visibleY0 - cacheMargin);
    int cacheRight = min(surfaceImage.width, visibleX1 + cacheMargin);
    int cacheBottom = min(surfaceImage.height, visibleY1 + cacheMargin);
    surfaceCacheWidth = cacheRight - surfaceCacheX;
    surfaceCacheHeight = cacheBottom - surfaceCacheY;
    surfaceViewportCache = surfaceImage.get(surfaceCacheX, surfaceCacheY,
      surfaceCacheWidth, surfaceCacheHeight);
  }

  void drawSurfaceViewportCache() {
    if (surfaceViewportCache == null) return;

    float worldX = surfaceOffsetX + surfaceCacheX + surfaceCacheWidth / 2.0
      - surfaceImage.width / 2.0;
    float worldY = surfaceOffsetY + surfaceImage.height / 2.0
      - (surfaceCacheY + surfaceCacheHeight / 2.0);
    image(surfaceViewportCache, worldX, worldY);
  }

  void drawGhost() {
    float alpha = millis() - tcpTelemetry.receivedAtMs > 500 ? 90 : 255;
    pushStyle(); pushMatrix();
    translate(tcpTelemetry.x, tcpTelemetry.y); rotate(tcpTelemetry.theta);
    fill(235, 125, 35, alpha); stroke(180, 70, 15, alpha);
    ellipse(0, 0, 50, 50); line(0, 0, 36, 0);
    popMatrix(); popStyle();
  }

  /**
   * @brief Handles the documented keyboard controls.
   * @param pressedKey Character key reported by Processing.
   * @param pressedKeyCode Processing key code for arrow-key panning.
   */
  void handleKey(char pressedKey, int pressedKeyCode) {
    if (routeEditor.handleKey(pressedKey, pressedKeyCode)) return;
    if ((pressedKey == 'b' || pressedKey == 'B') && simulationMode) {
      if(controller.running) routeEditor.stop(); else routeEditor.activate(5);
    }
    if (pressedKey >= '1' && pressedKey <= '4') selectTwin(pressedKey);
    if (pressedKey == 'g' || pressedKey == 'G') showTelemetry = !showTelemetry;
    if (pressedKey == 't' || pressedKey == 'T') trackRobot = !trackRobot;
    if (pressedKey == 'm' || pressedKey == 'M') routeEditor.activate(simulationMode?9:8);
    if (pressedKey == '+' || pressedKey == '=') zoom = min(maximumZoom, zoom * 1.2);
    if (pressedKey == '-') zoom = max(minimumZoom, zoom / 1.2);

    if (pressedKey == CODED) {
      // Arrow-key panning intentionally disables tracking so the requested
      // view remains visible after the key press.
      float panStepMm = 50.0 / zoom;
      if (pressedKeyCode == LEFT) panBy(-panStepMm, 0);
      if (pressedKeyCode == RIGHT) panBy(panStepMm, 0);
      if (pressedKeyCode == UP) panBy(0, panStepMm);
      if (pressedKeyCode == DOWN) panBy(0, -panStepMm);
    }
  }

  void panBy(float deltaX, float deltaY) {
    trackRobot = false;
    viewCentreX += deltaX;
    viewCentreY += deltaY;
  }

  void drawStatus() {
    int margin = uiMargin();
    int contentWidth = statusWidth();
    float lineHeight = max(18, 16 * uiScale());

    pushStyle();
    rectMode(CORNER);
    noStroke();
    fill(255, 255, 255, 205);
    rect(margin - 6, margin - 6, contentWidth + 12, lineHeight * 5 + 12, 5);
    fill(30);
    textSize(max(12, 13 * uiScale()));
    RobotPose_c localPose=robot.odometry.pose;
    text((simulationMode?"Simulation":"Physical")+" pose (m, rad): "
      + nf((simulationMode?localPose.x:tcpTelemetry.x)/1000.0,0,3)+", "
      + nf((simulationMode?localPose.y:tcpTelemetry.y)/1000.0,0,3)+", "
      + nf(simulationMode?localPose.theta:tcpTelemetry.theta,0,2),
      margin, margin + lineHeight, contentWidth, lineHeight);
    text("+/-: zoom   Arrows: pan   T: tracking "
      + (trackRobot ? "on" : "off") + "   G: telemetry   M: mode",
      margin, margin + lineHeight * 2, contentWidth, lineHeight);
    text(tcpStatus, margin, margin + lineHeight * 3, contentWidth, lineHeight);
    text(liveStatus(), margin, margin + lineHeight * 4, contentWidth, lineHeight);
    text("Grey = two-tree simulation | Purple = simulated trace | Orange = physical telemetry",
      margin, margin + lineHeight * 5, contentWidth, lineHeight);
    popStyle();
  }

  String liveStatus() {
    return simulationMode?"Two-tree simulation: "+controller.status+" | "+robot.env.twin+" twin, "+robot.env.environment
      +" environment (keys 1-4 switch)"
      :"Physical robot: mouse upload and live WiFi/TCP telemetry";
  }

  /** @brief Adds current simulation and, when recent, TCP values to graphs. */
  void recordTelemetry() {
    int now = millis();
    if (now - lastGraphSampleMs < graphSamplePeriodMs) return;
    lastGraphSampleMs = now;
    float[] simulatedSensors = robot.sensorReadings();
    if (tcpTelemetry.isRecent(now)) {
    motorGraph.addSample(now, new float[] {robot.motors.left.pwm, robot.motors.right.pwm,
        tcpTelemetry.pwmLeft, tcpTelemetry.pwmRight});
      sensorGraph.addSample(now, combine(simulatedSensors, tcpTelemetry.sensorReadings));
      encoderGraph.addSample(now, new float[] {robot.odometry.encoders.left,
        robot.odometry.encoders.right, tcpTelemetry.encoderLeft, tcpTelemetry.encoderRight});
    } else {
      motorGraph.addSample(now, new float[] {
        robot.motors.left.pwm, robot.motors.right.pwm
      });
      sensorGraph.addSample(now, simulatedSensors);
      encoderGraph.addSample(now, new float[] {
        robot.odometry.encoders.left, robot.odometry.encoders.right
      });
    }
  }

  float[] combine(float[] first, float[] second) {
    float[] combined = new float[first.length + second.length];
    for (int i = 0; i < first.length; i++) combined[i] = first[i];
    for (int i = 0; i < second.length; i++) combined[first.length + i] = second[i];
    return combined;
  }

  void drawTelemetryPanel() {
    int margin = uiMargin();
    int panelWidth = telemetryPanelWidth();
    int panelX = width - panelWidth;
    int graphWidth = panelWidth - 2 * margin;
    float titleHeight = max(28, 24 * uiScale());
    float graphGap = margin;
    float graphHeight = (height - titleHeight - margin * 4 - graphGap * 2) / 3.0;

    // The panel deliberately fills the available height. This keeps graph
    // backgrounds attached to their plots after a resize, including when the
    // window is made smaller than its normal working size.
    graphHeight = max(1, graphHeight);
    float graphY = titleHeight + margin;
    pushStyle();
    rectMode(CORNER);
    noStroke();
    fill(248, 248, 248, 235);
    rect(panelX, 0, panelWidth, height);
    fill(30);
    textSize(max(12, 13 * uiScale()));
    text("Telemetry (press G to hide)", panelX + margin, titleHeight - margin / 2.0);
    motorGraph.draw(panelX + margin, graphY, graphWidth, graphHeight);
    graphY += graphHeight + graphGap;
    sensorGraph.draw(panelX + margin, graphY, graphWidth, graphHeight);
    graphY += graphHeight + graphGap;
    encoderGraph.draw(panelX + margin, graphY, graphWidth, graphHeight);
    popStyle();
  }

  float uiScale() {
    return constrain(min(width / 1000.0, height / 800.0), 0.85, 1.5);
  }

  int uiMargin() {
    return max(10, round(12 * uiScale()));
  }

  int telemetryPanelWidth() {
    int availableWidth = max(180, width - 2 * uiMargin());
    int preferredWidth = round(width * 0.32);
    return min(max(260, preferredWidth), availableWidth);
  }

  int statusWidth() {
    int availableRight = showTelemetry ? width - telemetryPanelWidth() : width;
    return max(1, availableRight - 2 * uiMargin());
  }

  color sensorColour(int index) {
    color[] colours = {color(160, 60, 60), color(210, 120, 50),
      color(80, 150, 80), color(60, 120, 190), color(140, 70, 170)};
    return colours[index];
  }

  color tcpSensorColour(int index) {
    color[] colours = {color(225, 110, 110), color(245, 180, 70),
      color(105, 190, 105), color(80, 160, 230), color(185, 100, 210)};
    return colours[index];
  }

  /**
   * @brief Loads surface.png or creates the supplied A3 circular-line fallback.
   * @return A 1 pixel/mm surface image positioned using the configured offset.
   */
  PImage loadSurfaceImage() {
    PImage image = loadImage("surface.png");
    if (image != null && image.width > 0 && image.height > 0) return image;

    // A3 landscape is 420 x 297 mm. At 1 px/mm this generated test surface
    // has the same physical dimensions as the printed student sheet.
    image = createImage(420, 297, RGB);
    image.loadPixels();
    float circleRadius = 125.0;
    float lineWidth = 19.0;
    for (int py = 0; py < image.height; py++) {
      for (int px = 0; px < image.width; px++) {
        float dx = px - image.width / 2.0;
        float dy = py - image.height / 2.0;
        float distanceFromCentre = sqrt(dx * dx + dy * dy);
        boolean onLine = abs(distanceFromCentre - circleRadius) <= lineWidth / 2.0;
        image.pixels[py * image.width + px] = onLine ? color(0) : color(255);
      }
    }
    image.updatePixels();
    return image;
  }

  /** @brief Maintains the TCP connection and consumes bounded CSV input. */
  void updateTcpConnection() {
    if(simulationMode) {
      if(pendingTcpSocket!=null) { closeSocket(pendingTcpSocket);pendingTcpSocket=null;tcpAttemptInProgress=false; }
      tcpStatus="TCP disabled in simulation mode";
      return;
    }
    int now = millis();
    if (telemetryClient != null && !telemetryClient.active()) {
      telemetryClient.stop();
      telemetryClient = null;
      tcpStatus = "TCP: disconnected; retrying";
      resetLiveSession();
    }

    if (pendingTcpSocket != null) {
      Socket connectedSocket = pendingTcpSocket;
      pendingTcpSocket = null;
      tcpAttemptInProgress = false;
      try {
        telemetryClient = new Client(applet, connectedSocket);
        tcpStatus = "TCP: connected to " + tcpHost + ":" + tcpPort;
      }
      catch (Exception error) {
        telemetryClient = null;
        tcpStatus = "TCP: unavailable; retrying";
        closeSocket(connectedSocket);
      }
    }

    if (tcpAttemptFailed) {
      tcpAttemptFailed = false;
      tcpAttemptInProgress = false;
      tcpStatus = "TCP: unavailable; retrying";
    }

    if (telemetryClient == null && !tcpAttemptInProgress
      && now - lastTcpAttemptMs >= tcpRetryPeriodMs) {
      beginTcpConnectionAttempt();
    }

    int linesRead = 0;
    while (telemetryClient != null && telemetryClient.available() > 0 && linesRead < 20) {
      String line = telemetryClient.readStringUntil('\n');
      if (line == null) break;
      lastTcpLine = trim(line);
      recordPhysicalTcpLine(line);
      if (!routeEditor.handleLine(lastTcpLine, now) && tcpTelemetry.parse(lastTcpLine, now)) {
        routeEditor.onTelemetry(tcpTelemetry);
        handleTcpSample(tcpTelemetry);
      }
      linesRead++;
    }
  }

  /**
   * @brief Uses a parsed physical-robot record for graphing and live alignment.
   * @param sample Newly received StampC3 telemetry record.
   */
  void handleTcpSample(TCPTelemetry_c sample) {
    if (lastTcpTimestampMs >= 0 && sample.timestampMs < lastTcpTimestampMs) {
      resetLiveSession();
    }
    lastTcpTimestampMs = sample.timestampMs;
  }

  /** @brief Clears buffered TCP state and disarms the live-comparison run. */
  void resetLiveSession() {
    lastTcpTimestampMs = -1;
    tcpTelemetry = new TCPTelemetry_c();
  }

  /** @brief Starts a short asynchronous connection attempt to the StampC3. */
  void beginTcpConnectionAttempt() {
    lastTcpAttemptMs = millis();
    tcpAttemptInProgress = true;
    tcpStatus = "TCP: connecting to " + tcpHost + ":" + tcpPort;
    new Thread(new Runnable() {
      public void run() {
        connectTcpInBackground();
      }
    }).start();
  }

  void connectTcpInBackground() {
    Socket socket = new Socket();
    try {
      socket.connect(new InetSocketAddress(tcpHost, tcpPort), tcpConnectTimeoutMs);
      pendingTcpSocket = socket;
    }
    catch (Exception error) {
      closeSocket(socket);
      tcpAttemptFailed = true;
    }
  }

  void closeSocket(Socket socket) {
    try {
      socket.close();
    }
    catch (Exception ignored) {
    }
  }
}
