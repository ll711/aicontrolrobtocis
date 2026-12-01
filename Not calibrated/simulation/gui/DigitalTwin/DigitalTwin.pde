
import processing.net.*;
import processing.core.PApplet;
import java.net.*;
import java.io.BufferedWriter;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.nio.charset.StandardCharsets;
import java.time.LocalDateTime;
import java.time.format.DateTimeFormatter;

/** @brief Initial application-window width in screen pixels. */
final int WINDOW_WIDTH = 1000;

/** @brief Initial application-window height in screen pixels. */
final int WINDOW_HEIGHT = 800;

/** @brief Initial surface-image x offset from the world origin, in mm. */
final float SURFACE_OFFSET_X_MM = 135.0;

/** @brief Initial surface-image y offset from the world origin, in mm. */
final float SURFACE_OFFSET_Y_MM = 0.0;

/** @brief Application-level owner of the simulated robot and UI. */
Simulator simulator;

/** @brief Optional scripted UI actions used for reproducible GUI runs. */
Automation_c automation;

/** @brief Physical robot TCP data logger. */
PhysicalTcpLogger physicalLogger;

/** @brief Physical experiment data directory. */
final String PHYSICAL_LOG_DIR =
  "D:/github/aicontrolrobtocis/Not calibrated/results/physical_logs";  // copy of the GUI: logs stay in this study folder

/** @brief L-key guard (real-vehicle feedback round): the 2026-11-30 folder holds many
 * 3-15 line recordings because an OS key auto-repeat / double press toggled the
 * recording off again. A toggle now needs a fresh key press (not an auto-repeat)
 * and at least L_KEY_DEBOUNCE_MS since the previous toggle. */
final int L_KEY_DEBOUNCE_MS = 800;
boolean lKeyHeld = false;
int lastLToggleMs = -100000;


/* =========================================================
   Application settings
   ========================================================= */

void settings() {
  int canvasWidth = WINDOW_WIDTH;
  int canvasHeight = WINDOW_HEIGHT;

  String override = System.getenv("DIGITALTWIN_SIZE");

  if (override != null && override.indexOf('x') > 0) {
    String[] parts = override.trim().split("x");

    try {
      canvasWidth = Integer.parseInt(parts[0].trim());
      canvasHeight = Integer.parseInt(parts[1].trim());
    }
    catch (Exception ignored) {
      canvasWidth = WINDOW_WIDTH;
      canvasHeight = WINDOW_HEIGHT;
    }
  }

  size(canvasWidth, canvasHeight);
}


/* =========================================================
   Application setup
   ========================================================= */

void setup() {

  surface.setResizable(true);

  surface.setTitle(
    "Robot Route Studio - Two-tree simulation / physical robot"
  );

  simulator = new Simulator(
    this,
    SURFACE_OFFSET_X_MM,
    SURFACE_OFFSET_Y_MM
  );

  automation = new Automation_c(simulator);

  // Initialise physical robot data logger.
  physicalLogger = new PhysicalTcpLogger();

  // Close the recording file when Processing exits.
  registerMethod("dispose", physicalLogger);

  println("========================================");
  println("Physical robot data logger ready.");
  println("Press L to start / stop recording.");
  println("Log directory: " + PHYSICAL_LOG_DIR);
  println("========================================");
}


/* =========================================================
   Main application loop
   ========================================================= */

void draw() {

  simulator.update();
  automation.update();
  simulator.draw();

  if (physicalLogger != null) {

    // Stop physical recording when returning to simulation.
    if (simulator.simulationMode &&
        physicalLogger.isRecording()) {

      physicalLogger.stop();
    }

    // Periodically flush buffered telemetry.
    physicalLogger.flushIfDue();
  }
}


/* =========================================================
   Keyboard controls
   ========================================================= */

void keyPressed() {

  // L: start or stop physical robot recording.
  if (key == 'l' || key == 'L') {

    // Ignore auto-repeat while the key is held and presses inside the debounce window.
    if (lKeyHeld || millis() - lastLToggleMs < L_KEY_DEBOUNCE_MS) {
      lKeyHeld = true;
      return;
    }
    lKeyHeld = true;
    lastLToggleMs = millis();

    if (physicalLogger.isRecording()) {

      physicalLogger.stop();

      surface.setTitle(
        "Robot Route Studio - Recording stopped"
      );

    } else {

      if (simulator.simulationMode) {
        println("Recording unavailable in simulation mode.");
        return;
      }

      physicalLogger.start();

      if (physicalLogger.isRecording()) {
        surface.setTitle(
          "Robot Route Studio - RECORDING PHYSICAL ROBOT"
        );
      }
    }

    return;
  }

  // Preserve all original keyboard controls.
  simulator.handleKey(key, keyCode);
}


/** @brief Releases the L-key auto-repeat guard. */
void keyReleased() {
  if (key == 'l' || key == 'L') lKeyHeld = false;
}


/* =========================================================
   Original mouse controls
   ========================================================= */

void mousePressed() {
  simulator.routeEditor.mousePressed();
}

void mouseDragged() {
  simulator.routeEditor.mouseDragged();
}

void mouseReleased() {
  simulator.routeEditor.mouseReleased();
}

void mouseWheel(processing.event.MouseEvent event) {
  simulator.routeEditor.mouseWheel(event.getCount());
}


/* =========================================================
   TCP recording interface

   Called by Simulator.updateTcpConnection() before parsing
   any incoming robot telemetry.
   ========================================================= */

void recordPhysicalTcpLine(String line) {

  if (physicalLogger != null) {
    physicalLogger.record(line);
  }
}

/** @brief Records one OUTGOING command (STOP, ROUTE_BEGIN/POINT/END, START, RESET_POSE,
 * PING) as "TX <command>" in the same TSV, so route coordinates and the command
 * sequence are saved with the robot's replies. Old converters file it under events. */
void recordPhysicalTxLine(String command) {

  if (physicalLogger != null) {
    physicalLogger.recordTx(command);
  }
}


/* =========================================================
   Physical robot data logger
   ========================================================= */

public class PhysicalTcpLogger {

  private BufferedWriter writer = null;

  private Path logPath = null;

  private int lastFlushMs = 0;

  private long recordedLines = 0;

  private final int FLUSH_INTERVAL_MS = 250;

  // Real-vehicle feedback round: per-kind counters, last CFG line, sidecar metadata.
  private String experimentId = "";
  private String startedAt = "";
  private String lastConfigLine = "";
  private long txLines = 0, debugLines = 0, extendedLines = 0, ackLines = 0,
    statusLines = 0, errorLines = 0, telemetryLines = 0, otherLines = 0;


  /** @brief Returns whether a recording is active. */
  public synchronized boolean isRecording() {
    return writer != null;
  }


  /** @brief Starts a new independent physical experiment log. */
  public synchronized void start() {

    if (writer != null) {
      return;
    }

    try {

      Path directory = Paths.get(PHYSICAL_LOG_DIR);

      Files.createDirectories(directory);

      String timestamp = LocalDateTime.now().format(
        DateTimeFormatter.ofPattern("yyyyMMdd_HHmmss_SSS")
      );

      // Generate a unique filename without overwriting old data.
      logPath = Files.createTempFile(
        directory,
        "run_" + timestamp + "_",
        ".tsv"
      );

      writer = Files.newBufferedWriter(
        logPath,
        StandardCharsets.UTF_8
      );

      writer.write("host_ms\traw_tcp_line");
      writer.newLine();
      writer.flush();

      recordedLines = 0;
      lastFlushMs = millis();
      txLines = debugLines = extendedLines = ackLines = statusLines = errorLines = telemetryLines = otherLines = 0;
      lastConfigLine = "";
      startedAt = LocalDateTime.now().toString();
      String name = logPath.getFileName().toString();
      experimentId = name.substring(0, name.length() - 4);
      writeMetadata("recording");

      println("========================================");
      println("PHYSICAL RECORDING STARTED");
      println("File: " + logPath.toString());
      println("========================================");

    }
    catch (IOException error) {

      println("ERROR: Unable to start recording.");
      println(error.getMessage());

      stop();
    }
  }


  /** @brief Records one complete incoming TCP line. */
  public synchronized void record(String line) {

    if (writer == null || line == null) {
      return;
    }

    try {

      // Remove only the transport line terminators.
      String raw = line;

      if (raw.endsWith("\n")) {
        raw = raw.substring(0, raw.length() - 1);
      }

      if (raw.endsWith("\r")) {
        raw = raw.substring(0, raw.length() - 1);
      }

      // Preserve the original robot record.
      writer.write(Integer.toString(millis()));
      writer.write("\t");
      writer.write(raw);
      writer.newLine();

      recordedLines++;
      countKind(raw);

    }
    catch (IOException error) {

      println("ERROR: Physical recording write failed.");
      println(error.getMessage());

      stop();
    }
  }


  /** @brief Records one outgoing command as "TX <command>". */
  public synchronized void recordTx(String command) {

    if (writer == null || command == null) {
      return;
    }

    try {

      String raw = command.trim();
      writer.write(Integer.toString(millis()));
      writer.write("\tTX ");
      writer.write(raw);
      writer.newLine();
      recordedLines++;
      txLines++;
    }
    catch (IOException error) {

      println("ERROR: Physical recording write failed.");
      println(error.getMessage());

      stop();
    }
  }


  private void countKind(String raw) {
    if (raw.startsWith("DBG,")) debugLines++;
    else if (raw.startsWith("DBX,")) extendedLines++;
    else if (raw.startsWith("CFG,")) { lastConfigLine = raw; otherLines++; }
    else if (raw.startsWith("ACK")) ackLines++;
    else if (raw.startsWith("STATUS")) {
      statusLines++;
      if (raw.indexOf("error=none") < 0 && raw.indexOf("error=") >= 0) errorLines++;
    }
    else if (raw.startsWith("ERR") || raw.startsWith("NACK")) errorLines++;
    else if (raw.length() > 0 && Character.isDigit(raw.charAt(0))) telemetryLines++;
    else otherLines++;
  }


  private String jsonEscape(String v) {
    StringBuilder b = new StringBuilder();
    for (int i = 0; i < v.length(); i++) {
      char c = v.charAt(i);
      if (c == '"' || c == '\\') b.append('\\').append(c);
      else if (c < 0x20) b.append(' ');
      else b.append(c);
    }
    return b.toString();
  }


  /** @brief Writes <run>.meta.json beside the TSV (experiment id, route as uploaded,
   * firmware CFG line, line counts). Overwritten at start and at stop. */
  private void writeMetadata(String state) {

    if (logPath == null) {
      return;
    }

    try {

      StringBuilder route = new StringBuilder("[");
      if (simulator != null && simulator.routeEditor != null) {
        java.util.ArrayList<PVector> pts = simulator.routeEditor.uploadPoints;
        for (int i = 0; i < pts.size(); i++) {
          if (i > 0) route.append(", ");
          route.append(String.format(java.util.Locale.US, "[%.3f, %.3f]", pts.get(i).x, pts.get(i).y));
        }
      }
      route.append("]");
      String json = "{\n" +
        "  \"experiment_id\": \"" + jsonEscape(experimentId) + "\",\n" +
        "  \"state\": \"" + state + "\",\n" +
        "  \"started_at\": \"" + jsonEscape(startedAt) + "\",\n" +
        "  \"written_at\": \"" + LocalDateTime.now().toString() + "\",\n" +
        "  \"tsv\": \"" + jsonEscape(logPath.getFileName().toString()) + "\",\n" +
        "  \"route_mm_last_upload\": " + route + ",\n" +
        "  \"route_note\": \"route as last uploaded by this GUI; the authoritative copy is the TX ROUTE_POINT lines (metres)\",\n" +
        "  \"firmware_cfg_line\": \"" + jsonEscape(lastConfigLine) + "\",\n" +
        "  \"firmware_cfg_note\": \"empty: firmware before the real-vehicle feedback round (no CFG line), e.g. 04a9f5a4a / stampc3_pwm45\",\n" +
        "  \"lines\": {\"total\": " + recordedLines + ", \"tx\": " + txLines + ", \"telemetry\": " + telemetryLines +
        ", \"dbg\": " + debugLines + ", \"dbx\": " + extendedLines + ", \"ack\": " + ackLines +
        ", \"status\": " + statusLines + ", \"errors\": " + errorLines + ", \"other\": " + otherLines + "}\n" +
        "}\n";
      String name = logPath.getFileName().toString();
      Path meta = logPath.resolveSibling(name.substring(0, name.length() - 4) + ".meta.json");
      Files.write(meta, json.getBytes(StandardCharsets.UTF_8));
    }
    catch (Exception error) {

      println("WARNING: metadata not written: " + error.getMessage());
    }
  }


  /** @brief Periodically flushes telemetry to disk. */
  public synchronized void flushIfDue() {

    if (writer == null) {
      return;
    }

    int now = millis();

    if (now - lastFlushMs >= FLUSH_INTERVAL_MS) {

      try {

        writer.flush();
        lastFlushMs = now;

      }
      catch (IOException error) {

        println("ERROR: Physical recording flush failed.");
        println(error.getMessage());

        stop();
      }
    }
  }


  /** @brief Stops recording and closes the current file. */
  public synchronized void stop() {

    if (writer == null) {
      return;
    }

    BufferedWriter closingWriter = writer;
    writer = null;
    writeMetadata("stopped");

    try {

      closingWriter.close();

      println("========================================");
      println("PHYSICAL RECORDING STOPPED");
      println("Recorded lines: " + recordedLines);
      println("Saved file: " + logPath.toString());
      println("========================================");

    }
    catch (IOException error) {

      println("ERROR: Unable to close recording cleanly.");
      println(error.getMessage());
    }
  }


  /** @brief Processing shutdown callback. */
  public synchronized void dispose() {

    stop();
  }
}
