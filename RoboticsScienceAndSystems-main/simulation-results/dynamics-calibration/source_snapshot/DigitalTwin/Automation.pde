/**
 * @brief Optional, opt-in UI automation used for reproducible screenshots.
 * @details Disabled unless -Ddigitaltwin.script=index:delayMs,... is supplied.
 * Each entry calls RouteEditor_c.activate(), the same handler a mouse press on
 * the route-editor button invokes, so the sketch follows the documented GUI
 * sequence (Simulation, Square demo, Reset pose, Load into sim, START).
 */
class Automation_c {
  final Simulator sim;
  final int[] buttons;
  final int[] delaysMs;
  int next = 0;
  long startedMs = -1;

  Automation_c(Simulator owner) {
    sim = owner;
    String spec = System.getProperty("digitaltwin.script", "").trim();
    // Processing's --run launcher starts the sketch in a child JVM, so the
    // environment variable is the reliable channel for an external driver.
    if (spec.length() == 0) {
      String fromEnvironment = System.getenv("DIGITALTWIN_SCRIPT");
      if (fromEnvironment != null) spec = fromEnvironment.trim();
    }
    if (spec.length() == 0) {
      buttons = new int[0];
      delaysMs = new int[0];
      return;
    }
    String[] parts = split(spec, ',');
    buttons = new int[parts.length];
    delaysMs = new int[parts.length];
    for (int i = 0; i < parts.length; i++) {
      String[] field = split(parts[i].trim(), ':');
      buttons[i] = Integer.parseInt(field[0].trim());
      delaysMs[i] = field.length > 1 ? Integer.parseInt(field[1].trim()) : 0;
    }
    println("automation: " + buttons.length + " queued button actions from " + spec);
  }

  boolean active() { return buttons.length > 0; }

  /** @brief Fires every queued action whose delay has elapsed. */
  void update() {
    if (!active()) return;
    if (startedMs < 0) startedMs = millis();
    while (next < buttons.length && millis() - startedMs >= delaysMs[next]) {
      apply(buttons[next]);
      next++;
    }
  }

  void apply(int index) {
    if (sim.routeEditor.enabled(index)) {
      sim.routeEditor.activate(index);
      println("automation: button " + index + " -> " + sim.routeEditor.message);
    } else {
      // Retry on the next frame instead of silently skipping a step.
      next--;
      delaysMs[next] = (int)(millis() - startedMs) + 100;
      println("automation: button " + index + " not enabled yet");
    }
  }
}
