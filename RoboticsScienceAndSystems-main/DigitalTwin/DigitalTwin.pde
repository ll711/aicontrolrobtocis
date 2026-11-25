import processing.net.*;
import processing.core.PApplet;
import java.net.*;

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

/** @brief Configures Processing's initial drawing surface.
 *  @details DIGITALTWIN_SIZE=WIDTHxHEIGHT overrides the window in sketch units.
 *  A HiDPI display renders it at pixelDensity(2), so 780x470 is 1560x940 px. */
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

/** @brief Creates the resizable simulator window and its application state. */
void setup() {
  
  // Keep a normal window (rather than fullscreen) so students can resize it
  // or place it beside their controller code. Starting at the display size
  // gives the same practical benefit as maximising it at launch.
  surface.setResizable(true);
  
  //surface.setSize(displayWidth, displayHeight);
  //surface.setLocation(0, 0);
  surface.setTitle("Robot Route Studio - Two-tree simulation / physical robot");
  simulator = new Simulator(this, SURFACE_OFFSET_X_MM, SURFACE_OFFSET_Y_MM);
  automation = new Automation_c(simulator);
  
}

/** @brief Advances the application state and renders one frame. */
void draw() {
  simulator.update();
  automation.update();
  simulator.draw();
}

/** @brief Forwards keyboard input to the simulator controls.
 * @see Simulator#handleKey(char, int)
 */
void keyPressed() {
  simulator.handleKey(key, keyCode);
}

void mousePressed() { simulator.routeEditor.mousePressed(); }
void mouseDragged() { simulator.routeEditor.mouseDragged(); }
void mouseReleased() { simulator.routeEditor.mouseReleased(); }
void mouseWheel(processing.event.MouseEvent event) {
  simulator.routeEditor.mouseWheel(event.getCount());
}
