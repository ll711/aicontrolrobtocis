#ifndef CONTROLLER_H
#define CONTROLLER_H

// Include models before Arduino headers to avoid min/max macro collisions.
#include "Tree1PathController.h"
#include "Tree2MotorController.h"
#include "RouteCommandParser.h"
#include "Robot.h"
#include "RobotWifiAP.h"
#include "TaskTimer.h"
#include "OdometryModel.h"

// Firmware tag reported in the CFG line after START (override with -DTREE_FIRMWARE_TAG=\"...\").
#ifndef TREE_FIRMWARE_TAG
#define TREE_FIRMWARE_TAG "real_vehicle_feedback_v2"
#endif
#ifndef TREE2_DEBUG_EXTENDED
#define TREE2_DEBUG_EXTENDED 1
#endif
#ifndef TREE2_DEBUG_TELEMETRY
#define TREE2_DEBUG_TELEMETRY 1
#endif

// Odometry geometry. The course default (r = 16 mm, B = 90 mm) under-reports
// rotation by about 8 % on this robot: on ten held-out +/-180 deg turns against
// paper references its heading RMSE is 15.7 deg, versus 1.9 deg with the ruler
// calibration r = 16.85 mm, B = 86.888 mm (odometry archive 02_report_evidence,
// model.json). Set ODOMETRY_CALIBRATED_GEOMETRY=0 to restore the course default.
#ifndef ODOMETRY_CALIBRATED_GEOMETRY
#define ODOMETRY_CALIBRATED_GEOMETRY 1
#endif
#if ODOMETRY_CALIBRATED_GEOMETRY
#define ODOMETRY_WHEEL_RADIUS_MM 16.85f
#define ODOMETRY_WHEEL_SEPARATION_MM 86.888f
#else
#define ODOMETRY_WHEEL_RADIUS_MM 16.0f
#define ODOMETRY_WHEEL_SEPARATION_MM 90.0f
#endif

/** Path -> frozen HAT action/angle -> Tree 2 PWM difference -> motors. */
class Controller_c {
public:
    OdometryModel_c odometry;
    static const unsigned long UPDATE_INTERVAL_MS = 10;
    static const unsigned long MODEL_INTERVAL_MS = 50;
    static const unsigned long TELEMETRY_INTERVAL_MS = 50;

    Controller_c();
    // Copies/resamples a route in metres. Resets to WAITING; odometry is kept.
    // Invalid routes unload the old route. Call while stationary, then start.
    bool setPath(const tree1_embedded::Point* points, std::size_t count);
    bool pathReady() const { return path_controller.ready(); }
    const tree1_embedded::Output& lastDecision() const { return decision; }
    const char* lastError() const { return error; }
    bool isRunning() const { return mode == FOLLOWING_PATH; }
    // Hardware/model faults and lost remote sessions revoke this flag. A STOP
    // command alone preserves a successfully uploaded route for an explicit restart.
    bool remoteRouteReady() const { return remote_route_ready && pathReady(); }

    // Restarts path progress and returns to WAITING. The next update sends zero
    // PWM; call robot.setMotorPWM(0, 0) as well when an immediate stop is needed.
    // Odometry remains unchanged; reset it explicitly before a new trial.
    void reset();
    uint8_t getSignal() const;
    // Zero resets; nonzero starts a loaded path only from WAITING. STOPPED is
    // latched (including I2C faults) until an explicit reset and new start.
    void setSignal(uint8_t requested_signal);
    void update(Robot_c& robot, RobotWifiAP_c& server);

private:
    enum Mode { WAITING, FOLLOWING_PATH, STOPPED };
    uint8_t signal;
    Mode mode;
    bool encoder_baseline_seen = false;
    const char* error = "";
    tree1_embedded::Tree1PathController path_controller;
    tree1_embedded::Output decision{};
    TaskTimer_c update_timer;
    TaskTimer_c model_timer;
    TaskTimer_c telemetry_timer;

    // Network editing owns the run after the first client connects. A hardware
    // button cannot restart a stopped/disconnected remote session.
    route_commands::Parser command_parser;
    bool remote_owned = false;
    bool remote_connected = false;
    bool remote_route_ready = false;
    uint32_t remote_generation = 0;
    unsigned long last_remote_command_ms = 0;
    unsigned long last_status_ms = 0;
    class RemoteSink;
    bool stopRemote(Robot_c& robot);
    void loseRemoteConnection(Robot_c& robot, RobotWifiAP_c& server, const char* reason);
    void serviceRemote(Robot_c& robot, RobotWifiAP_c& server, unsigned long now);
    bool publishStatus(RobotWifiAP_c& server);

    void runDecisionTrees(Robot_c& robot, RobotWifiAP_c& server, unsigned long now);
    // Encoder counts at the previous Tree decision, for wheel-motion feedback.
    int32_t decision_left_count = 0, decision_right_count = 0;
    bool decision_counts_valid = false;
    tree2_feasibility::MotionState motion_state;
    tree2_motor::Diagnostics diagnostics{};
    tree1_model::Action last_action = tree1_model::Action::STOP;
    tree2_feasibility::Status last_status = tree2_feasibility::Status::NotApplied;
    // One "DBG,..." line per decision (TCP and Serial); the 14-field telemetry
    // line is unchanged, so existing CSV loggers ignore these lines.
    void publishDebug(Robot_c& robot, RobotWifiAP_c& server, unsigned long now,
                      int32_t delta_left, int32_t delta_right, const char* reason);
    // "DBX,..." line after each DBG line (TREE2_DEBUG_EXTENDED): PWM tiers, learned
    // floors, stall counters and the Tree 1 mode-switch reason. A separate prefix, so
    // parsers that read the 36-field DBG line are unaffected.
    bool publishConfig(RobotWifiAP_c& server);
    void publishDebugExtended(Robot_c& robot, RobotWifiAP_c& server, unsigned long now, const char* reason);
    void stopWithError(Robot_c& robot, const char* message);
    // Original 14 CSV columns: x/y in mm, theta CCW radians. Final signal is
    // start state, not the model direction; inspect lastDecision() for direction.
    void publishTelemetry(Robot_c& robot, RobotWifiAP_c& server, unsigned long timestamp_ms);
};
#endif
