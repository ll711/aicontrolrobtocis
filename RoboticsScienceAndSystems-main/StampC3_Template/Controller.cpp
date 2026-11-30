#include "Controller.h"
#include <cstring>

const unsigned long Controller_c::UPDATE_INTERVAL_MS;
const unsigned long Controller_c::MODEL_INTERVAL_MS;
const unsigned long Controller_c::TELEMETRY_INTERVAL_MS;

class Controller_c::RemoteSink final : public route_commands::Sink {
public:
    RemoteSink(Controller_c& owner, Robot_c& hardware) : controller(owner), robot(hardware) {}
    bool stop() override { return controller.stopRemote(robot); }
    bool commitRoute(const tree1_embedded::Point* points, std::size_t count) override {
        // The parser validates all points and the 4 m length bound first. The
        // default 4096-sample Tree 1 buffer therefore fits the entire route.
        const bool loaded = controller.setPath(points, count);
        controller.remote_route_ready = loaded;
        return loaded;
    }
    bool start() override {
        if (!controller.remoteRouteReady() || controller.mode != WAITING) return false;
        controller.setSignal(1);
        return controller.isRunning();
    }
    bool resetPose() override {
        controller.odometry.reset();
        controller.encoder_baseline_seen = false;
        return true;
    }
private:
    Controller_c& controller;
    Robot_c& robot;
};

bool Controller_c::stopRemote(Robot_c& robot) {
    remote_owned = true;
    if (!robot.setMotorPWM(0, 0)) {
        stopWithError(robot, "motor stop write failed");
        return false;
    }
    reset();
    return true;
}

void Controller_c::loseRemoteConnection(Robot_c& robot, RobotWifiAP_c& server, const char* reason) {
    command_parser.disconnect();
    remote_route_ready = false;
    remote_connected = false;
    server.disconnectClient();
    stopRemote(robot);
    if (error[0] == '\0') error = reason;
}

void Controller_c::serviceRemote(Robot_c& robot, RobotWifiAP_c& server, unsigned long now) {
    const bool connected = server.clientConnected();
    const uint32_t generation = server.connectionGeneration();
    bool changed = false;
    if (connected && (!remote_connected || generation != remote_generation)) {
        command_parser.disconnect();
        remote_route_ready = false;
        stopRemote(robot);
        remote_connected = true;
        remote_generation = generation;
        last_remote_command_ms = now;
        changed = true;
    } else if (!connected && remote_connected) {
        loseRemoteConnection(robot, server, "remote disconnected; upload route again");
    }
    if (!connected) return;

    RemoteSink sink(*this, robot);
    for (std::size_t bytes = 0; bytes < 512 && server.available() > 0; ++bytes) {
        const int incoming = server.read();
        if (incoming < 0) break;
        const auto result = command_parser.feed(static_cast<char>(incoming), sink);
        if (result == route_commands::Result::None) continue;
        if (result == route_commands::Result::Accepted) {
            last_remote_command_ms = now;
        } else {
            remote_route_ready = false;
            stopRemote(robot);
            if (error[0] == '\0') error = "remote command rejected; upload route again";
        }
        if (!server.printf("%s\n", command_parser.lastResponse())) {
            // In particular, a START that cannot be acknowledged must not reach
            // the motor-control portion of this same update as a running state.
            loseRemoteConnection(robot, server, "remote response write failed; upload route again");
            return;
        }
        // Configuration snapshot after each acknowledged START, so every logged run
        // records the firmware tag and the PWM / feasibility parameters it ran with.
        if (std::strncmp(command_parser.lastResponse(), "ACK START", 9) == 0 && !publishConfig(server)) {
            loseRemoteConnection(robot, server, "remote config write failed; upload route again");
            return;
        }
        changed = true;
    }
    if ((isRunning() || remote_route_ready || command_parser.uploading()) &&
        now - last_remote_command_ms >= 3000) {
        command_parser.disconnect();
        remote_route_ready = false;
        stopRemote(robot);
        if (error[0] == '\0') error = "remote heartbeat timeout; upload route again";
        changed = true;
    }
    if (changed || now - last_status_ms >= 250) {
        if (!publishStatus(server)) {
            loseRemoteConnection(robot, server, "remote status write failed; upload route again");
            return;
        }
        last_status_ms = now;
    }
}

bool Controller_c::publishConfig(RobotWifiAP_c& server) {
    const auto& c = tree2_feasibility::DEPLOYED_COMPENSATION;
    const auto& h = path_controller.headingFeedback();
    return server.printf("CFG,fw=%s,fwd=%.0f,rev=%.0f,rot=%.0f,floors=%d/%d/%d/%d,dz=%d,move=%u,"
                         "pivot_fb=%u/%u,ceil=%d,wheel_abort=%u,abort=%u,gate=%.0f,feas=%u/%.3f/%u/%u/%u\n",
        TREE_FIRMWARE_TAG, tree2_motor::FORWARD_PWM, tree2_motor::REVERSE_PWM, tree2_motor::ROTATE_PWM_LIMIT,
        static_cast<int>(tree2_feasibility::FORWARD_LIMITS.left.start), static_cast<int>(tree2_feasibility::FORWARD_LIMITS.left.sustain),
        static_cast<int>(tree2_feasibility::FORWARD_LIMITS.right.start), static_cast<int>(tree2_feasibility::FORWARD_LIMITS.right.sustain),
        c.enabled ? 1 : 0, static_cast<unsigned>(c.movingCounts),
        static_cast<unsigned>(c.pivotFallbackDecisions), static_cast<unsigned>(c.pivotFallbackHold),
        static_cast<int>(c.compCeiling), static_cast<unsigned>(c.wheelAbortDecisions),
        static_cast<unsigned>(c.abortDecisions), h.gate_deg, h.feas_decisions, h.feas_speed_mps,
        h.feas_slow_decisions, h.feas_min_hold, h.feas_cooldown);
}

bool Controller_c::publishStatus(RobotWifiAP_c& server) {
    const char* action = decision.mode == tree1_model::Action::FORWARD ? "FORWARD" :
        decision.mode == tree1_model::Action::REVERSE ? "REVERSE" :
        decision.mode == tree1_model::Action::ROTATE ? "ROTATE" : "STOP";
    return server.printf("STATUS mode=%s route_ready=%d action=%s progress=%u points=%u error=%s\n",
        isRunning() ? "RUNNING" : mode == STOPPED ? "STOPPED" : "WAITING",
        remoteRouteReady() && !command_parser.uploading() ? 1 : 0, action,
        static_cast<unsigned>(decision.geometry.progress_index),
        static_cast<unsigned>(path_controller.sampleCount()), error[0] ? error : "none");
}

Controller_c::Controller_c()
    : odometry(ODOMETRY_WHEEL_RADIUS_MM, ODOMETRY_WHEEL_SEPARATION_MM, 358.3f),
      update_timer(UPDATE_INTERVAL_MS), model_timer(MODEL_INTERVAL_MS),
      telemetry_timer(TELEMETRY_INTERVAL_MS) {
    reset();
}

bool Controller_c::setPath(const tree1_embedded::Point* points, std::size_t count) {
    remote_route_ready = false;
    reset();
    const bool loaded = path_controller.loadPath(points, count);
    if (!loaded) error = path_controller.lastError();
    return loaded;
}

void Controller_c::reset() {
    signal = 0;
    mode = WAITING;
    encoder_baseline_seen = false;
    decision = {};
    error = "";
    path_controller.reset();
    decision_counts_valid = false;
    motion_state.reset();
    diagnostics = {};
    last_action = tree1_model::Action::STOP;
    last_status = tree2_feasibility::Status::NotApplied;
}

uint8_t Controller_c::getSignal() const { return signal; }

void Controller_c::setSignal(uint8_t requested_signal) {
    if (requested_signal == 0) {
        reset();
    } else if (signal == 0) {
        if (!path_controller.ready()) {
            error = path_controller.lastError();
            return;
        }
        signal = 1;
        mode = FOLLOWING_PATH;
        error = "";
    }
}

void Controller_c::stopWithError(Robot_c& robot, const char* message) {
    mode = STOPPED;
    // A failed hardware/model cycle cannot resume a previously acknowledged
    // remote route. Publish route_ready=0 and require a new complete upload,
    // matching reconnect/heartbeat failure and the GUI's Start gate.
    remote_route_ready = false;
    decision = {};
    error = message;
    robot.setMotorPWM(0, 0); // Failed bus writes are retried on following cycles.
}

void Controller_c::update(Robot_c& robot, RobotWifiAP_c& server) {
    const unsigned long now = robot.getMillis();
    serviceRemote(robot, server, now);
    if (!update_timer.isReady(now)) return;
    update_timer.resetTimer(now);

    robot.getSurfaceSensors(); // Retained for the existing telemetry format.
    const bool encoders_ok = robot.getEncoders();
    const bool first_encoder_sample = encoders_ok && !encoder_baseline_seen;
    bool pose_updated = false;
    if (encoders_ok) {
        pose_updated = odometry.update(robot.getLeftEncoderCount(), robot.getRightEncoderCount());
        encoder_baseline_seen = true;
    }
    robot.getPose(); // Diagnostic cache only; AI uses the local encoder pose.

    if (!remote_owned && signal == 0 && robot.isButtonPressed()) setSignal(1);

    if (mode == FOLLOWING_PATH) {
        if (!encoders_ok || (!pose_updated && !first_encoder_sample)) {
            stopWithError(robot, "encoder acquisition or odometry failed");
        } else if (first_encoder_sample) {
            // The first absolute encoder snapshot only establishes a baseline.
            if (!robot.setMotorPWM(0, 0)) stopWithError(robot, "motor write failed");
        } else if (model_timer.isReady(now)) {
            model_timer.resetTimer(now);
            runDecisionTrees(robot, server, now);
        }
    } else {
        if (!robot.setMotorPWM(0, 0)) error = "motor stop write failed";
    }

    if (telemetry_timer.isReady(now)) {
        telemetry_timer.resetTimer(now);
        publishTelemetry(robot, server, now);
    }
}

void Controller_c::runDecisionTrees(Robot_c& robot, RobotWifiAP_c& server, unsigned long now) {
    // Local odometry is in millimetres; Tree 1 was trained in metres.
    // Both pose interfaces use CCW-positive yaw. Do not negate theta here.
    const tree1_embedded::Pose pose = {
        odometry.pose.x * 0.001, odometry.pose.y * 0.001, odometry.pose.theta
    };
    // The decision timestamp lets Tree 1 measure the heading rate over the real interval.
    // Tree 2 -> Tree 1 feasibility report from the previous decision.
    path_controller.setMotionReport(motion_state.infeasible);
    if (!path_controller.stepAt(pose, now, decision)) {
        stopWithError(robot, path_controller.lastError());
        return;
    }

    // Wheel motion since the previous decision (forward counts positive).
    const int32_t left_count = robot.getLeftEncoderCount();
    const int32_t right_count = robot.getRightEncoderCount();
    tree2_feasibility::Feedback feedback;
    feedback.valid = decision_counts_valid;
    feedback.left = decision_counts_valid ? left_count - decision_left_count : 0;
    feedback.right = decision_counts_valid ? right_count - decision_right_count : 0;
    decision_left_count = left_count;
    decision_right_count = right_count;
    decision_counts_valid = true;

    tree2_motor::Command command;
    if (!tree2_motor::predict(decision, robot.getLeftMotorPWM(), robot.getRightMotorPWM(),
                              &feedback, &motion_state, command, &diagnostics)) {
        stopWithError(robot, diagnostics.stallAbort ? "motor stall: no encoder motion while driven (safe stop)"
                                                    : "invalid Tree 2 input or output");
        return;
    }
    const char* reason =
        (decision.supervisor == tree1_embedded::Supervisor::Feasibility) ? "TREE2_INFEASIBLE_ROTATE" :
        decision.mode != last_action ? "TREE1_ACTION_CHANGE" :
        diagnostics.feasibility.status != last_status ? "FEASIBILITY_STATUS_CHANGE" :
        (diagnostics.feasibility.boostLeft || diagnostics.feasibility.boostRight) ? "STALL_RECOVERY_BOOST" : "-";
    last_action = decision.mode;
    last_status = diagnostics.feasibility.status;
    if (decision.mode == tree1_model::Action::STOP) mode = STOPPED;
    if (!robot.setMotorPWM(command.left, command.right)) {
        stopWithError(robot, "motor write failed");
        return;
    }
#if TREE2_DEBUG_TELEMETRY
    publishDebug(robot, server, now, feedback.left, feedback.right, reason);
#if TREE2_DEBUG_EXTENDED
    if (isRunning() || mode == STOPPED) publishDebugExtended(robot, server, now, reason);
#endif
#else
    (void)server; (void)now; (void)reason;
#endif
}

void Controller_c::publishDebug(Robot_c& robot, RobotWifiAP_c& server, unsigned long now,
                                int32_t delta_left, int32_t delta_right, const char* reason) {
    constexpr double deg = 57.29577951308232;
    const char* action = decision.mode == tree1_model::Action::FORWARD ? "FORWARD" :
        decision.mode == tree1_model::Action::REVERSE ? "REVERSE" :
        decision.mode == tree1_model::Action::ROTATE ? "ROTATE" : "STOP";
    const auto& d = diagnostics;
    const auto& f = d.feasibility;
    // DBG,t_ms,action,branch,target_heading_ccw_deg,heading_error_cw_deg,leaf_id,
    // leaf_value,interpolated,envelope,tree2_difference,speed_scale,cos_scale,
    // distance_scale,base,pre_left,pre_right,feasibility,min_left,min_right,
    // boost_left,boost_right,moving_left,moving_right,base_min,final_left,
    // final_right,enc_delta_left,enc_delta_right,reason,heading_rate_cw_deg_s,
    // rate_valid,predicted_error_cw_deg,tree1_speed_scale,lookahead_mm,supervisor
    // (the six heading-feedback fields are appended so older parsers keep working)
    const char* format = "DBG,%lu,%s,%s,%.2f,%.2f,%d,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.3f,"
                         "%d,%d,%s,%d,%d,%d,%d,%d,%d,%.2f,%d,%d,%ld,%ld,%s,%.2f,%d,%.2f,%.3f,%.1f,%u\n";
#define TREE2_DEBUG_ARGS now, action, tree2_motor::branchName(d.branch), \
        -d.targetHeadingCwRad * deg, d.headingErrorRad * deg, d.leafId, \
        static_cast<double>(d.leafValue), static_cast<double>(d.interpolated), \
        static_cast<double>(d.envelope), static_cast<double>(d.difference), \
        static_cast<double>(d.speedScale), d.cosScale, d.distanceScale, d.base, \
        d.preLeft, d.preRight, tree2_feasibility::statusName(f.status), f.minLeft, f.minRight, \
        f.boostLeft, f.boostRight, f.movingLeft ? 1 : 0, f.movingRight ? 1 : 0, f.baseMin, \
        d.finalLeft, d.finalRight, static_cast<long>(delta_left), static_cast<long>(delta_right), reason, \
        decision.heading_rate_cw * deg, decision.heading_rate_valid ? 1 : 0, decision.predicted_delta * deg, \
        decision.speed_scale, decision.lookahead_m * 1000.0, static_cast<unsigned>(decision.supervisor)
    if (remote_connected && !server.printf(format, TREE2_DEBUG_ARGS)) {
        loseRemoteConnection(robot, server, "remote debug write failed; upload route again");
    }
    if (Serial) Serial.printf(format, TREE2_DEBUG_ARGS);
#undef TREE2_DEBUG_ARGS
}

void Controller_c::publishDebugExtended(Robot_c& robot, RobotWifiAP_c& server, unsigned long now,
                                        const char* reason) {
    const auto& d = diagnostics;
    const auto& f = d.feasibility;
    const auto& m = motion_state;
    // DBX,t_ms,status,nominal_left,nominal_right,min_left,min_right,learned_left,
    // learned_right,boost_left,boost_right,final_left,final_right,comp_ceiling,
    // stall_left,stall_right,no_motion,pivot_stall,pivot_hold,infeasible,
    // speed_mm_s,supervisor,feas_rotation,feas_cooldown,reason
    // nominal = Tree 2 command before feasibility; min = minimum effective PWM
    // (sustain/start floor + learned + boost); final = command written to the motors.
    const char* format = "DBX,%lu,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%u,%u,%u,%u,%u,%.1f,%u,%d,%u,%s\n";
#define TREE2_DBX_ARGS now, tree2_feasibility::statusName(f.status), d.preLeft, d.preRight, \
        f.minLeft, f.minRight, f.learnedLeft, f.learnedRight, f.boostLeft, f.boostRight, \
        d.finalLeft, d.finalRight, static_cast<int>(TREE2_DZ_COMP_CEILING), \
        static_cast<unsigned>(m.stalled[0]), static_cast<unsigned>(m.stalled[1]), \
        static_cast<unsigned>(m.noMotion == 65535 ? 9999 : m.noMotion), static_cast<unsigned>(m.pivotStall), \
        static_cast<unsigned>(m.pivotHold), static_cast<unsigned>(m.infeasible), decision.speed_mps * 1000.0, \
        static_cast<unsigned>(decision.supervisor), decision.feasibility_rotation ? 1 : 0, \
        decision.feasibility_cooldown, reason
    if (remote_connected && !server.printf(format, TREE2_DBX_ARGS)) {
        loseRemoteConnection(robot, server, "remote debug write failed; upload route again");
    }
    if (Serial) Serial.printf(format, TREE2_DBX_ARGS);
#undef TREE2_DBX_ARGS
}

void Controller_c::publishTelemetry(Robot_c &robot, RobotWifiAP_c &server, unsigned long timestamp_ms) {
  const bool sent = server.printf(
    "%lu,%.2f,%.2f,%.5f,%d,%d,%ld,%ld,%u,%u,%u,%u,%u,%u\n",
    timestamp_ms,
    odometry.pose.x,
    odometry.pose.y,
    odometry.pose.theta,
    robot.getLeftMotorPWM(),
    robot.getRightMotorPWM(),
    (long)robot.getLeftEncoderCount(),
    (long)robot.getRightEncoderCount(),
    robot.surface.reading[0],
    robot.surface.reading[1],
    robot.surface.reading[2],
    robot.surface.reading[3],
    robot.surface.reading[4],
    signal
  );
  if (remote_connected && !sent) {
    loseRemoteConnection(robot, server, "remote telemetry write failed; upload route again");
  }
  if ( Serial ) { // If serial is connected
    Serial.printf(
      "%lu,%.2f,%.2f,%.5f,%d,%d,%ld,%ld,%u,%u,%u,%u,%u,%u\n",
      timestamp_ms,
      odometry.pose.x,
      odometry.pose.y,
      odometry.pose.theta,
      robot.getLeftMotorPWM(),
      robot.getRightMotorPWM(),
      (long)robot.getLeftEncoderCount(),
      (long)robot.getRightEncoderCount(),
      robot.surface.reading[0],
      robot.surface.reading[1],
      robot.surface.reading[2],
      robot.surface.reading[3],
      robot.surface.reading[4],
      signal
    );
  }
}
