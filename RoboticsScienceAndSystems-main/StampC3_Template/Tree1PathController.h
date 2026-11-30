#pragma once

#include "tree1_config.hpp"
#include "tree1_model.hpp"
#include <cstddef>
#include <cstdint>

// The trained spacing is 1 mm. This capacity permits about 4.095 m of sampled
// path and uses 96 KiB for points and cumulative distances. Store this controller
// in static/global storage, not on an Arduino task's stack.
#ifndef TREE1_MAX_RESAMPLED_POINTS
#define TREE1_MAX_RESAMPLED_POINTS 4096
#endif

// Set to 0 to retain the historical per-step choice on continuous routes.
#ifndef TREE1_KEEP_ROUTE_DIRECTION
#if (defined(TREE2_USE_LEGACY) && TREE2_USE_LEGACY) || \
    (defined(TREE2_MOTOR_FEASIBILITY) && !TREE2_MOTOR_FEASIBILITY)
#define TREE1_KEEP_ROUTE_DIRECTION 0
#else
#define TREE1_KEEP_ROUTE_DIRECTION 1
#endif
#endif

// Heading-feedback supervisor around the frozen Tree 1 (encoder-odometry heading;
// no new sensor). Set to 0 to restore the direction-lock release exactly.
#ifndef TREE1_HEADING_FEEDBACK
#define TREE1_HEADING_FEEDBACK TREE1_KEEP_ROUTE_DIRECTION
#endif
#if TREE1_HEADING_FEEDBACK && !TREE1_KEEP_ROUTE_DIRECTION
#error "TREE1_HEADING_FEEDBACK requires TREE1_KEEP_ROUTE_DIRECTION (it relies on the locked travel direction and fold-back preview)"
#endif
// Deployed supervisor parameters, tuned on held-out tuning routes only
// (experiments/tree1_odometry_heading_feedback/sim/tuning/best.json). The predict
// horizon lies in the 0.05-0.11 s range of the measured command->yaw-rate latency.
#ifndef TREE1_FB_GATE_DEG
#define TREE1_FB_GATE_DEG 40.0
#endif
#ifndef TREE1_FB_EXIT_DEG
#define TREE1_FB_EXIT_DEG 8.0
#endif
#ifndef TREE1_FB_EXIT_RATE_DEG_S
#define TREE1_FB_EXIT_RATE_DEG_S 30.0
#endif
#ifndef TREE1_FB_PREDICT_S
#define TREE1_FB_PREDICT_S 0.11
#endif
#ifndef TREE1_FB_MAX_ROTATE_DECISIONS
#define TREE1_FB_MAX_ROTATE_DECISIONS 100
#endif
#ifndef TREE1_FB_CORNER_PREVIEW_M
#define TREE1_FB_CORNER_PREVIEW_M 0.03
#endif
#ifndef TREE1_FB_CORNER_MIN_SCALE
#define TREE1_FB_CORNER_MIN_SCALE 0.6
#endif
#ifndef TREE1_FB_LOOKAHEAD_TIME_S
#define TREE1_FB_LOOKAHEAD_TIME_S 0.2
#endif
#ifndef TREE1_FB_LOOKAHEAD_MAX_M
#define TREE1_FB_LOOKAHEAD_MAX_M 0.04
#endif
// Endpoint approach speed demand (Digital Twin round): scale = clamp(goal / zone, min, 1)
// in the last zone of the route, so one decision period plus ~50 ms actuation latency
// cannot carry the robot through the 5 mm goal disc at 80/60 PWM.
#ifndef TREE1_FB_END_ZONE_M
#define TREE1_FB_END_ZONE_M 0.08
#endif
#ifndef TREE1_FB_END_MIN_SCALE
#define TREE1_FB_END_MIN_SCALE 0.35
#endif
// Final-approach watchdog: safe (non-terminal) STOP after this many decisions inside
// near_goal_m without finishing (an orbit around the goal); 0 disables. 200 = 10 s.
// Rotation-end settle band (dead-zone round): a held rotation that has almost stopped
// (|heading rate| <= exit rate) with |error| <= this band hands over to FORWARD instead
// of alternating coast (0 PWM) and dead-zone floor pulses. 0 disables.
#ifndef TREE1_FB_SETTLE_RESIDUAL_DEG
#define TREE1_FB_SETTLE_RESIDUAL_DEG 15.0
#endif
#ifndef TREE1_FB_FINAL_MAX_DECISIONS
#define TREE1_FB_FINAL_MAX_DECISIONS 200
#endif
// Tree 2 -> Tree 1 feasibility feedback (real-vehicle feedback round, 2026-11-30 logs).
// On the ground a FORWARD corner with |heading error| 9-27 deg (below the 40 deg gate)
// was answered by Tree 2 with a one-wheel pivot that never moved; Tree 1 kept FORWARD
// until the motor-stall safe stop. With this feedback, Tree 1 switches FORWARD/REVERSE
// to a supervised in-place rotation when ALL hold:
//   * Tree 2 reported >= FEAS_DECISIONS consecutive curvature-infeasible decisions,
//   * the encoder-odometry speed stayed < FEAS_SPEED_MPS for >= FEAS_SLOW_DECISIONS,
//   * |heading error| > exit band, outside the final approach, no cooldown pending.
// The rotation is held at least FEAS_MIN_HOLD decisions (no residual settle in that
// time) and is followed by FEAS_COOLDOWN decisions in which it cannot re-trigger.
// The 40 deg gate itself is unchanged. FEAS_DECISIONS 0 disables the feedback.
#ifndef TREE1_FB_FEAS_DECISIONS
#define TREE1_FB_FEAS_DECISIONS 6
#endif
#ifndef TREE1_FB_FEAS_SPEED_MPS
#define TREE1_FB_FEAS_SPEED_MPS 0.010
#endif
#ifndef TREE1_FB_FEAS_SLOW_DECISIONS
#define TREE1_FB_FEAS_SLOW_DECISIONS 4
#endif
#ifndef TREE1_FB_FEAS_MIN_HOLD
#define TREE1_FB_FEAS_MIN_HOLD 4
#endif
#ifndef TREE1_FB_FEAS_COOLDOWN
#define TREE1_FB_FEAS_COOLDOWN 20
#endif

namespace tree1_embedded {

// Every part is disabled by its neutral value, so HeadingFeedbackConfig::off()
// reproduces the release without the supervisor bit for bit.
struct HeadingFeedbackConfig {
    double gate_deg = 0;               // FORWARD/REVERSE with |heading error| above: rotate in place.
    double exit_deg = 0;               // A held rotation settles when |predicted error| <= exit_deg
    double exit_rate_deg_s = 0;        // and |heading rate| <= this (0: rate not required).
    bool hysteresis = false;           // Hold ROTATE until settled.
    double predict_s = 0;              // Heading-rate lead time tau; 0 disables prediction.
    unsigned max_rotate_decisions = 0; // Safety release for a held rotation (0: unlimited).
    double corner_preview_m = 0;       // Corner speed demand preview; 0 disables.
    double corner_min_scale = 1;       // Speed demand when the path turns >= 90 deg within the preview.
    double lookahead_time_s = 0;       // Dynamic lookahead L = clamp(v*T, L0, max); 0 disables.
    double lookahead_max_m = 0;
    double nominal_dt_s = 0.05;        // Decision period assumed when no timestamp is supplied.
    double max_valid_rate_rad_s = 10;  // Heading-rate samples above this are rejected as invalid.
    // Inactive when the target is the endpoint and goal < this: the trained tree and the
    // finish band handle the final approach. Covers the 40 mm maximum preview + 10 mm.
    double near_goal_m = 0.05;
    double end_zone_m = 0;             // Endpoint approach demand zone; 0 disables.
    double end_min_scale = 1;          // Lowest endpoint approach demand.
    unsigned final_max_decisions = 0;  // Final-approach watchdog (0: off).
    double settle_residual_deg = 0;    // Rotation-end settle band when nearly stopped (0: off).
    unsigned feas_decisions = 0;       // Tree 2 infeasible decisions that arm the switch (0: off).
    double feas_speed_mps = 0;         // "Not moving" speed bound from encoder odometry.
    unsigned feas_slow_decisions = 0;  // Consecutive slow decisions required.
    unsigned feas_min_hold = 0;        // Minimum supervised rotation length.
    unsigned feas_cooldown = 0;        // Decisions without re-trigger after the rotation.
    static HeadingFeedbackConfig off() { return HeadingFeedbackConfig{}; }
    static HeadingFeedbackConfig deployed() {
        HeadingFeedbackConfig c;
        if (!TREE1_HEADING_FEEDBACK) return c;
        c.gate_deg = TREE1_FB_GATE_DEG; c.exit_deg = TREE1_FB_EXIT_DEG;
        c.exit_rate_deg_s = TREE1_FB_EXIT_RATE_DEG_S; c.hysteresis = true;
        c.predict_s = TREE1_FB_PREDICT_S; c.max_rotate_decisions = TREE1_FB_MAX_ROTATE_DECISIONS;
        c.corner_preview_m = TREE1_FB_CORNER_PREVIEW_M; c.corner_min_scale = TREE1_FB_CORNER_MIN_SCALE;
        c.lookahead_time_s = TREE1_FB_LOOKAHEAD_TIME_S; c.lookahead_max_m = TREE1_FB_LOOKAHEAD_MAX_M;
        c.end_zone_m = TREE1_FB_END_ZONE_M; c.end_min_scale = TREE1_FB_END_MIN_SCALE;
        c.final_max_decisions = TREE1_FB_FINAL_MAX_DECISIONS;
        c.settle_residual_deg = TREE1_FB_SETTLE_RESIDUAL_DEG;
        c.feas_decisions = TREE1_FB_FEAS_DECISIONS; c.feas_speed_mps = TREE1_FB_FEAS_SPEED_MPS;
        c.feas_slow_decisions = TREE1_FB_FEAS_SLOW_DECISIONS; c.feas_min_hold = TREE1_FB_FEAS_MIN_HOLD;
        c.feas_cooldown = TREE1_FB_FEAS_COOLDOWN;
        return c;
    }
};

// Supervisor action recorded in Output::supervisor (telemetry/debug only).
enum class Supervisor : std::uint8_t { None = 0, Gate = 1, Hold = 2, Settled = 3, Released = 4, Coast = 5, FinalTimeout = 6,
                                       Feasibility = 7 };

struct Point {
    double x = 0;
    double y = 0;
};

struct Pose {
    double x = 0;
    double y = 0;
    double yaw_ros = 0;  // Metres and radians; counterclockwise positive yaw.
};

struct Geometry {
    tree1_model::Features features{};
    Point target{};
    std::size_t progress_index = 0;
    std::size_t target_index = 0;
    double heading_cw = 0;
    double travel_heading_cw = 0;
    bool reverse = false;
};

struct Output {
    tree1_model::Action mode = tree1_model::Action::STOP;
    int signal = 0;
    double delta_theta = 0;        // Clockwise positive radians, for Tree 2.
    double target_heading_cw = 0;  // Clockwise positive radians.
    Geometry geometry{};
    // Exact geometric terminal condition. A STOP output always stops the
    // motors, including when a learned STOP occurs before this condition.
    bool terminal = false;
    // Heading-feedback supervisor outputs. speed_scale is a Tree 1 speed demand
    // (0, 1] that the Tree 2 adapter multiplies into its base PWM.
    double speed_scale = 1.0;
    double heading_rate_cw = 0;        // rad/s from successive odometry headings.
    bool heading_rate_valid = false;
    double predicted_delta = 0;        // delta - heading_rate * tau (clockwise radians).
    double lookahead_m = 0;
    Supervisor supervisor = Supervisor::None;
    double speed_mps = 0;              // encoder-odometry speed used by the feasibility feedback
    bool feasibility_rotation = false; // current rotation was started by Tree 2 feasibility feedback
    unsigned feasibility_cooldown = 0;
};

enum class ProgressMode {
    // Follow route order at crossings. The first observation uses the first
    // local nearest location; later progress is bounded by observed movement.
    Continuous,
    // Original forward-window nearest search, for source/export verification.
    SourceCompatible
};

// Bounded-memory adapter for first_tree/cpp/tree1_runtime.hpp. Frozen inference,
// resampling and features are unchanged; Continuous protects progress on closed
// and crossing routes. No heap allocation, exceptions or Arduino APIs are used.
class Tree1PathController {
public:
    static constexpr std::size_t kMaxResampledPoints = TREE1_MAX_RESAMPLED_POINTS;
    static_assert(kMaxResampledPoints >= 2, "Tree 1 needs at least two path samples");

    // Invalid input or capacity exhaustion unloads the previous path. Adjacent
    // duplicate vertices are removed before resampling, as in the source model.
    bool loadPath(const Point* points, std::size_t count,
                  const tree1::Config& config = {},
                  ProgressMode progressMode = ProgressMode::Continuous);
    void reset();  // Restart progress without unloading the route.
    void clear();  // Unload the route.

    // Failure returns false and writes a zero-initialized STOP output.
    // step() assumes the nominal decision period; stepAt() measures it from
    // a millisecond clock (unsigned wrap-around is handled).
    bool step(Pose pose, Output& output);
    bool stepAt(Pose pose, unsigned long now_ms, Output& output);
    void setHeadingFeedback(const HeadingFeedbackConfig& config) { feedback_ = config; }
    // Tree 2 feasibility report for the next decision: consecutive curvature-infeasible
    // travel decisions (tree2_feasibility::MotionState::infeasible).
    void setMotionReport(unsigned infeasible_decisions) { infeasible_report_ = infeasible_decisions; }
    const HeadingFeedbackConfig& headingFeedback() const { return feedback_; }
    bool ready() const { return count_ >= 2; }
    std::size_t sampleCount() const { return count_; }
    const char* lastError() const { return error_; }

private:
    Point path_[kMaxResampledPoints]{};
    double arc_[kMaxResampledPoints]{};
    std::size_t count_ = 0;
    std::size_t progress_ = 0;
    tree1::Config config_{};
    ProgressMode progress_mode_ = ProgressMode::Continuous;
    Point previous_position_{};
    double progress_credit_ = 0;
    bool have_previous_position_ = false;
    bool route_reverse_ = false;
    unsigned finish_decisions_ = 0;
    HeadingFeedbackConfig feedback_ = HeadingFeedbackConfig::deployed();
    double previous_yaw_ = 0;
    unsigned long previous_time_ms_ = 0;
    bool have_previous_time_ = false;
    bool rotating_ = false;
    unsigned rotate_decisions_ = 0;
    // Committed preview target (hysteresis): the target index never moves back along the
    // route, so a hairpin cannot alternate between points before and after the bend.
    std::size_t latched_target_ = 0;
    bool have_latch_ = false;
    unsigned final_decisions_ = 0;
    unsigned infeasible_report_ = 0;
    unsigned slow_decisions_ = 0;
    bool feas_rotation_ = false;
    unsigned feas_hold_ = 0;
    unsigned feas_cooldown_ = 0;
    const char* error_ = "no path loaded";

    bool stepImpl(Pose pose, bool have_time, unsigned long now_ms, Output& output);
    bool append(Point point);
    bool failLoad(const char* message);
};

}  // namespace tree1_embedded
