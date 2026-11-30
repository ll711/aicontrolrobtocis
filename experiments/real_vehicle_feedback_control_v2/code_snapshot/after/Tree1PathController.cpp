#include "Tree1PathController.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace tree1_embedded {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kDuplicateTolerance = 1e-12;
constexpr double kAngleTolerance = 1e-12;  // Radians, for perpendicular and antipodal ties.
constexpr unsigned kMaxFinishDecisions = 10;  // 0.5 s at the deployed control rate.
constexpr double kFinishSlack = 0.0005;        // About two encoder counts (supervised finish band entry).

double wrap(double angle, bool canonical) {
    angle = std::fmod(angle + kPi, 2 * kPi);
    if (angle < 0) angle += 2 * kPi;
    angle -= kPi;
    if (canonical && angle >= kPi - kAngleTolerance) return -kPi;
    return angle;
}

double distance(Point a, Point b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

bool finitePoint(Point point) {
    return std::isfinite(point.x) && std::isfinite(point.y);
}
}  // namespace

void Tree1PathController::reset() {
    progress_ = 0;
    finish_decisions_ = 0;
    previous_position_ = {};
    progress_credit_ = 0;
    have_previous_position_ = false;
    previous_yaw_ = 0;
    have_previous_time_ = false;
    rotating_ = false;
    rotate_decisions_ = 0;
    have_latch_ = false;
    final_decisions_ = 0;
    infeasible_report_ = 0;
    slow_decisions_ = 0;
    feas_rotation_ = false;
    feas_hold_ = 0;
    feas_cooldown_ = 0;
    error_ = ready() ? "" : "no path loaded";
}

void Tree1PathController::clear() {
    count_ = 0;
    progress_ = 0;
    previous_position_ = {};
    progress_credit_ = 0;
    have_previous_position_ = false;
    error_ = "no path loaded";
}

bool Tree1PathController::failLoad(const char* message) {
    clear();
    error_ = message;
    return false;
}

bool Tree1PathController::append(Point point) {
    if (count_ >= kMaxResampledPoints) {
        return failLoad("path exceeds Tree 1 sample capacity");
    }
    if (!finitePoint(point)) return failLoad("nonfinite resampled path");
    double arc = count_ == 0 ? 0 : arc_[count_ - 1] + distance(path_[count_ - 1], point);
    if (!std::isfinite(arc)) return failLoad("nonfinite path length");
    path_[count_] = point;
    arc_[count_] = arc;
    ++count_;
    return true;
}

bool Tree1PathController::loadPath(const Point* points, std::size_t count,
                                  const tree1::Config& config,
                                  ProgressMode progressMode) {
    clear();
    if (!points || count < 2) return failLoad("path needs two distinct points");
    if (!std::isfinite(config.sample_spacing) || !(config.sample_spacing > 0) ||
        !std::isfinite(config.lookahead_distance) || !(config.lookahead_distance > 0) ||
        !std::isfinite(config.goal_tolerance) || !(config.goal_tolerance > 0) ||
        config.search_window <= 0) {
        return failLoad("invalid Tree 1 geometry configuration");
    }
    if (progressMode != ProgressMode::Continuous && progressMode != ProgressMode::SourceCompatible)
        return failLoad("invalid Tree 1 progress mode");
    if (TREE1_KEEP_ROUTE_DIRECTION && progressMode == ProgressMode::Continuous &&
        !(config.rotate_threshold_deg > 0 && config.rotate_threshold_deg <= 90))
        return failLoad("invalid route direction threshold");
    for (std::size_t i = 0; i < count; ++i) {
        if (!finitePoint(points[i])) return failLoad("nonfinite path point");
    }
    config_ = config;
    progress_mode_ = progressMode;
    if (!append(points[0])) return false;

    // Stream the source runtime's duplicate removal and resampling into fixed
    // storage. Carry 'next' across vertices to preserve its geometry exactly.
    Point previous = points[0];
    double next = config_.sample_spacing;
    bool distinct = false;
    for (std::size_t i = 1; i < count; ++i) {
        const Point current = points[i];
        const double length = distance(previous, current);
        if (!std::isfinite(length)) return failLoad("nonfinite path segment");
        if (length <= kDuplicateTolerance) continue;
        distinct = true;
        double travelled = 0;
        while (travelled + next <= length) {
            travelled += next;
            const double fraction = travelled / length;
            if (!append({previous.x + fraction * (current.x - previous.x),
                         previous.y + fraction * (current.y - previous.y)})) {
                return false;
            }
            next = config_.sample_spacing;
        }
        next -= length - travelled;
        previous = current;
    }
    if (!distinct) return failLoad("path needs two distinct points");
    if (distance(path_[count_ - 1], previous) > kDuplicateTolerance && !append(previous)) {
        return false;
    }
    if (count_ < 2) return failLoad("path needs two distinct samples");
    reset();
    return true;
}

bool Tree1PathController::step(Pose pose, Output& output) {
    return stepImpl(pose, false, 0, output);
}

bool Tree1PathController::stepAt(Pose pose, unsigned long now_ms, Output& output) {
    return stepImpl(pose, true, now_ms, output);
}

bool Tree1PathController::stepImpl(Pose pose, bool have_time, unsigned long now_ms, Output& output) {
    output = Output{};
    if (!ready()) {
        error_ = "no path loaded";
        return false;
    }
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.yaw_ros)) {
        error_ = "nonfinite pose";
        return false;
    }

    const bool continuous = progress_mode_ == ProgressMode::Continuous;
    const double path_length = arc_[count_ - 1];
    const double sampling_margin = config_.sample_spacing < path_length / 2
        ? 2 * config_.sample_spacing : path_length;
    const double requested_credit = config_.lookahead_distance > sampling_margin
        ? config_.lookahead_distance : sampling_margin;
    const double credit_limit = requested_credit < path_length ? requested_credit : path_length;
    double allowance = credit_limit;
    if (continuous && have_previous_position_) {
        const double movement = distance(previous_position_, {pose.x, pose.y});
        // A factor of two accommodates cutting a corner and discrete sampling.
        // Unused credit is capped below, so stationary calls cannot progressively
        // walk the search window around a closed route to its endpoint.
        allowance = progress_credit_ + 2 * movement;
        if (!std::isfinite(allowance)) {
            error_ = "pose movement overflow";
            return false;
        }
    }

    std::size_t progress = progress_;
    const std::size_t available = count_ - progress_;
    const std::size_t window = static_cast<std::size_t>(config_.search_window);
    const std::size_t end = window >= available - 1 ? count_ : progress_ + window + 1;
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = progress_; i < end; ++i) {
        if (continuous && have_previous_position_ &&
            arc_[i] - arc_[progress_] > allowance + kDuplicateTolerance) break;
        const double dx = path_[i].x - pose.x;
        const double dy = path_[i].y - pose.y;
        const double squared_distance = dx * dx + dy * dy;
        if (!std::isfinite(squared_distance)) {
            error_ = "pose/path distance overflow";
            return false;
        }
        // A global first search can mistake the end of a closed route for its
        // start, or select a later branch at a crossing. Locate the first local
        // minimum instead. Straight paths still support starting mid-route.
        if (continuous && !have_previous_position_ && squared_distance > best) break;
        if (squared_distance < best) {
            best = squared_distance;
            progress = i;
        }
    }

    // Heading rate from successive odometry headings. A missing, irregular or
    // implausible interval marks the sample invalid; every consumer then falls
    // back to the behaviour without rate feedback for this decision.
    double rate_cw = 0;
    double speed = 0;
    bool rate_valid = false;
    if (continuous && have_previous_position_) {
        const double nominal = feedback_.nominal_dt_s;
        double dt = nominal;
        bool dt_ok = true;
        if (have_time) {
            dt_ok = have_previous_time_;
            dt = static_cast<double>(static_cast<unsigned long>(now_ms - previous_time_ms_)) / 1000.0;
        }
        dt_ok = dt_ok && std::isfinite(nominal) && nominal > 0 && dt >= 0.5 * nominal && dt <= 3.0 * nominal;
        if (dt_ok) {
            const double rate = -wrap(pose.yaw_ros - previous_yaw_, false) / dt;  // clockwise positive
            if (std::isfinite(rate) && std::abs(rate) <= feedback_.max_valid_rate_rad_s) {
                rate_cw = rate;
                speed = distance(previous_position_, {pose.x, pose.y}) / dt;
                rate_valid = std::isfinite(speed);
                if (!rate_valid) { rate_cw = 0; speed = 0; }
            }
        }
    }
    // Speed-adaptive preview: L = clamp(v * T, L0, Lmax). L0 is the trained lookahead.
    double preview = config_.lookahead_distance;
    if (continuous && feedback_.lookahead_time_s > 0 && rate_valid) {
        const double longest = feedback_.lookahead_max_m > preview ? feedback_.lookahead_max_m : preview;
        const double wanted = speed * feedback_.lookahead_time_s;
        preview = wanted < preview ? preview : (wanted > longest ? longest : wanted);
    }

    std::size_t target = count_ - 1;
    double travelled = 0;
    for (std::size_t i = progress + 1; i < count_; ++i) {
        travelled += distance(path_[i - 1], path_[i]);
        if (travelled + kDuplicateTolerance >= preview) {
            target = i;
            break;
        }
    }
    const bool keep_direction = TREE1_KEEP_ROUTE_DIRECTION && continuous;
    // With hysteresis the preview target never moves back along the route; the
    // fold-back extension below then starts from the committed target.
    const bool commit = continuous && feedback_.hysteresis;
    if (commit && have_latch_ && latched_target_ < count_ && latched_target_ > target) target = latched_target_;
    // A sharp bend can fold the normal arc-length preview back onto the
    // robot. A near-zero target vector resembles an endpoint to the tree.
    // Extend the preview locally, without advancing the route progress index.
    // At an acute bend the nearest-point progress can stay on the incoming leg while
    // the robot already stands on the outgoing one; with hysteresis the extension may
    // reach 4 L so that the target never closes onto the robot (STOP leaf <= 7 mm).
    const double lookahead = config_.lookahead_distance;
    const double extend = (commit ? 4 : 2) * lookahead;
    if (keep_direction && arc_[count_ - 1] - arc_[progress] > 2 * lookahead) {
        while (target + 1 < count_ && arc_[target + 1] - arc_[progress] <= extend &&
               distance({pose.x, pose.y}, path_[target]) < lookahead / 2)
            ++target;
    }
    const Point point = path_[target];
    const double vx = point.x - pose.x;
    const double vy = point.y - pose.y;
    const double d = std::hypot(vx, vy);
    const std::size_t tangent_index = progress < count_ - 2 ? progress : count_ - 2;
    double tx = path_[tangent_index + 1].x - path_[tangent_index].x;
    double ty = path_[tangent_index + 1].y - path_[tangent_index].y;
    const double length = std::hypot(tx, ty);
    if (length <= kDuplicateTolerance) {
        tx = 1;
        ty = 0;
    } else {
        tx /= length;
        ty /= length;
    }
    const double heading = -pose.yaw_ros;
    const double tangent = -std::atan2(ty, tx);
    const double angular_tie = keep_direction ? kAngleTolerance : 0;
    const double tangent_error = wrap(tangent - heading, keep_direction);
    const bool geometric_reverse = std::abs(tangent_error) > kPi / 2 + angular_tie;
    const double travel = d > kDuplicateTolerance ? -std::atan2(vy, vx) : tangent;
    const double heading_error = wrap(travel + (geometric_reverse ? kPi : 0) - heading, keep_direction);
    const double goal = distance({pose.x, pose.y}, path_[count_ - 1]);
    const double remaining = arc_[count_ - 1] - arc_[progress];
    Geometry geometry{};
    geometry.features = {{vx, vy, d, tx, ty, heading_error, tangent_error, goal,
                          remaining, std::abs(heading_error), std::abs(tangent_error)}};
    for (double feature : geometry.features) {
        if (!std::isfinite(feature)) {
            error_ = "nonfinite Tree 1 geometry";
            return false;
        }
    }
    geometry.target = point;
    geometry.progress_index = progress;
    geometry.target_index = target;
    geometry.heading_cw = heading;
    geometry.travel_heading_cw = travel;
    geometry.reverse = geometric_reverse;

    auto mode = tree1_model::predict(geometry.features);
    const bool terminal = goal <= config_.goal_tolerance && remaining <= config_.goal_tolerance;
    if (terminal) mode = tree1_model::Action::STOP;
    const bool proposed_reverse = mode == tree1_model::Action::REVERSE ||
        (mode == tree1_model::Action::ROTATE && geometric_reverse);
    const double rotate_threshold = config_.rotate_threshold_deg * kPi / 180.0;
    // XY waypoints carry no gear. A route starting clearly behind the robot
    // is a reverse run. A sideways start turns towards the forward path.
    if (keep_direction && !have_previous_position_)
        route_reverse_ = std::abs(tangent_error) > kPi - rotate_threshold + angular_tie;
    const bool reverse = keep_direction ? route_reverse_ : proposed_reverse;
    double target_heading = wrap(travel + (reverse ? kPi : 0), keep_direction);
    double delta = wrap(target_heading - heading, keep_direction);
    // The learned STOP boundary can lie just outside geometric tolerance.
    // Only an approach already moving towards the target can enter this band.
    // Allow a bounded wait for a quantized encoder or motor dead zone.
    const double finish_band = config_.goal_tolerance +
        std::min(config_.sample_spacing, config_.goal_tolerance);
    if (keep_direction && mode == tree1_model::Action::STOP && !terminal &&
        have_previous_position_ && target == count_ - 1 && finish_decisions_ < kMaxFinishDecisions &&
        goal <= finish_band && remaining <= finish_band && std::abs(delta) <= rotate_threshold) {
        const double previous_goal = distance(previous_position_, path_[count_ - 1]);
        // With hysteresis a slow final approach may ENTER the band from a decision in
        // which the robot only pivoted: not moving away by more than kFinishSlack suffices.
        // Once inside the band, motion away still keeps the learned STOP.
        if (goal < previous_goal - kDuplicateTolerance ||
            (finish_decisions_ > 0 && goal <= previous_goal) ||
            (continuous && feedback_.hysteresis && finish_decisions_ == 0 &&
             goal <= previous_goal + kFinishSlack)) {
            ++finish_decisions_;
            mode = reverse ? tree1_model::Action::REVERSE : tree1_model::Action::FORWARD;
        }
    }
    if (mode == tree1_model::Action::STOP) {
        delta = 0;
        target_heading = heading;
    } else if (reverse != proposed_reverse) {
        if (std::abs(delta) > rotate_threshold) mode = tree1_model::Action::ROTATE;
        else mode = reverse ? tree1_model::Action::REVERSE : tree1_model::Action::FORWARD;
    }

    // ---- Heading-feedback supervisor (Tree 1 output constraint) ----
    // e = delta (clockwise). With a valid heading rate w, the error expected
    // once the current command has taken effect is e - w * tau.
    double predicted = delta;
    if (feedback_.predict_s > 0 && rate_valid && mode != tree1_model::Action::STOP)
        predicted = wrap(delta - rate_cw * feedback_.predict_s, false);
    Supervisor supervisor = Supervisor::None;
    const double gate = feedback_.gate_deg * kPi / 180.0;
    const double exit_band = feedback_.exit_deg * kPi / 180.0;
    const bool near_goal = target == count_ - 1 && goal < feedback_.near_goal_m;
    bool supervise = continuous && mode != tree1_model::Action::STOP && !terminal && !near_goal;
    bool final_timeout = false;
    if (continuous && feedback_.final_max_decisions > 0 && near_goal && mode != tree1_model::Action::STOP &&
        !terminal && ++final_decisions_ > feedback_.final_max_decisions) {
        // Final-approach watchdog: an approach that cannot settle (an orbit around the
        // goal) ends in a safe, non-terminal STOP instead of running until a timeout.
        mode = tree1_model::Action::STOP;
        delta = 0;
        target_heading = heading;
        supervise = false;
        final_timeout = true;
    }
    // Tree 2 feasibility feedback: slow-decision counter and cooldown.
    const bool feas_on = continuous && feedback_.feas_decisions > 0 && feedback_.hysteresis;
    if (feas_on) {
        if (rate_valid && speed < feedback_.feas_speed_mps) { if (slow_decisions_ < 65535) ++slow_decisions_; }
        else slow_decisions_ = 0;
        if (feas_cooldown_ > 0) --feas_cooldown_;
    }
    if (!supervise) {
        rotating_ = false;
        rotate_decisions_ = 0;
        feas_rotation_ = false;
        feas_hold_ = 0;
    } else {
        const bool travel_mode = mode == tree1_model::Action::FORWARD || mode == tree1_model::Action::REVERSE;
        bool rotate = mode == tree1_model::Action::ROTATE;
        if (gate > 0 && travel_mode && std::abs(delta) > gate) {
            rotate = true;
            supervisor = Supervisor::Gate;
        } else if (feas_on && travel_mode && !rotating_ && feas_cooldown_ == 0 &&
                   infeasible_report_ >= feedback_.feas_decisions &&
                   slow_decisions_ >= feedback_.feas_slow_decisions && std::abs(delta) > exit_band) {
            // Tree 2 cannot execute the requested curvature and the robot is not moving.
            rotate = true;
            supervisor = Supervisor::Feasibility;
            feas_rotation_ = true;
            feas_hold_ = feedback_.feas_min_hold;
        }
        if (feedback_.hysteresis) {
            if (rotate) rotating_ = true;
            if (rotating_) {
                const bool holding = feas_rotation_ && feas_hold_ > 0;
                if (holding) --feas_hold_;
                const bool rate_ok = !rate_valid || feedback_.exit_rate_deg_s <= 0 ||
                    std::abs(rate_cw) <= feedback_.exit_rate_deg_s * kPi / 180.0;
                // Nearly stopped inside the residual band: the remaining error is left to the
                // FORWARD steering; another floor pulse would only chatter (coast / pulse / coast).
                const bool residual = feedback_.settle_residual_deg > 0 && feedback_.exit_rate_deg_s > 0 &&
                    rate_valid && std::abs(rate_cw) <= feedback_.exit_rate_deg_s * kPi / 180.0 &&
                    std::abs(delta) <= feedback_.settle_residual_deg * kPi / 180.0;
                if (mode != tree1_model::Action::ROTATE &&
                    (std::abs(predicted) <= exit_band || (residual && !holding)) && rate_ok) {
                    rotating_ = false;
                    rotate_decisions_ = 0;
                    rotate = false;
                    supervisor = Supervisor::Settled;
                    if (feas_rotation_) { feas_rotation_ = false; feas_hold_ = 0; feas_cooldown_ = feedback_.feas_cooldown; }
                } else if (feedback_.max_rotate_decisions > 0 &&
                           ++rotate_decisions_ > feedback_.max_rotate_decisions) {
                    // Safety release: hand control back to the tree's own choice.
                    rotating_ = false;
                    rotate_decisions_ = 0;
                    rotate = mode == tree1_model::Action::ROTATE;
                    supervisor = Supervisor::Released;
                    if (feas_rotation_) { feas_rotation_ = false; feas_hold_ = 0; feas_cooldown_ = feedback_.feas_cooldown; }
                } else {
                    rotate = true;
                    if (supervisor == Supervisor::None) supervisor = Supervisor::Hold;
                }
            }
        }
        if (rotate && (feedback_.hysteresis || gate > 0 || feedback_.predict_s > 0)) {
            mode = tree1_model::Action::ROTATE;
            // Coast (zero rotation request) once the predicted error is inside the
            // exit band or the measured rate would carry the heading past the target.
            if (std::abs(predicted) <= exit_band || (predicted > 0) != (delta > 0)) {
                delta = 0;
                supervisor = Supervisor::Coast;
            } else {
                delta = predicted;
            }
        } else if (rotate) {
            mode = tree1_model::Action::ROTATE;
        }
    }
    if (final_timeout) supervisor = Supervisor::FinalTimeout;
    if (mode == tree1_model::Action::STOP) delta = 0;
    // Corner speed demand: scale the travel request by the path turn within the preview.
    double speed_scale = 1.0;
    if (continuous && feedback_.corner_preview_m > 0 && feedback_.corner_min_scale < 1 &&
        (mode == tree1_model::Action::FORWARD || mode == tree1_model::Action::REVERSE)) {
        std::size_t j = tangent_index;
        while (j + 2 < count_ && arc_[j] - arc_[progress] < feedback_.corner_preview_m) ++j;
        const double ax = path_[j + 1].x - path_[j].x;
        const double ay = path_[j + 1].y - path_[j].y;
        if (std::hypot(ax, ay) > kDuplicateTolerance) {
            // Heading change still required at the preview point: the smaller of the path
            // bend and the bend relative to the robot's own travel direction, so a robot
            // that already turned in place at the corner is not held at corner speed.
            const double bend = std::abs(wrap(std::atan2(ay, ax) - std::atan2(ty, tx), false));
            const double own = std::abs(wrap(std::atan2(ay, ax) - (pose.yaw_ros + (reverse ? kPi : 0)), false));
            const double turn = own < bend ? own : bend;
            const double floor = feedback_.corner_min_scale > 0 ? feedback_.corner_min_scale : 0;
            const double fraction = turn >= kPi / 2 ? 1.0 : turn / (kPi / 2);
            speed_scale = 1.0 - (1.0 - floor) * fraction;
        }
    }
    // Endpoint approach demand: slow the final approach so that one decision period
    // plus actuation latency cannot carry the robot through the goal disc. FORWARD only:
    // reverse travel already runs at the fixed, low reverse PWM (TREE2_REVERSE_PWM 35).
    if (continuous && feedback_.end_zone_m > 0 && feedback_.end_min_scale < 1 &&
        mode == tree1_model::Action::FORWARD && remaining < feedback_.end_zone_m) {
        const double floor = feedback_.end_min_scale > 0 ? feedback_.end_min_scale : 0;
        double end_scale = goal / feedback_.end_zone_m;
        end_scale = end_scale < floor ? floor : (end_scale > 1 ? 1 : end_scale);
        if (end_scale < speed_scale) speed_scale = end_scale;
    }
    if (commit && mode != tree1_model::Action::STOP) {
        latched_target_ = target;
        have_latch_ = true;
    } else if (mode == tree1_model::Action::STOP) {
        have_latch_ = false;
    }
    output.speed_scale = speed_scale;
    output.heading_rate_cw = rate_cw;
    output.heading_rate_valid = rate_valid;
    output.predicted_delta = predicted;
    output.lookahead_m = preview;
    output.supervisor = supervisor;
    output.speed_mps = speed;
    output.feasibility_rotation = feas_rotation_;
    output.feasibility_cooldown = feas_cooldown_;
    output.mode = mode;
    output.signal = tree1_model::signal(mode);
    output.delta_theta = delta;
    output.target_heading_cw = target_heading;
    output.geometry = geometry;
    output.terminal = terminal;
    if (continuous) {
        if (!have_previous_position_) {
            progress_credit_ = credit_limit;
        } else {
            const double unused = allowance - (arc_[progress] - arc_[progress_]);
            // With hysteresis, unused credit (earned only by movement) may build up to 4x
            // the normal cap, so progress can follow a robot that turned in place at an
            // acute bend and left on the outgoing leg while the incoming leg stayed nearest.
            double cap = credit_limit;
            if (feedback_.hysteresis) cap = 4 * credit_limit < path_length ? 4 * credit_limit : path_length;
            progress_credit_ = unused < 0 ? 0 : (unused > cap ? cap : unused);
        }
        previous_position_ = {pose.x, pose.y};
        have_previous_position_ = true;
        previous_yaw_ = pose.yaw_ros;
        previous_time_ms_ = now_ms;
        have_previous_time_ = have_time;
    }
    progress_ = progress;
    error_ = "";
    return true;
}

}  // namespace tree1_embedded
