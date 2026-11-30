#include "Tree2MotorController.h"
#if TREE2_USE_LEGACY
#include "Tree2Model.h"
#else
#include "Tree2ControlPolicy.h"
#endif

#include <cmath>

namespace tree2_motor {
namespace {
double clamp(double value, double low, double high) {
    return value < low ? low : (value > high ? high : value);
}
std::int16_t pwm(double value) {
    return static_cast<std::int16_t>(std::lround(clamp(value, -PWM_LIMIT, PWM_LIMIT)));
}
}  // namespace

const char* branchName(Branch b) {
    switch (b) {
        case Branch::Stop: return "STOP";
        case Branch::Rotate: return "ROTATE";
        case Branch::ForwardMeasured: return "FORWARD_MEASURED_CART";
        case Branch::ForwardLegacy: return "FORWARD_LEGACY";
        case Branch::Reverse: return "REVERSE_TEACHER";
        default: return "INVALID";
    }
}

bool predict(const tree1_embedded::Output& decision,
             std::int16_t previousLeft, std::int16_t previousRight,
             Command& command) {
    return predict(decision, previousLeft, previousRight, nullptr, nullptr, command, nullptr);
}

bool predict(const tree1_embedded::Output& decision,
             std::int16_t previousLeft, std::int16_t previousRight,
             const tree2_feasibility::Feedback* feedback,
             tree2_feasibility::MotionState* state,
             Command& command, Diagnostics* diagnostics) {
    Diagnostics local;
    Diagnostics& diag = diagnostics ? *diagnostics : local;
    diag = Diagnostics{};
    command = {};
    using Action = tree1_model::Action;
    diag.targetHeadingCwRad = decision.target_heading_cw;
    if (decision.mode == Action::STOP) {
        // STOP keeps the highest priority: zero command, stall state cleared.
        if (state) state->reset();
        diag.branch = Branch::Stop;
        return true;
    }
    if (!std::isfinite(decision.delta_theta)) return false;

    // Use the same shortest clockwise angle for both the learned moving modes
    // and the explicit rotation controller. Python maps the -pi tie to +pi.
    constexpr double pi = 3.14159265358979323846;
    double angle = std::fmod(decision.delta_theta, 2.0 * pi);
    if (angle <= -pi) angle += 2.0 * pi;
    if (angle > pi) angle -= 2.0 * pi;
    diag.headingErrorRad = angle;

    if (decision.mode == Action::ROTATE) {
        // Positive clockwise error requires left wheel faster than right.
        const double turn = clamp(45.0 * angle,
                                  -ROTATE_PWM_LIMIT, ROTATE_PWM_LIMIT);
        command = {pwm(turn), pwm(-turn)};
        diag.branch = Branch::Rotate;
        diag.preLeft = command.left;
        diag.preRight = command.right;
#if TREE2_MOTOR_FEASIBILITY && TREE2_FEASIBILITY_SPIN
        // In-place rotation: each wheel at least its dead-zone minimum for its
        // own direction (reverse limits unverified), with stall recovery.
        diag.feasibility = tree2_feasibility::allocateRotation(
            command.left, command.right, previousLeft, previousRight, feedback, state, PWM_LIMIT);
        command = {diag.feasibility.left, diag.feasibility.right};
        if (diag.feasibility.abort) { command = {}; diag.stallAbort = true; return false; }
#else
        if (state) state->reset();
#endif
        diag.finalLeft = command.left;
        diag.finalRight = command.right;
        return true;
    }
    if (decision.mode != Action::FORWARD && decision.mode != Action::REVERSE)
        return false;
    if (previousLeft < -PWM_LIMIT || previousLeft > PWM_LIMIT ||
        previousRight < -PWM_LIMIT || previousRight > PWM_LIMIT) return false;

    const double goal = decision.geometry.features[7];
    const double remaining = decision.geometry.features[8];
    if (!std::isfinite(goal) || !std::isfinite(remaining) || goal < 0 || remaining < 0)
        return false;
    // Tree 1 speed demand. Exactly 1 leaves every product below unchanged.
    if (!std::isfinite(decision.speed_scale)) return false;
    diag.demandScale = clamp(decision.speed_scale, 0.0, 1.0);

    const std::int8_t direction = decision.mode == Action::FORWARD ? 1 : -1;
#if TREE2_USE_LEGACY
    const float difference = Tree2Model::predict(static_cast<float>(angle), direction, previousLeft, previousRight);
    diag.branch = direction > 0 ? Branch::ForwardLegacy : Branch::Reverse;
#else
    const float difference = tree2_measured::predict(static_cast<float>(angle), direction, previousLeft, previousRight);
    diag.branch = direction > 0 ? Branch::ForwardMeasured : Branch::Reverse;
    if (direction > 0) {
        const float a = static_cast<float>(angle);
        diag.leafId = static_cast<int>(tree2_measured::leafIndex(a));
        diag.leafValue = tree2_measured::LEAVES[diag.leafId].difference;
        diag.interpolated = tree2_measured::interpolate(a);
        diag.envelope = tree2_measured::GAIN * (std::abs(a) - tree2_measured::DEADBAND_RAD);
    }
#endif
    if (!std::isfinite(difference)) return false;
    diag.difference = difference;

    const double distanceToGo = goal > remaining ? goal : remaining;
    diag.cosScale = clamp(std::cos(angle), 0.0, 1.0);
    diag.distanceScale = clamp(distanceToGo / tree1::Config{}.lookahead_distance, 0.0, 1.0);
    double base = (direction > 0 ? FORWARD_PWM : -REVERSE_PWM) * diag.cosScale * diag.distanceScale;
    if (diag.demandScale != 1.0) base *= diag.demandScale;
#if !TREE2_USE_LEGACY
    if (direction > 0) {
        diag.speedScale = tree2_measured::forwardSpeedScale(static_cast<float>(angle), difference);
        base *= diag.speedScale;
    }
#endif
    diag.base = base;
    // Reserve equal headroom around the requested base. Clipping each wheel
    // independently would change the average forward/reverse speed when a
    // requested difference exceeds the available motor range.
    const double differentialLimit = 2.0 * (PWM_LIMIT - std::abs(base));
    const double differential = clamp(difference, -differentialLimit, differentialLimit);
    command = {pwm(base - differential / 2.0), pwm(base + differential / 2.0)};
    diag.preLeft = command.left;
    diag.preRight = command.right;
#if TREE2_MOTOR_FEASIBILITY
    constexpr bool allowSpin = TREE2_FEASIBILITY_SPIN != 0;
    if (direction > 0) {
        diag.feasibility = tree2_feasibility::allocateForward(
            base, differential, previousLeft, previousRight,
            FORWARD_PWM * diag.distanceScale * diag.demandScale, feedback, state, PWM_LIMIT, allowSpin);
        command = {diag.feasibility.left, diag.feasibility.right};
        if (diag.feasibility.abort) { command = {}; diag.stallAbort = true; return false; }
    } else {
#if TREE2_FEASIBILITY_REVERSE
        // Mirrored rules: reverse creep near the goal, lift, pivot, spin, stall recovery.
        diag.feasibility = tree2_feasibility::allocateReverse(
            base, differential, previousLeft, previousRight,
            REVERSE_PWM * diag.distanceScale * diag.demandScale, feedback, state, PWM_LIMIT, allowSpin);
        command = {diag.feasibility.left, diag.feasibility.right};
        if (diag.feasibility.abort) { command = {}; diag.stallAbort = true; return false; }
#else
        if (state) state->reset();  // REVERSE unconstrained in this build
#endif
    }
#else
    (void)feedback; (void)state;
#endif
    diag.finalLeft = command.left;
    diag.finalRight = command.right;
    return true;
}
}  // namespace tree2_motor
