#pragma once
// Physical-feasibility layer for FORWARD Tree 2 commands (header only, no heap).
//
// Problem it fixes (see TREE2_PHYSICAL_FAILURE_ANALYSIS.md): after ROTATE hands
// a 62-76 deg heading error to FORWARD, base = FORWARD_PWM * cos * distance *
// forwardSpeedScale collapses to 3-8 PWM while the measured Tree 2 difference
// stays ~20 PWM. base +/- difference/2 then puts BOTH wheels inside the motor
// dead zone, e.g. (-4,16). The robot stops, its pose stops changing, Tree 1 and
// Tree 2 receive identical inputs and output the same dead command forever.
//
// Rule implemented here (forward only; reverse/ROTATE are unchanged because
// no reverse-wheel calibration exists):
//   1. Keep a request whose wheels are all at/above their effective minimum.
//   2. Otherwise compare the two physically executable forward options against
//      the curvature the policy asked for, c_req = |d| / (2 base) (commanded-PWM
//      proxy; c = 1 is a pivot, c > 1 needs the inner wheel to reverse):
//      a) LIFT: keep d, raise the base to the lowest value that moves both wheels,
//           base_min = max(min_L + d/2, min_R - d/2),   c_lift = |d| / (2 base_min)
//         allowed only if base_min <= max(FORWARD_PWM * distance scale, creep).
//      b) PIVOT: inner wheel = 0 exactly (a real stop, not a dead command),
//         outer = max(|d|, its minimum), c = 1, the tightest turn without reversing.
//      LIFT is used when c_req <= 1 and c_lift is closer to c_req than the pivot
//      in ratio terms (c_req^2 <= c_lift); otherwise PIVOT. Thus a turn the motors
//      cannot make is never "completed" by driving a wider, faster arc.
//   4. A wheel that the encoders show as stopped must clear its START threshold;
//      a moving wheel only its SUSTAIN threshold. If a wheel is commanded at its
//      minimum but the encoder still does not move for STALL_CYCLES decisions, its
//      minimum is raised by STALL_STEP per decision, bounded by STALL_BOOST_MAX,
//      and cleared as soon as it moves. This is the active recovery that was missing.
// The difference is preserved exactly (up to integer rounding / the minimums), so
// the turning direction is never inverted; STOP never reaches this code.
#include <cstdint>
#include <cmath>

namespace tree2_feasibility {

struct WheelLimit {
    std::int16_t start;    // minimum PWM to break away from rest
    std::int16_t sustain;  // minimum PWM to keep an already turning wheel turning
};

struct Limits {
    WheelLimit left;
    WheelLimit right;
    std::int16_t stallStep;     // PWM added per stalled decision after detection
    std::int16_t stallBoostMax; // bound on the added PWM
    std::uint8_t stallCycles;   // decisions without encoder motion before boosting
};

// FORWARD direction only. Provenance (controldata/, 720 ground turns, and
// simulation-results/tree2-stall-fix/audit/phase1_audit.json):
//  - sustain L22/R25: the inner wheel was held at exactly these commands in all
//    43,198 TURN rows and kept turning (only 2 rows report zero speed).
//  - start   L26/R27: 90th percentile of the PWM at first encoder motion in the
//    720 start-up ramps (median 24 / 26).
//  - The separately reported physical dead zone (left 20, right 23) lies below
//    both, so these values are not a margin-free guess.
// No value below 22/25 has ever been observed to move the robot on the ground.
inline constexpr Limits FORWARD_LIMITS{{26, 22}, {27, 25}, 2, 10, 3};

enum class Status : std::uint8_t {
    NotApplied = 0,  // STOP / ROTATE / REVERSE, or the layer is disabled
    Unchanged = 1,   // request already physically feasible
    Lifted = 2,      // base raised to base_min, difference kept
    Pivot = 3,       // required curvature infeasible within the speed cap
    Idle = 4         // the policy asked for (0,0): never create motion
};

inline const char* statusName(Status s) {
    switch (s) {
        case Status::Unchanged: return "UNCHANGED";
        case Status::Lifted: return "LIFT_DEADZONE";
        case Status::Pivot: return "PIVOT_INFEASIBLE_CURVATURE";
        case Status::Idle: return "IDLE_ZERO_REQUEST";
        default: return "NOT_APPLIED";
    }
}

// Encoder counts accumulated since the previous decision (forward positive).
struct Feedback {
    bool valid = false;
    std::int32_t left = 0;
    std::int32_t right = 0;
};

// Persistent per-run state owned by the caller; reset at every start/stop.
struct MotionState {
    std::uint8_t stalled[2] = {0, 0};
    std::int16_t boost[2] = {0, 0};
    void reset() { stalled[0] = stalled[1] = 0; boost[0] = boost[1] = 0; }
};

struct Result {
    std::int16_t left = 0, right = 0;
    Status status = Status::NotApplied;
    std::int16_t minLeft = 0, minRight = 0;
    std::int16_t boostLeft = 0, boostRight = 0;
    bool movingLeft = false, movingRight = false;
    double baseMin = 0, baseCap = 0;
    double curvatureRequested = 0, curvatureLift = 0;  // |d| / (2 base) proxies
};

inline std::int16_t roundPwm(double value, int limit) {
    if (value < -limit) value = -limit;
    if (value > limit) value = limit;
    return static_cast<std::int16_t>(std::lround(value));
}

// base, difference: the unconstrained Tree 2 request (difference already within
// the PWM headroom). previous*: last written commands. straightCap: FORWARD_PWM *
// distance scale. state may be null (stateless use, e.g. Java/C++ parity tests).
inline Result allocateForward(double base, double difference,
                              std::int16_t previousLeft, std::int16_t previousRight,
                              double straightCap, const Feedback* feedback,
                              MotionState* state, int pwmLimit,
                              const Limits& limits = FORWARD_LIMITS) {
    Result r;
    const WheelLimit wheel[2] = {limits.left, limits.right};
    const std::int16_t previous[2] = {previousLeft, previousRight};
    bool moving[2];
    std::int16_t minimum[2];
    for (int i = 0; i < 2; ++i) {
        const std::int16_t start = wheel[i].start > wheel[i].sustain ? wheel[i].start : wheel[i].sustain;
        if (feedback && feedback->valid) {
            const std::int32_t delta = i == 0 ? feedback->left : feedback->right;
            moving[i] = delta >= 1;  // forward motion only; backward coasting must restart
            if (state) {
                if (moving[i]) {
                    state->stalled[i] = 0;
                    state->boost[i] = 0;
                } else if (previous[i] >= wheel[i].sustain) {
                    // Commanded at/above a motion threshold, yet no encoder motion.
                    if (state->stalled[i] < 255) ++state->stalled[i];
                    if (state->stalled[i] >= limits.stallCycles) {
                        const int boosted = state->boost[i] + limits.stallStep;
                        state->boost[i] = static_cast<std::int16_t>(
                            boosted > limits.stallBoostMax ? limits.stallBoostMax : boosted);
                    }
                } else {
                    state->stalled[i] = 0;  // not commanded to move: nothing to diagnose
                }
            }
        } else {
            // No encoder information: the allocator only ever outputs 0 or a
            // value >= its minimum, so a previous command >= sustain implies the
            // wheel was being driven above a motion threshold.
            moving[i] = previous[i] >= wheel[i].sustain;
        }
        const std::int16_t boost = state ? state->boost[i] : 0;
        minimum[i] = static_cast<std::int16_t>((moving[i] ? wheel[i].sustain : start) + boost);
    }
    r.movingLeft = moving[0]; r.movingRight = moving[1];
    r.minLeft = minimum[0]; r.minRight = minimum[1];
    r.boostLeft = state ? state->boost[0] : 0; r.boostRight = state ? state->boost[1] : 0;

    const std::int16_t left0 = roundPwm(base - difference / 2.0, pwmLimit);
    const std::int16_t right0 = roundPwm(base + difference / 2.0, pwmLimit);
    r.left = left0; r.right = right0;
    if (left0 == 0 && right0 == 0) { r.status = Status::Idle; return r; }
    if (left0 >= minimum[0] && right0 >= minimum[1]) { r.status = Status::Unchanged; return r; }

    const double creep = minimum[0] > minimum[1] ? minimum[0] : minimum[1];
    r.baseMin = std::fmax(minimum[0] + difference / 2.0, minimum[1] - difference / 2.0);
    r.baseCap = std::fmax(straightCap, creep);
    const double magnitude = std::fabs(difference);
    r.curvatureRequested = base > 1e-9 ? magnitude / (2.0 * base) : (magnitude > 0 ? 1e9 : 0.0);
    r.curvatureLift = r.baseMin > 1e-9 ? magnitude / (2.0 * r.baseMin) : 0.0;
    const bool liftWithinCap = r.baseMin <= r.baseCap + 1e-9;
    const bool liftCloser = r.curvatureRequested <= 1.0 &&
        r.curvatureRequested * r.curvatureRequested <= r.curvatureLift + 1e-12;
    if (liftWithinCap && (liftCloser || magnitude < 0.5)) {
        std::int16_t left = roundPwm(r.baseMin - difference / 2.0, pwmLimit);
        std::int16_t right = roundPwm(r.baseMin + difference / 2.0, pwmLimit);
        if (left < minimum[0]) left = minimum[0];
        if (right < minimum[1]) right = minimum[1];
        r.left = left; r.right = right; r.status = Status::Lifted;
        return r;
    }
    // Curvature not reachable with both wheels forward inside the speed cap.
    if (difference > 0) {
        const std::int16_t outer = roundPwm(difference, pwmLimit);
        r.left = 0; r.right = outer > minimum[1] ? outer : minimum[1];
    } else {
        const std::int16_t outer = roundPwm(-difference, pwmLimit);
        r.right = 0; r.left = outer > minimum[0] ? outer : minimum[0];
    }
    r.status = Status::Pivot;
    return r;
}

}  // namespace tree2_feasibility
