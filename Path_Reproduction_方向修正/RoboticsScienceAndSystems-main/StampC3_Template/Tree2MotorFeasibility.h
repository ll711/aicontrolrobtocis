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
//
// Extensions (version 2):
//   SPIN    If the policy asks for counter-rotation (c_req > 1: the inner wheel
//           would have to turn backwards), turn in place: inner wheel backwards
//           and outer wheel forwards, each at max(|request|, its minimum for that
//           direction). The robot rotates about its centre instead of pivoting on
//           a wheel, so no lateral offset builds up at the corner. ROTATE commands
//           pass through the same floor, so both rotating wheels clear the dead zone.
//   REVERSE The REVERSE branch is allocated by mirroring: negate the command,
//           run the same rules with REVERSE_LIMITS as the "along" direction, and
//           negate back (creep, lift, pivot, spin and stall recovery included).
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

// REVERSE direction: UNVERIFIED. No reverse ground data exists; the forward
// values are mirrored as a placeholder. Replace with the bench ladder results
// (TREE2_PHYSICAL_FAILURE_ANALYSIS.md section 10, stage 1) before trusting them.
inline constexpr Limits REVERSE_LIMITS{{26, 22}, {27, 25}, 2, 10, 3};

enum class Status : std::uint8_t {
    NotApplied = 0,  // STOP, or the layer is disabled for this branch
    Unchanged = 1,   // request already physically feasible
    Lifted = 2,      // base raised to base_min, difference kept
    Pivot = 3,       // curvature unreachable with both wheels moving along: inner wheel stopped
    Idle = 4,        // the policy asked for (0,0): never create motion
    Spin = 5         // in-place rotation, both wheels opposite and above their minimum
};

inline const char* statusName(Status s) {
    switch (s) {
        case Status::Unchanged: return "UNCHANGED";
        case Status::Lifted: return "LIFT_DEADZONE";
        case Status::Pivot: return "PIVOT_INFEASIBLE_CURVATURE";
        case Status::Idle: return "IDLE_ZERO_REQUEST";
        case Status::Spin: return "SPIN_IN_PLACE";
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

// Minimum |PWM| for wheel i to turn in direction `sign` (+1 along, -1 against),
// judged from encoder motion in that direction (or, without encoders, from the
// previous command). Updates the stall counter / boost of that wheel once.
inline std::int16_t wheelMinimum(int i, int sign, std::int16_t previous, const Feedback* feedback,
                                 MotionState* state, const Limits& along, const Limits& against,
                                 bool& moving) {
    const Limits& lim = sign > 0 ? along : against;
    const WheelLimit wheel = i == 0 ? lim.left : lim.right;
    const std::int16_t start = wheel.start > wheel.sustain ? wheel.start : wheel.sustain;
    const int commanded = sign * previous;  // previous command in this direction
    if (feedback && feedback->valid) {
        const std::int32_t delta = sign * (i == 0 ? feedback->left : feedback->right);
        moving = delta >= 1;  // motion in this direction only; coasting the other way must restart
        if (state) {
            if (moving) {
                state->stalled[i] = 0;
                state->boost[i] = 0;
            } else if (commanded >= wheel.sustain) {
                // Commanded at/above a motion threshold, yet no encoder motion.
                if (state->stalled[i] < 255) ++state->stalled[i];
                if (state->stalled[i] >= lim.stallCycles) {
                    const int boosted = state->boost[i] + lim.stallStep;
                    state->boost[i] = static_cast<std::int16_t>(
                        boosted > lim.stallBoostMax ? lim.stallBoostMax : boosted);
                }
            } else {
                state->stalled[i] = 0;  // not commanded to move this way: nothing to diagnose
            }
        }
    } else {
        // Without encoders: the allocator only outputs 0 or a value >= its minimum,
        // so a previous command >= sustain implies the wheel was being driven.
        moving = commanded >= wheel.sustain;
    }
    return static_cast<std::int16_t>((moving ? wheel.sustain : start) + (state ? state->boost[i] : 0));
}

// Opposite-sign wheel commands (in-place rotation): each wheel keeps its sign and
// is raised to max(|request|, its minimum for that direction).
inline Result allocateRotation(std::int16_t left0, std::int16_t right0,
                               std::int16_t previousLeft, std::int16_t previousRight,
                               const Feedback* feedback, MotionState* state, int pwmLimit,
                               const Limits& along = FORWARD_LIMITS, const Limits& against = REVERSE_LIMITS) {
    Result r;
    r.left = left0; r.right = right0;
    if (left0 == 0 && right0 == 0) { r.status = Status::Idle; return r; }
    const int sl = left0 > 0 ? 1 : -1, sr = right0 > 0 ? 1 : -1;
    bool ml = false, mr = false;
    r.minLeft = wheelMinimum(0, sl, previousLeft, feedback, state, along, against, ml);
    r.minRight = wheelMinimum(1, sr, previousRight, feedback, state, along, against, mr);
    r.movingLeft = ml; r.movingRight = mr;
    r.boostLeft = state ? state->boost[0] : 0; r.boostRight = state ? state->boost[1] : 0;
    if (sl * left0 >= r.minLeft && sr * right0 >= r.minRight) { r.status = Status::Unchanged; return r; }
    const int al = sl * left0 > r.minLeft ? sl * left0 : r.minLeft;
    const int ar = sr * right0 > r.minRight ? sr * right0 : r.minRight;
    r.left = roundPwm(sl * al, pwmLimit); r.right = roundPwm(sr * ar, pwmLimit);
    r.status = Status::Spin;
    return r;
}

// Core rule in the frame where `base` >= 0 is the travel direction ("along").
// base, difference: the unconstrained Tree 2 request (difference already within
// the PWM headroom). previous*: last written commands. straightCap: the straight
// request magnitude for this distance (FORWARD_PWM * distance scale). state may
// be null (stateless use, e.g. Java/C++ parity tests). allowSpin=false keeps the
// version-1 behaviour (pivot instead of spin).
inline Result allocateAlong(double base, double difference,
                            std::int16_t previousLeft, std::int16_t previousRight,
                            double straightCap, const Feedback* feedback,
                            MotionState* state, int pwmLimit, bool allowSpin,
                            const Limits& along, const Limits& against) {
    const std::int16_t left0 = roundPwm(base - difference / 2.0, pwmLimit);
    const std::int16_t right0 = roundPwm(base + difference / 2.0, pwmLimit);
    const double magnitude = std::fabs(difference);
    const double requested = base > 1e-9 ? magnitude / (2.0 * base) : (magnitude > 0 ? 1e9 : 0.0);
    if (allowSpin && requested > 1.0 && !(left0 == 0 && right0 == 0)) {
        // Counter-rotation requested: rotate in place (inner backwards, outer along).
        const int turn = difference > 0 ? 1 : -1;  // +1: right wheel is the outer wheel
        const std::int16_t innerAbs = static_cast<std::int16_t>(std::abs(turn > 0 ? left0 : right0));
        const std::int16_t outerAbs = static_cast<std::int16_t>(std::abs(turn > 0 ? right0 : left0));
        const std::int16_t l = turn > 0 ? static_cast<std::int16_t>(-innerAbs) : outerAbs;
        const std::int16_t rr = turn > 0 ? outerAbs : static_cast<std::int16_t>(-innerAbs);
        Result r = allocateRotation(l == 0 ? static_cast<std::int16_t>(turn > 0 ? -1 : 1) : l,
                                    rr == 0 ? static_cast<std::int16_t>(turn > 0 ? 1 : -1) : rr,
                                    previousLeft, previousRight, feedback, state, pwmLimit, along, against);
        r.curvatureRequested = requested;
        if (r.status == Status::Unchanged && (r.left != left0 || r.right != right0)) r.status = Status::Spin;
        if (r.status == Status::Unchanged) { r.left = left0; r.right = right0; }
        return r;
    }
    Result r;
    bool moving[2];
    std::int16_t minimum[2];
    const std::int16_t previous[2] = {previousLeft, previousRight};
    for (int i = 0; i < 2; ++i)
        minimum[i] = wheelMinimum(i, 1, previous[i], feedback, state, along, against, moving[i]);
    r.movingLeft = moving[0]; r.movingRight = moving[1];
    r.minLeft = minimum[0]; r.minRight = minimum[1];
    r.boostLeft = state ? state->boost[0] : 0; r.boostRight = state ? state->boost[1] : 0;
    r.left = left0; r.right = right0;
    if (left0 == 0 && right0 == 0) { r.status = Status::Idle; return r; }
    if (left0 >= minimum[0] && right0 >= minimum[1]) { r.status = Status::Unchanged; return r; }

    const double creep = minimum[0] > minimum[1] ? minimum[0] : minimum[1];
    r.baseMin = std::fmax(minimum[0] + difference / 2.0, minimum[1] - difference / 2.0);
    r.baseCap = std::fmax(straightCap, creep);
    r.curvatureRequested = requested;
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
    // Curvature not reachable with both wheels moving along inside the speed cap.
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

// FORWARD request (base >= 0).
inline Result allocateForward(double base, double difference,
                              std::int16_t previousLeft, std::int16_t previousRight,
                              double straightCap, const Feedback* feedback,
                              MotionState* state, int pwmLimit, bool allowSpin = false) {
    return allocateAlong(base, difference, previousLeft, previousRight, straightCap, feedback, state,
                         pwmLimit, allowSpin, FORWARD_LIMITS, REVERSE_LIMITS);
}

// REVERSE request (base <= 0): mirror into the travel frame, allocate, mirror back.
inline Result allocateReverse(double base, double difference,
                              std::int16_t previousLeft, std::int16_t previousRight,
                              double straightCap, const Feedback* feedback,
                              MotionState* state, int pwmLimit, bool allowSpin = false) {
    Feedback mirrored;
    if (feedback) { mirrored = *feedback; mirrored.left = -feedback->left; mirrored.right = -feedback->right; }
    Result r = allocateAlong(-base, -difference, static_cast<std::int16_t>(-previousLeft),
                             static_cast<std::int16_t>(-previousRight), straightCap,
                             feedback ? &mirrored : nullptr, state, pwmLimit, allowSpin,
                             REVERSE_LIMITS, FORWARD_LIMITS);
    r.left = static_cast<std::int16_t>(-r.left); r.right = static_cast<std::int16_t>(-r.right);
    return r;
}

}  // namespace tree2_feasibility
