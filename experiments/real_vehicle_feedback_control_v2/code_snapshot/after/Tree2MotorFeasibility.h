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

// REVERSE direction: PARTLY BOUNDED by data, not calibrated. The seven team route logs
// (127c76f, experiments/tree2_deadzone_compensation/data) show reverse break-away at
// left 26 (2/2 events) and right 27 (5/5), and reverse turning sustained at left 22 and
// right 25 (all samples): the mirrored values are therefore upper bounds that were
// sufficient on the ground, but the true reverse thresholds below them are unknown.
// Per-direction learning (Compensation below) adapts if the reverse dead zone is higher.
inline constexpr Limits REVERSE_LIMITS{{26, 22}, {27, 25}, 2, 10, 3};

// ---------------------------------------------------------------------------------
// Dead-zone compensation (experiments/tree2_deadzone_compensation). Disabled by
// TREE2_DZ_COMPENSATION=0, which restores the behaviour above bit for bit.
//  * Break-away recovery: a wheel commanded at/above its floor that shows no encoder
//    motion for `stallCycles` decisions gets +stallStep per decision, bounded by
//    stallBoostMax (data: 85-93 % of starts move at 23/25 within 40 ms; the tail
//    needed up to 34 (left) / 37 (right) PWM; one decision of latency is 40-57 ms).
//  * Learned sustain floor (hysteresis): a wheel that was turning in a direction and
//    stops while still commanded in that direction proves its sustain floor too low
//    for this run: the floor for that wheel and direction rises by learnStep (bounded
//    by learnMax) and decays by 1 after learnDecay decisions of uninterrupted motion.
//    The start floor is never below the learned sustain floor.
//  * Synchronised spin: in an in-place rotation, if one wheel turns and the other is
//    stalled, the turning wheel is held at its own minimum and the stalled one is
//    boosted at once, so the spin does not degenerate into a one-wheel pivot.
//  * Stall abort: commanded motion with no encoder motion on either wheel for
//    abortDecisions decisions, or one wheel driven at/above its floor without moving for
//    wheelAbortDecisions decisions (its bounded boost exhausted: a blocked wheel or a dead
//    zone beyond the recoverable range) -> Result::abort, the caller stops (safe stop).
//    Without it a one-wheel spin orbits the goal instead of rotating in place.
// ---------------------------------------------------------------------------------
#ifndef TREE2_DZ_COMPENSATION
#define TREE2_DZ_COMPENSATION 1
#endif
#ifndef TREE2_DZ_STALL_CYCLES
#define TREE2_DZ_STALL_CYCLES 2
#endif
#ifndef TREE2_DZ_STALL_STEP
#define TREE2_DZ_STALL_STEP 3
#endif
#ifndef TREE2_DZ_STALL_BOOST_MAX
#define TREE2_DZ_STALL_BOOST_MAX 12
#endif
#ifndef TREE2_DZ_LEARN_STEP
#define TREE2_DZ_LEARN_STEP 2
#endif
#ifndef TREE2_DZ_LEARN_MAX
#define TREE2_DZ_LEARN_MAX 10
#endif
#ifndef TREE2_DZ_LEARN_DECAY
#define TREE2_DZ_LEARN_DECAY 40
#endif
#ifndef TREE2_DZ_SYNC_SPIN
#define TREE2_DZ_SYNC_SPIN 1
#endif
#ifndef TREE2_DZ_ABORT_DECISIONS
#define TREE2_DZ_ABORT_DECISIONS 60
#endif
#ifndef TREE2_DZ_WHEEL_ABORT_DECISIONS
#define TREE2_DZ_WHEEL_ABORT_DECISIONS 20
#endif
// ---------------------------------------------------------------------------------
// Real-vehicle feedback round (experiments/real_vehicle_feedback_control_v2), from the
// 2026-11-30 ground runs on firmware 04a9f5a4a / stampc3_pwm45:
//  * Moving evidence: a wheel counts as turning in a direction only with >= movingCounts
//    encoder counts in one decision. In the ROTATE stall a single count of jitter (-1 on
//    the right wheel) cleared that wheel's boost and let the synchronised-spin rule cap it
//    from -39 to -25 while it was not turning. At the 22/25 sustain floors a turning wheel
//    gives about 9 counts per decision, so 2 counts cannot hide real motion.
//  * Pivot fallback: a one-wheel pivot whose outer wheel stays still for
//    pivotFallbackDecisions decisions is replaced, for pivotFallbackHold decisions, by the
//    two-wheel LIFT arc (both wheels at their minimums, Tree 2 difference kept). On the
//    ground the pivot outer wheel did not move at 27-41 PWM, while two-wheel forward
//    motion at 26-29 PWM did, moments earlier on the same run.
//  * Compensation ceiling: dead-zone compensation never raises a wheel above
//    max(|nominal Tree 2 command|, compCeiling). Default 45 = the nominal forward PWM of
//    stampc3_pwm45 and the highest PWM in the ground calibration logs; it is NOT a
//    calibrated break-away value. The hardware command range (PWM_LIMIT 100) is unchanged.
//  * infeasible: consecutive FORWARD/REVERSE decisions in which the requested curvature
//    was not executable by a two-wheel arc (PIVOT, or its fallback). Reported to the
//    Tree 1 supervisor (Tree1PathController::setMotionReport).
// ---------------------------------------------------------------------------------
#ifndef TREE2_DZ_MOVING_COUNTS
#define TREE2_DZ_MOVING_COUNTS 2
#endif
#ifndef TREE2_DZ_PIVOT_FALLBACK_DECISIONS
#define TREE2_DZ_PIVOT_FALLBACK_DECISIONS 2
#endif
#ifndef TREE2_DZ_PIVOT_FALLBACK_HOLD
#define TREE2_DZ_PIVOT_FALLBACK_HOLD 10
#endif
#ifndef TREE2_DZ_COMP_CEILING
#define TREE2_DZ_COMP_CEILING 45
#endif

struct Compensation {
    bool enabled;
    std::uint8_t stallCycles;
    std::int16_t stallStep, stallBoostMax;
    std::int16_t learnStep, learnMax;
    std::uint16_t learnDecay;
    bool syncSpin;
    std::uint16_t abortDecisions;
    std::uint8_t wheelAbortDecisions;
    std::uint8_t movingCounts;            // counts per decision that prove motion (1 = previous round)
    std::uint8_t pivotFallbackDecisions;  // 0 disables the pivot fallback
    std::uint8_t pivotFallbackHold;
    std::int16_t compCeiling;             // 0 disables the compensation ceiling
};
inline constexpr Compensation NO_COMPENSATION{false, 0, 0, 0, 0, 0, 0, false, 0, 0, 1, 0, 0, 0};
inline constexpr Compensation DEPLOYED_COMPENSATION{
    TREE2_DZ_COMPENSATION != 0, TREE2_DZ_STALL_CYCLES, TREE2_DZ_STALL_STEP, TREE2_DZ_STALL_BOOST_MAX,
    TREE2_DZ_LEARN_STEP, TREE2_DZ_LEARN_MAX, TREE2_DZ_LEARN_DECAY, TREE2_DZ_SYNC_SPIN != 0,
    TREE2_DZ_ABORT_DECISIONS, TREE2_DZ_WHEEL_ABORT_DECISIONS, TREE2_DZ_MOVING_COUNTS,
    TREE2_DZ_PIVOT_FALLBACK_DECISIONS, TREE2_DZ_PIVOT_FALLBACK_HOLD, TREE2_DZ_COMP_CEILING};

enum class Status : std::uint8_t {
    NotApplied = 0,  // STOP, or the layer is disabled for this branch
    Unchanged = 1,   // request already physically feasible
    Lifted = 2,      // base raised to base_min, difference kept
    Pivot = 3,       // curvature unreachable with both wheels moving along: inner wheel stopped
    Idle = 4,        // the policy asked for (0,0): never create motion
    Spin = 5,        // in-place rotation, both wheels opposite and above their minimum
    LiftFallback = 6 // pivot outer wheel did not move: two-wheel LIFT arc instead
};

inline const char* statusName(Status s) {
    switch (s) {
        case Status::Unchanged: return "UNCHANGED";
        case Status::Lifted: return "LIFT_DEADZONE";
        case Status::Pivot: return "PIVOT_INFEASIBLE_CURVATURE";
        case Status::Idle: return "IDLE_ZERO_REQUEST";
        case Status::Spin: return "SPIN_IN_PLACE";
        case Status::LiftFallback: return "LIFT_PIVOT_FALLBACK";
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
    // Dead-zone compensation, per wheel and per direction set (0 forward limits, 1 reverse limits).
    std::int16_t learned[2][2] = {{0, 0}, {0, 0}};
    std::uint16_t smooth[2][2] = {{0, 0}, {0, 0}};
    bool wasMoving[2][2] = {{false, false}, {false, false}};
    std::uint16_t noMotion = 0;
    std::uint8_t pivotStall = 0;    // pivot decisions whose outer wheel did not move
    std::uint8_t pivotHold = 0;     // remaining pivot-fallback decisions
    std::int8_t lastPivotOuter = -1; // outer wheel of the previous decision's pivot (-1: none)
    std::uint16_t infeasible = 0;   // consecutive curvature-infeasible travel decisions
    void reset() {
        pivotStall = 0; pivotHold = 0; lastPivotOuter = -1; infeasible = 0;
        stalled[0] = stalled[1] = 0; boost[0] = boost[1] = 0;
        for (int i = 0; i < 2; ++i)
            for (int d = 0; d < 2; ++d) { learned[i][d] = 0; smooth[i][d] = 0; wasMoving[i][d] = false; }
        noMotion = 0;
    }
};

struct Result {
    std::int16_t left = 0, right = 0;
    Status status = Status::NotApplied;
    std::int16_t minLeft = 0, minRight = 0;
    std::int16_t boostLeft = 0, boostRight = 0;
    bool movingLeft = false, movingRight = false;
    double baseMin = 0, baseCap = 0;
    double curvatureRequested = 0, curvatureLift = 0;  // |d| / (2 base) proxies
    std::int16_t learnedLeft = 0, learnedRight = 0;    // learned sustain offsets used this decision
    bool synced = false;                                // synchronised-spin rule acted
    bool abort = false;                                 // stall abort: the caller must stop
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
                                 bool& moving, const Compensation& comp = NO_COMPENSATION) {
    const Limits& lim = sign > 0 ? along : against;
    const WheelLimit wheel = i == 0 ? lim.left : lim.right;
    const int d = &lim == &REVERSE_LIMITS ? 1 : 0;   // physical direction set of these limits
    const bool dz = comp.enabled && state;
    const int movingMin = dz && comp.movingCounts > 1 ? comp.movingCounts : 1;
    const std::int16_t learned = dz ? state->learned[i][d] : 0;
    const std::int16_t sustain = static_cast<std::int16_t>(wheel.sustain + learned);
    std::int16_t start = wheel.start > wheel.sustain ? wheel.start : wheel.sustain;
    if (start < sustain) start = sustain;
    const int commanded = sign * previous;  // previous command in this direction
    const std::uint8_t cycles = dz ? comp.stallCycles : lim.stallCycles;
    const std::int16_t step = dz ? comp.stallStep : lim.stallStep;
    const std::int16_t boostMax = dz ? comp.stallBoostMax : lim.stallBoostMax;
    if (feedback && feedback->valid) {
        const std::int32_t delta = sign * (i == 0 ? feedback->left : feedback->right);
        moving = delta >= movingMin;  // motion in this direction only; coasting the other way must restart
        if (state) {
            if (moving) {
                state->stalled[i] = 0;
                state->boost[i] = 0;
                if (dz) {
                    state->wasMoving[i][d] = true;
                    if (++state->smooth[i][d] >= comp.learnDecay) {
                        state->smooth[i][d] = 0;
                        if (state->learned[i][d] > 0) --state->learned[i][d];
                    }
                }
            } else if (commanded >= wheel.sustain) {
                if (dz && state->wasMoving[i][d]) {
                    // Was turning this way and stopped while still driven: sustain floor too low.
                    const int raised = state->learned[i][d] + comp.learnStep;
                    state->learned[i][d] = static_cast<std::int16_t>(raised > comp.learnMax ? comp.learnMax : raised);
                    state->smooth[i][d] = 0;
                    state->wasMoving[i][d] = false;
                }
                // Commanded at/above a motion threshold, yet no encoder motion.
                if (state->stalled[i] < 255) ++state->stalled[i];
                if (dz && comp.wheelAbortDecisions > 0 && state->stalled[i] >= comp.wheelAbortDecisions)
                    state->noMotion = 65535;  // escalated to the stall abort by trackNoMotion's caller
                if (state->stalled[i] >= cycles) {
                    const int boosted = state->boost[i] + step;
                    state->boost[i] = static_cast<std::int16_t>(boosted > boostMax ? boostMax : boosted);
                }
            } else {
                state->stalled[i] = 0;  // not commanded to move this way: nothing to diagnose
                if (dz) state->wasMoving[i][d] = false;
            }
        }
        if (dz) {
            const std::int16_t l = state->learned[i][d];
            const std::int16_t s2 = static_cast<std::int16_t>(wheel.sustain + l);
            std::int16_t st2 = wheel.start > wheel.sustain ? wheel.start : wheel.sustain;
            if (st2 < s2) st2 = s2;
            return static_cast<std::int16_t>((moving ? s2 : st2) + state->boost[i]);
        }
    } else {
        // Without encoders: the allocator only outputs 0 or a value >= its minimum,
        // so a previous command >= sustain implies the wheel was being driven.
        moving = commanded >= wheel.sustain;
    }
    return static_cast<std::int16_t>((moving ? sustain : start) + (state ? state->boost[i] : 0));
}

// Stall abort bookkeeping: commanded motion (a previous command on either wheel) with no
// encoder motion on either wheel. Sets r.abort after comp.abortDecisions decisions.
inline void trackNoMotion(std::int16_t previousLeft, std::int16_t previousRight, const Feedback* feedback,
                          MotionState* state, const Compensation& comp, Result& r) {
    if (!comp.enabled || !state || !feedback || !feedback->valid) return;
    if ((previousLeft != 0 || previousRight != 0) && feedback->left == 0 && feedback->right == 0) {
        if (state->noMotion < 65535) ++state->noMotion;
    } else {
        state->noMotion = 0;
    }
    if (comp.abortDecisions > 0 && state->noMotion >= comp.abortDecisions) r.abort = true;
}
inline void escalateWheelStall(const MotionState* state, const Compensation& comp, Result& r) {
    if (comp.enabled && state && state->noMotion == 65535) r.abort = true;
}
// Compensation ceiling: a wheel raised above its nominal Tree 2 command never exceeds
// max(|nominal|, compCeiling). Returns true if it acted. Applied only with a motion state
// (the firmware path); stateless calls (parity tests) are unchanged.
inline bool applyCeiling(std::int16_t& out, std::int16_t nominal, const Compensation& comp) {
    if (!comp.enabled || comp.compCeiling <= 0) return false;
    const int a = out < 0 ? -out : out, n = nominal < 0 ? -nominal : nominal;
    if (a <= n || a <= comp.compCeiling) return false;
    const int lim = n > comp.compCeiling ? n : comp.compCeiling;
    out = static_cast<std::int16_t>(out < 0 ? -lim : lim);
    return true;
}

// Opposite-sign wheel commands (in-place rotation): each wheel keeps its sign and
// is raised to max(|request|, its minimum for that direction).
inline Result allocateRotation(std::int16_t left0, std::int16_t right0,
                               std::int16_t previousLeft, std::int16_t previousRight,
                               const Feedback* feedback, MotionState* state, int pwmLimit,
                               const Limits& along = FORWARD_LIMITS, const Limits& against = REVERSE_LIMITS,
                               const Compensation& comp = DEPLOYED_COMPENSATION) {
    Result r;
    r.left = left0; r.right = right0;
    trackNoMotion(previousLeft, previousRight, feedback, state, comp, r);
    if (state && comp.enabled) { state->infeasible = 0; state->pivotStall = 0; state->pivotHold = 0; state->lastPivotOuter = -1; }
    if (left0 == 0 && right0 == 0) { r.status = Status::Idle; return r; }
    const int sl = left0 > 0 ? 1 : -1, sr = right0 > 0 ? 1 : -1;
    bool ml = false, mr = false;
    r.minLeft = wheelMinimum(0, sl, previousLeft, feedback, state, along, against, ml, comp);
    r.minRight = wheelMinimum(1, sr, previousRight, feedback, state, along, against, mr, comp);
    r.movingLeft = ml; r.movingRight = mr;
    bool capLeft = false, capRight = false;
    if (comp.enabled && comp.syncSpin && state && feedback && feedback->valid && sl != sr && ml != mr) {
        // One wheel turns, its partner is stalled although driven: boost the stalled one
        // now and hold the turning one at its own minimum (no one-wheel pivot drift).
        const int stalledWheel = ml ? 1 : 0;
        const int commandedStalled = stalledWheel == 0 ? sl * previousLeft : sr * previousRight;
        if (commandedStalled >= 1) {
            const int boosted = state->boost[stalledWheel] + comp.stallStep;
            const std::int16_t add = static_cast<std::int16_t>(
                (boosted > comp.stallBoostMax ? comp.stallBoostMax : boosted) - state->boost[stalledWheel]);
            state->boost[stalledWheel] = static_cast<std::int16_t>(state->boost[stalledWheel] + add);
            if (stalledWheel == 0) { r.minLeft = static_cast<std::int16_t>(r.minLeft + add); capRight = true; }
            else { r.minRight = static_cast<std::int16_t>(r.minRight + add); capLeft = true; }
            r.synced = true;
        }
    }
    escalateWheelStall(state, comp, r);
    r.boostLeft = state ? state->boost[0] : 0; r.boostRight = state ? state->boost[1] : 0;
    if (state && comp.enabled) {
        r.learnedLeft = state->learned[0][&(sl > 0 ? along : against) == &REVERSE_LIMITS ? 1 : 0];
        r.learnedRight = state->learned[1][&(sr > 0 ? along : against) == &REVERSE_LIMITS ? 1 : 0];
    }
    if (!r.synced && sl * left0 >= r.minLeft && sr * right0 >= r.minRight) { r.status = Status::Unchanged; return r; }
    const int al = capLeft ? r.minLeft : (sl * left0 > r.minLeft ? sl * left0 : r.minLeft);
    const int ar = capRight ? r.minRight : (sr * right0 > r.minRight ? sr * right0 : r.minRight);
    r.left = roundPwm(sl * al, pwmLimit); r.right = roundPwm(sr * ar, pwmLimit);
    if (state) { applyCeiling(r.left, left0, comp); applyCeiling(r.right, right0, comp); }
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
                            const Limits& along, const Limits& against,
                            const Compensation& comp = DEPLOYED_COMPENSATION) {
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
                                    previousLeft, previousRight, feedback, state, pwmLimit, along, against, comp);
        r.curvatureRequested = requested;
        if (r.status == Status::Unchanged && (r.left != left0 || r.right != right0)) r.status = Status::Spin;
        if (r.status == Status::Unchanged) { r.left = left0; r.right = right0; }
        return r;
    }
    Result r;
    trackNoMotion(previousLeft, previousRight, feedback, state, comp, r);
    bool moving[2];
    std::int16_t minimum[2];
    const std::int16_t previous[2] = {previousLeft, previousRight};
    for (int i = 0; i < 2; ++i)
        minimum[i] = wheelMinimum(i, 1, previous[i], feedback, state, along, against, moving[i], comp);
    if (state && comp.enabled) {
        const int d = &along == &REVERSE_LIMITS ? 1 : 0;
        r.learnedLeft = state->learned[0][d]; r.learnedRight = state->learned[1][d];
    }
    escalateWheelStall(state, comp, r);
    r.movingLeft = moving[0]; r.movingRight = moving[1];
    r.minLeft = minimum[0]; r.minRight = minimum[1];
    r.boostLeft = state ? state->boost[0] : 0; r.boostRight = state ? state->boost[1] : 0;
    r.left = left0; r.right = right0;
    const bool track = state && comp.enabled;
    if (track && comp.pivotFallbackDecisions > 0) {
        // Did the previous decision's pivot move its outer wheel?
        const int o = state->lastPivotOuter;
        if (o >= 0 && feedback && feedback->valid && previous[o] >= 1 && !moving[o]) {
            if (state->pivotStall < 255) ++state->pivotStall;
        } else if (o >= 0) {
            state->pivotStall = 0;
        }
    }
    // Bookkeeping shared by every exit: curvature-infeasible counter and pivot memory.
    auto finish = [&](Status status, int pivotOuter) {
        r.status = status;
        if (track) {
            const bool infeasible = status == Status::Pivot || status == Status::LiftFallback;
            state->infeasible = infeasible ? static_cast<std::uint16_t>(state->infeasible < 65535 ? state->infeasible + 1 : 65535) : 0;
            state->lastPivotOuter = static_cast<std::int8_t>(pivotOuter);
            if (status != Status::Pivot && status != Status::LiftFallback) { state->pivotStall = 0; state->pivotHold = 0; }
        }
        return r;
    };
    if (left0 == 0 && right0 == 0) return finish(Status::Idle, -1);
    if (left0 >= minimum[0] && right0 >= minimum[1]) return finish(Status::Unchanged, -1);

    const double creep = minimum[0] > minimum[1] ? minimum[0] : minimum[1];
    r.baseMin = std::fmax(minimum[0] + difference / 2.0, minimum[1] - difference / 2.0);
    r.baseCap = std::fmax(straightCap, creep);
    r.curvatureRequested = requested;
    r.curvatureLift = r.baseMin > 1e-9 ? magnitude / (2.0 * r.baseMin) : 0.0;
    const bool liftWithinCap = r.baseMin <= r.baseCap + 1e-9;
    const bool liftCloser = r.curvatureRequested <= 1.0 &&
        r.curvatureRequested * r.curvatureRequested <= r.curvatureLift + 1e-12;
    auto lift = [&]() {
        std::int16_t left = roundPwm(r.baseMin - difference / 2.0, pwmLimit);
        std::int16_t right = roundPwm(r.baseMin + difference / 2.0, pwmLimit);
        if (left < minimum[0]) left = minimum[0];
        if (right < minimum[1]) right = minimum[1];
        if (track) { applyCeiling(left, left0, comp); applyCeiling(right, right0, comp); }
        r.left = left; r.right = right;
    };
    if (liftWithinCap && (liftCloser || magnitude < 0.5)) {
        lift();
        return finish(Status::Lifted, -1);
    }
    // Curvature not reachable with both wheels moving along inside the speed cap.
    if (track && comp.pivotFallbackDecisions > 0 &&
        (state->pivotHold > 0 || state->pivotStall >= comp.pivotFallbackDecisions)) {
        // The pivot outer wheel did not move on the ground: two-wheel arc instead.
        if (state->pivotHold == 0) { state->pivotHold = comp.pivotFallbackHold; state->pivotStall = 0; }
        --state->pivotHold;
        lift();
        return finish(Status::LiftFallback, -1);
    }
    int outerWheel;
    if (difference > 0) {
        const std::int16_t outer = roundPwm(difference, pwmLimit);
        r.left = 0; r.right = outer > minimum[1] ? outer : minimum[1];
        if (track) applyCeiling(r.right, right0, comp);
        outerWheel = 1;
    } else {
        const std::int16_t outer = roundPwm(-difference, pwmLimit);
        r.right = 0; r.left = outer > minimum[0] ? outer : minimum[0];
        if (track) applyCeiling(r.left, left0, comp);
        outerWheel = 0;
    }
    return finish(Status::Pivot, outerWheel);
}

// FORWARD request (base >= 0).
inline Result allocateForward(double base, double difference,
                              std::int16_t previousLeft, std::int16_t previousRight,
                              double straightCap, const Feedback* feedback,
                              MotionState* state, int pwmLimit, bool allowSpin = false,
                              const Compensation& comp = DEPLOYED_COMPENSATION) {
    return allocateAlong(base, difference, previousLeft, previousRight, straightCap, feedback, state,
                         pwmLimit, allowSpin, FORWARD_LIMITS, REVERSE_LIMITS, comp);
}

// REVERSE request (base <= 0): mirror into the travel frame, allocate, mirror back.
inline Result allocateReverse(double base, double difference,
                              std::int16_t previousLeft, std::int16_t previousRight,
                              double straightCap, const Feedback* feedback,
                              MotionState* state, int pwmLimit, bool allowSpin = false,
                              const Compensation& comp = DEPLOYED_COMPENSATION) {
    Feedback mirrored;
    if (feedback) { mirrored = *feedback; mirrored.left = -feedback->left; mirrored.right = -feedback->right; }
    Result r = allocateAlong(-base, -difference, static_cast<std::int16_t>(-previousLeft),
                             static_cast<std::int16_t>(-previousRight), straightCap,
                             feedback ? &mirrored : nullptr, state, pwmLimit, allowSpin,
                             REVERSE_LIMITS, FORWARD_LIMITS, comp);
    r.left = static_cast<std::int16_t>(-r.left); r.right = static_cast<std::int16_t>(-r.right);
    return r;
}

}  // namespace tree2_feasibility
