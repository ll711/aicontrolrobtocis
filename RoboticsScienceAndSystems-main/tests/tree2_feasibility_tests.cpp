// Unit tests for the FORWARD dead-zone / stall feasibility layer and the
// diagnostics chain. Includes the exact inputs that stalled the physical robot.
#include "Tree2MotorController.h"
#include "Tree2ControlPolicy.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>

#if TREE2_MOTOR_FEASIBILITY && !TREE2_USE_LEGACY
namespace {
int checks = 0;
void require(bool ok, const char* what) {
    ++checks;
    if (!ok) { std::printf("FAIL: %s\n", what); std::exit(1); }
}
using namespace tree2_feasibility;
constexpr double kPi = 3.14159265358979323846;

tree1_embedded::Output forward(double angle, double distance) {
    tree1_embedded::Output o{};
    o.mode = tree1_model::Action::FORWARD;
    o.delta_theta = angle;
    o.geometry.features[7] = o.geometry.features[8] = distance;
    return o;
}

// Unconstrained measured-forward-v1 request with an arbitrary FORWARD_PWM
// (the tested hardware build used 80). Mirrors Tree2MotorController.cpp.
void request(double angle, double forwardPwm, double& base, double& diff) {
    const float a = static_cast<float>(angle);
    diff = tree2_measured::predict(a, 1, 0, 0);
    base = forwardPwm * std::fmax(0.0, std::fmin(1.0, std::cos(angle))) *
           tree2_measured::forwardSpeedScale(a, static_cast<float>(diff));
}

void physicalStallInputs() {
    // physical-1795627750891 (FORWARD 80, ROTATE 45): delta -66.901 deg -> (-4,16)
    // physical-1795627938649 (FORWARD 80, ROTATE 60): delta -62.757 deg -> (-3,18)
    struct Case { double deg; int left, right; } cases[] = {{-66.901, -4, 16}, {-62.757, -3, 18}};
    for (const auto& c : cases) {
        double base, diff;
        request(c.deg * kPi / 180, 80, base, diff);
        require(std::lround(base - diff / 2) == c.left && std::lround(base + diff / 2) == c.right,
                "unconstrained chain reproduces the logged physical dead command");
        Feedback stopped; stopped.valid = true;  // encoders were not moving
        MotionState state;
        const Result r = allocateForward(base, diff, c.left, c.right, 80, &stopped, &state, 100);
        // The policy asked for counter-rotation (c_req > 1): the closest executable
        // forward motion is a pivot on the left (inner) wheel, not a wide fast arc.
        require(r.curvatureRequested > 1.0, "logged dead command requested counter-rotation");
        require(r.status == Status::Pivot, "physical stall input becomes an inner-wheel pivot");
        require(r.left == 0, "inner wheel is a true stop, not a dead-zone command");
        require(r.right >= FORWARD_LIMITS.right.start && r.right > 23, "outer wheel above start threshold and dead zone 23");
        require(r.right - r.left >= diff - 0.5, "pivot keeps at least the Tree2 difference");
        require(r.right <= 30, "pivot does not hide the problem behind a large PWM");
        request(c.deg * kPi / 180, 45, base, diff);
        const Result s = allocateForward(base, diff, 0, 0, 45, &stopped, nullptr, 100);
        require(s.status == Status::Pivot && s.left == 0 && s.right >= 27, "repository constants pivot as well");
    }
}

void anomalyTable() {
    const int table[][2] = {{2, 21}, {-4, 16}, {-5, 15}, {-6, 13}, {-7, 11}, {-7, 12}, {16, 1}, {13, -2}};
    for (const auto& row : table) {
        const double base = (row[0] + row[1]) / 2.0, diff = row[1] - row[0];
        const Result r = allocateForward(base, diff, 0, 0, 45, nullptr, nullptr, 100);
        require(r.status == Status::Pivot, "reported anomaly (tight turn request) becomes a pivot");
        const int inner = diff > 0 ? r.left : r.right, outer = diff > 0 ? r.right : r.left;
        require(inner == 0 && outer >= 26, "anomaly: inner wheel stopped, outer above start threshold");
        require((r.right - r.left) * diff > 0 && std::abs(r.right - r.left) >= std::abs(diff) - 0.5, "anomaly direction and difference kept");
    }
}

void feasibleRequestsUntouched() {
    const double pairs[][2] = {{45, 45}, {35, 55}, {55, 35}, {30, 26}, {22, 40}};
    for (const auto& p : pairs) {
        Feedback moving; moving.valid = true; moving.left = moving.right = 10;
        const Result r = allocateForward((p[0] + p[1]) / 2, p[1] - p[0], 40, 40, 45, &moving, nullptr, 100);
        require(r.status == Status::Unchanged && r.left == p[0] && r.right == p[1], "feasible request unchanged");
    }
    const Result idle = allocateForward(0, 0, 0, 0, 45, nullptr, nullptr, 100);
    require(idle.status == Status::Idle && idle.left == 0 && idle.right == 0, "zero request never creates motion");
}

void startVersusSustain() {
    Feedback moving; moving.valid = true; moving.left = moving.right = 8;
    Feedback stopped; stopped.valid = true;
    const Result a = allocateForward(10, 0, 30, 30, 45, &moving, nullptr, 100);
    require(a.minLeft == 22 && a.minRight == 25 && a.left == 25 && a.right == 25, "moving wheels use sustain thresholds");
    const Result b = allocateForward(10, 0, 30, 30, 45, &stopped, nullptr, 100);
    require(b.minLeft == 26 && b.minRight == 27 && b.left == 27 && b.right == 27, "stopped wheels use start thresholds");
    Feedback backwards; backwards.valid = true; backwards.left = -6; backwards.right = 8;
    const Result c = allocateForward(10, 0, -45, 45, 45, &backwards, nullptr, 100);
    require(c.minLeft == 26 && c.minRight == 25, "a wheel coasting backwards (after ROTATE) must restart forward");
    const Result d = allocateForward(10, 0, 30, 10, 45, nullptr, nullptr, 100);
    require(d.minLeft == 22 && d.minRight == 27, "without encoders a previous command below sustain means stopped");
}

void stallRecovery() {
    // A gentle left arc (c_req < 1) whose wheels the encoders report as stuck.
    MotionState state;
    Feedback stopped; stopped.valid = true;
    std::int16_t left = 26, right = 40;
    int boosts[8] = {};
    for (int cycle = 0; cycle < 8; ++cycle) {
        const Result r = allocateForward(30, 14, left, right, 45, &stopped, &state, 100, false, NO_COMPENSATION);
        boosts[cycle] = r.boostLeft;
        require(r.status == Status::Lifted || r.status == Status::Unchanged, "gentle arc stays an arc");
        require(r.right - r.left >= 13 && r.right - r.left <= 15, "boost keeps the difference");
        left = r.left; right = r.right;
    }
    require(boosts[0] == 0 && boosts[1] == 0 && boosts[2] == 2 && boosts[3] == 4, "boost starts after 3 stalled decisions");
    require(boosts[7] == FORWARD_LIMITS.stallBoostMax, "boost is bounded");
    require(left <= FORWARD_LIMITS.left.start + FORWARD_LIMITS.stallBoostMax, "boosted wheel stays bounded");
    Feedback moving; moving.valid = true; moving.left = 4; moving.right = 9;
    const Result r = allocateForward(30, 14, left, right, 45, &moving, &state, 100, false, NO_COMPENSATION);
    require(r.boostLeft == 0 && r.boostRight == 0 && state.stalled[0] == 0, "motion clears the stall boost");
    require(r.left == 23 && r.right == 37, "moving wheels return to the unconstrained arc");
    // Pivot outer wheel stuck: its minimum is raised the same way.
    MotionState pivot; std::int16_t pl = 0, pr = 27;
    for (int cycle = 0; cycle < 6; ++cycle) {
        const Result q = allocateForward(5.87, 19.55, pl, pr, 80, &stopped, &pivot, 100, false, NO_COMPENSATION);
        require(q.status == Status::Pivot && q.left == 0, "pivot keeps the inner wheel stopped");
        pl = q.left; pr = q.right;
    }
    require(pr == 27 + 2 * 4 && pivot.boost[0] == 0, "stalled pivot outer wheel boosted, idle inner wheel not");
}

void nearGoal() {
    // Straight approach 8 mm before the goal: request 18/18 (both below 25).
    Feedback moving; moving.valid = true; moving.left = moving.right = 9;
    const Result s = allocateForward(18, 0, 25, 25, 45 * 0.4, &moving, nullptr, 100);
    require(s.status == Status::Lifted && s.left == 25 && s.right == 25, "straight creep at the lowest moving command");
    // Sharp turn 6 mm before the goal: forward arc would exceed the cap -> pivot.
    const Result p = allocateForward(4, 19.5, 0, 0, 45 * 0.3, nullptr, nullptr, 100);
    require(p.status == Status::Pivot && p.left == 0 && p.right >= 27, "infeasible curvature pivots on the inner wheel");
    const Result q = allocateForward(4, -19.5, 0, 0, 45 * 0.3, nullptr, nullptr, 100);
    require(q.status == Status::Pivot && q.right == 0 && q.left >= 26, "right pivot mirrors");
}

void adapterBranches() {
    tree2_motor::Command c; tree2_motor::Diagnostics d; MotionState state; state.boost[0] = 6;
    tree1_embedded::Output o{}; o.mode = tree1_model::Action::STOP;
    require(tree2_motor::predict(o, 40, 40, nullptr, &state, c, &d) && c.left == 0 && c.right == 0, "STOP outputs zero");
    require(d.branch == tree2_motor::Branch::Stop && state.boost[0] == 0, "STOP clears the stall state");
    o.mode = tree1_model::Action::ROTATE; o.delta_theta = -1.4;
    // 45 * 1.4 rad = 63 PWM, clipped to ROTATE_PWM_LIMIT (35 before, 60 with the 80/60 set).
    const int rotateCmd = static_cast<int>(std::lround(std::fmin(45.0 * 1.4, tree2_motor::ROTATE_PWM_LIMIT)));
    require(tree2_motor::predict(o, 0, 0, nullptr, nullptr, c, &d) && c.left == -rotateCmd && c.right == rotateCmd,
            "large ROTATE request clears both minimums");
#if TREE2_FEASIBILITY_SPIN
    require(d.feasibility.status == Status::Unchanged, "ROTATE checked by the rotation floor");
    o.delta_theta = -0.3;  // small ROTATE request: 45*0.3 = 13.5 PWM, inside the dead zone
    require(tree2_motor::predict(o, 0, 0, nullptr, nullptr, c, &d), "small ROTATE accepted");
    require(d.preLeft == -14 && d.preRight == 14, "small ROTATE pre-compensation");
    require(c.left <= -26 && c.right >= 27 && d.feasibility.status == Status::Spin, "small ROTATE raised out of the dead zone, direction kept");
#endif
    o = forward(-66.901 * kPi / 180, 0.2);
    require(tree2_motor::predict(o, -45, 45, nullptr, nullptr, c, &d), "forward accepted");
    require(d.branch == tree2_motor::Branch::ForwardMeasured && d.leafId == 2, "stall angle uses measured leaf 2");
    require(std::abs(d.leafValue - 20.470953f) < 1e-4f && std::abs(d.difference - 19.5452f) < 1e-3f, "leaf and prediction logged");
    {
        const float a = static_cast<float>(-66.901 * kPi / 180);
        const double base = tree2_motor::FORWARD_PWM * std::cos(-66.901 * kPi / 180) *
                            tree2_measured::forwardSpeedScale(a, d.difference);
        require(d.preLeft == std::lround(base - d.difference / 2) && d.preRight == std::lround(base + d.difference / 2),
                "pre-compensation command logged (measured-forward-v1 with FORWARD_PWM)");
        // FORWARD_PWM=45 gives (-6,13); 80 reproduces the logged physical stall command (-4,16).
        if (tree2_motor::FORWARD_PWM == 80.0)
            require(d.preLeft == -4 && d.preRight == 16, "FORWARD_PWM=80 matches physical-1795627750891 (-4,16)");
    }
    require(c.left == d.finalLeft && c.right == d.finalRight, "final command logged");
#if TREE2_FEASIBILITY_SPIN
    // Counter-rotation request -> in-place spin: left backwards, right forwards, both out of the dead zone.
    require(d.feasibility.status == Status::Spin && c.left <= -22 && c.right >= 25, "counter-rotation request spins in place");
#else
    require(d.feasibility.status == Status::Pivot && c.left == 0 && c.right >= 25, "version 1 pivots");
#endif
    o.mode = tree1_model::Action::REVERSE; o.delta_theta = 0.3;
    tree2_motor::Command plain;
    require(tree2_motor::predict(o, -30, -30, nullptr, nullptr, c, &d) && tree2_motor::predict(o, -30, -30, plain), "reverse accepted");
#if TREE2_FEASIBILITY_REVERSE
    require(c.left == plain.left && c.right == plain.right, "plain and diagnostic overloads agree");
    for (int w = 0; w < 2; ++w) {
        const int v = w ? c.right : c.left;
        require(v <= 0 && (v == 0 || -v >= (w ? REVERSE_LIMITS.right.sustain : REVERSE_LIMITS.left.sustain)) ,
                "REVERSE wheels never inside the (unverified) reverse dead zone");
    }
#else
    require(c.left == d.preLeft && c.right == d.preRight, "REVERSE unchanged in this build");
#endif
}

void reverseAndSpin() {
#if TREE2_FEASIBILITY_REVERSE
    // Logged simulator dead lock: REVERSE creep -19/-19 near the goal (both wheels stopped).
    Feedback stopped; stopped.valid = true;
    Result r = allocateReverse(-19, 0, -19, -19, 35 * 0.55, &stopped, nullptr, 100);
    require(r.status == Status::Lifted && r.left == -27 && r.right == -27, "reverse creep lifted to the start threshold");
    // Mirrors forward exactly: same numbers, opposite signs.
    const Result f = allocateForward(19, 0, 19, 19, 35 * 0.55, &stopped, nullptr, 100);
    require(f.left == -r.left && f.right == -r.right, "reverse is the mirror of forward");
    // Reverse turn keeps the sign of the right-minus-left difference.
    r = allocateReverse(-20, -12, -26, -14, 35, nullptr, nullptr, 100);
    require(r.right - r.left < 0 && r.left <= -22 && r.right <= -25, "reverse lift keeps turn direction");
    // Reverse stall recovery: boost grows while the encoders do not move backwards.
    MotionState st; std::int16_t l = -27, rr = -27;
    for (int k = 0; k < 6; ++k) { const Result q = allocateReverse(-19, 0, l, rr, 19, &stopped, &st, 100, false, NO_COMPENSATION); l = q.left; rr = q.right; }
    require(l <= -(26 + 6) && st.boost[0] == 8, "reverse stall boost");
    Feedback back; back.valid = true; back.left = -5; back.right = -5;
    const Result m = allocateReverse(-19, 0, l, rr, 19, &back, &st, 100, false, NO_COMPENSATION);
    require(st.boost[0] == 0 && m.left == -25 && m.right == -25, "backward motion clears the boost (sustain 22/25)");
#endif
    // Spin: (-4,16) style request, stopped wheels -> (-26, 27); both directions out of the dead zone.
    Feedback stopped2; stopped2.valid = true;
    Result s = allocateForward(5.87, 19.55, -4, 16, 45, &stopped2, nullptr, 100, true);
    require(s.status == Status::Spin && s.left == -26 && s.right == 27, "spin from rest: reverse start left, forward start right");
    s = allocateForward(5.87, -19.55, 16, -4, 45, &stopped2, nullptr, 100, true);
    require(s.status == Status::Spin && s.left == 26 && s.right == -27, "spin mirrors for right turns");
    // A large counter-rotation request that is already feasible stays unchanged.
    s = allocateForward(2, 70, -33, 37, 45, nullptr, nullptr, 100, true);
    require(s.status == Status::Unchanged && s.left == -33 && s.right == 37, "feasible counter-rotation unchanged");
    // c_req <= 1 is never spun.
    s = allocateForward(12, 20, 0, 0, 45, nullptr, nullptr, 100, true);
    require(s.status != Status::Spin && s.left >= 0 && s.right > 0, "c_req <= 1 keeps a forward arc or pivot");
    // Spin stall recovery on both wheels.
    MotionState st2; std::int16_t a = -26, b = 27;
    for (int k = 0; k < 5; ++k) { const Result q = allocateForward(5.87, 19.55, a, b, 45, &stopped2, &st2, 100, true, NO_COMPENSATION); a = q.left; b = q.right; }
    require(a == -(26 + 6) && b == 27 + 6, "spinning wheels boosted symmetrically when stuck");
    // Rotation floor directly.
    const Result rot = allocateRotation(10, -10, 0, 0, nullptr, nullptr, 100);
    require(rot.status == Status::Spin && rot.left == 26 && rot.right == -27, "rotation floor");
}


// Dead-zone compensation (experiments/tree2_deadzone_compensation).
void deadZoneCompensation() {
    const Compensation& C = DEPLOYED_COMPENSATION;
    if (!C.enabled) { std::printf("SKIP: dead-zone compensation disabled in this build\n"); return; }
    Feedback stopped; stopped.valid = true;
    // 1. Faster, bounded break-away recovery.
    {
        MotionState st; std::int16_t l = 26, r = 40; int boosts[8] = {};
        for (int k = 0; k < 8; ++k) { const Result q = allocateForward(30, 14, l, r, 45, &stopped, &st, 100); boosts[k] = q.boostLeft; l = q.left; r = q.right; }
        require(boosts[0] == 0 && boosts[1] == C.stallStep && boosts[2] == 2 * C.stallStep, "break-away boost after stallCycles decisions");
        require(boosts[7] == C.stallBoostMax && l <= FORWARD_LIMITS.left.start + C.stallBoostMax, "break-away boost bounded");
    }
    // 2. Learned sustain floor: moving -> stopped while driven raises the floor; motion keeps it; it decays.
    {
        MotionState st;
        Feedback mv; mv.valid = true; mv.left = 3; mv.right = 3;
        Result q = allocateForward(18, 0, 25, 25, 45, &mv, &st, 100);
        require(q.left == 25 && q.right == 25 && q.learnedLeft == 0, "moving creep at the sustain floor (22/25, lifted to 25)");
        q = allocateForward(18, 0, q.left, q.right, 45, &stopped, &st, 100);   // both stopped although driven
        require(st.learned[0][0] == C.learnStep && st.learned[1][0] == C.learnStep, "sustain stall raises the learned floor");
        require(q.minLeft >= FORWARD_LIMITS.left.start && q.minRight >= FORWARD_LIMITS.right.start, "stopped wheels need the start floor again");
        q = allocateForward(18, 0, q.left, q.right, 45, &mv, &st, 100);
        require(q.minLeft == FORWARD_LIMITS.left.sustain + C.learnStep && q.minRight == FORWARD_LIMITS.right.sustain + C.learnStep,
                "moving again: sustain floor = nominal + learned (hysteresis)");
        for (int k = 0; k < C.learnDecay; ++k) q = allocateForward(18, 0, q.left, q.right, 45, &mv, &st, 100);
        require(st.learned[0][0] == C.learnStep - 1, "learned floor decays by 1 after learnDecay decisions of motion");
        for (int k = 0; k < 30; ++k) {  // repeated sustain stalls: bounded
            q = allocateForward(18, 0, q.left, q.right, 45, &mv, &st, 100);
            q = allocateForward(18, 0, q.left, q.right, 45, &stopped, &st, 100);
        }
        require(st.learned[0][0] == C.learnMax && st.learned[1][0] == C.learnMax, "learned floor bounded by learnMax");
        require(st.learned[0][1] == 0 && st.learned[1][1] == 0, "forward learning does not touch the reverse floors");
        tree2_motor::Command c; tree2_motor::Diagnostics d;
        tree1_embedded::Output o{}; o.mode = tree1_model::Action::STOP;
        require(tree2_motor::predict(o, 30, 30, nullptr, &st, c, &d) && st.learned[0][0] == 0 && st.noMotion == 0, "STOP clears the learned state");
        // Stopping on purpose (zero request) is not a stall.
        MotionState s2; q = allocateForward(18, 0, 25, 25, 45, &mv, &s2, 100);
        q = allocateForward(0, 0, 25, 25, 45, &mv, &s2, 100);
        q = allocateForward(18, 0, 0, 0, 45, &stopped, &s2, 100);
        require(s2.learned[0][0] == 0 && s2.learned[1][0] == 0, "an idle decision is not a sustain stall");
    }
    // 3. Reverse learning is separate (mirrored frame).
    {
        MotionState st; Feedback back; back.valid = true; back.left = -3; back.right = -3;
        Result q = allocateReverse(-18, 0, -25, -25, 35, &back, &st, 100);
        q = allocateReverse(-18, 0, q.left, q.right, 35, &stopped, &st, 100);
        require(st.learned[0][1] == C.learnStep && st.learned[0][0] == 0, "reverse sustain stall learned on the reverse floor only");
    }
    // 4. Synchronised spin: right wheel turns, left stalled although driven.
    {
        MotionState st; Feedback half; half.valid = true; half.left = 0; half.right = 4;
        const Result q = allocateRotation(-35, 35, -26, 35, &half, &st, 100);
        require(q.synced && q.status == Status::Spin, "one-wheel spin detected");
        require(q.right == FORWARD_LIMITS.right.sustain && q.left <= -(REVERSE_LIMITS.left.start + C.stallStep),
                "turning wheel held at its minimum, stalled wheel boosted at once");
        Feedback both; both.valid = true; both.left = -4; both.right = 4;
        const Result u = allocateRotation(-35, 35, q.left, q.right, &both, &st, 100);
        require(!u.synced && u.status == Status::Unchanged && u.left == -35 && u.right == 35, "both turning: request kept");
        const Result n = allocateRotation(-35, 35, -26, 35, &half, &st, 100, FORWARD_LIMITS, REVERSE_LIMITS, NO_COMPENSATION);
        require(!n.synced, "no synchronisation without compensation");
    }
    // 5. Stall abort after abortDecisions decisions without any encoder motion.
    {
        MotionState st; std::int16_t l = 26, r = 27; bool aborted = false; int k = 0;
        for (; k < C.abortDecisions + 5 && !aborted; ++k) {
            const Result q = allocateForward(30, 0, l, r, 45, &stopped, &st, 100);
            aborted = q.abort; l = q.left; r = q.right;
        }
        require(aborted && k == C.wheelAbortDecisions, "wheel stall abort after wheelAbortDecisions driven decisions without motion");
        tree2_motor::Command c; tree2_motor::Diagnostics d; MotionState st2;
        tree1_embedded::Output o{}; o.mode = tree1_model::Action::ROTATE; o.delta_theta = 1.0;
        bool ok = true; int m = 0;
        for (; m < C.abortDecisions + 5 && ok; ++m) ok = tree2_motor::predict(o, 30, -30, &stopped, &st2, c, &d);
        require(!ok && d.stallAbort && c.left == 0 && c.right == 0, "predict refuses (safe stop) after a stall abort");
        // One wheel turning, its partner stalled beyond the bounded boost: abort instead of a one-wheel orbit.
        MotionState st4; Feedback half; half.valid = true; half.left = 0; half.right = 4;
        std::int16_t a4 = -26, b4 = 30; bool ab4 = false; int k4 = 0;
        for (; k4 < 40 && !ab4; ++k4) { const Result q = allocateRotation(-35, 35, a4, b4, &half, &st4, 100); ab4 = q.abort; a4 = q.left; b4 = q.right; }
        require(ab4 && k4 == C.wheelAbortDecisions && -a4 <= REVERSE_LIMITS.left.start + C.stallBoostMax, "one-wheel spin with an unrecoverable partner aborts, boost bounded");
        MotionState st3; Feedback mv; mv.valid = true; mv.left = 3; mv.right = 3;
        for (int j = 0; j < 2 * C.abortDecisions; ++j) require(!allocateForward(30, 0, 30, 30, 45, &mv, &st3, 100).abort, "wheels that move never trigger the abort");
    }
    // 6. Stateless calls (parity tests) are unaffected by compensation.
    for (int k = 0; k < 2000; ++k) {
        const double base = (k % 97) * 0.7, diff = ((k * 37) % 81) - 40.0;
        const std::int16_t pl = static_cast<std::int16_t>((k * 13) % 91 - 45), pr = static_cast<std::int16_t>((k * 29) % 91 - 45);
        const Result a = allocateForward(base, diff, pl, pr, 45, &stopped, nullptr, 100, true);
        const Result b = allocateForward(base, diff, pl, pr, 45, &stopped, nullptr, 100, true, NO_COMPENSATION);
        require(a.left == b.left && a.right == b.right && a.status == b.status, "stateless result independent of compensation");
    }
}

void sweep() {
    // Grid over angle, distance and previous commands: no forward wheel is ever left
    // strictly inside (0, minimum), never reversed, never with inverted turn sense,
    // and the pre-compensation values equal the original formula.
    long cases = 0;
    for (int tenth = -890; tenth <= 890; tenth += 7) {
        for (const double distance : {0.002, 0.006, 0.01, 0.015, 0.02, 0.2}) {
            for (const int prev : {-45, 0, 23, 40}) {
                const double angle = tenth / 10.0 * kPi / 180;
                tree2_motor::Command c; tree2_motor::Diagnostics d;
                require(tree2_motor::predict(forward(angle, distance), prev, prev, nullptr, nullptr, c, &d), "grid accepted");
                const float a = static_cast<float>(angle);
                const float diff = tree2_measured::predict(a, 1, prev, prev);
                double base = tree2_motor::FORWARD_PWM * std::fmax(0.0, std::fmin(1.0, std::cos(angle))) *
                              std::fmin(1.0, distance / 0.02) * tree2_measured::forwardSpeedScale(a, diff);
                require(d.preLeft == std::lround(base - diff / 2) && d.preRight == std::lround(base + diff / 2),
                        "pre-compensation equals measured-forward-v1");
                for (int w = 0; w < 2; ++w) {
                    const int v = w ? c.right : c.left, m = w ? d.feasibility.minRight : d.feasibility.minLeft;
                    require(v == 0 || std::abs(v) >= m, "no wheel inside its dead zone");
                    if (d.feasibility.status != Status::Spin && d.feasibility.status != Status::Unchanged)
                        require(v >= 0, "only SPIN or a feasible request drives a wheel backwards in FORWARD");
                }
                const int req = d.preRight - d.preLeft, out = c.right - c.left;
                require(req == 0 || req * out > 0, "turn direction never inverted");
                require((c.left + c.right) / 2.0 <= std::fmax(tree2_motor::FORWARD_PWM * std::fmin(1.0, distance / 0.02), 27.0) + 0.5,
                        "average PWM never above the straight request or the creep minimum");
                ++cases;
            }
        }
    }
    require(cases > 5000, "grid size");
}

// Real-vehicle feedback round (experiments/real_vehicle_feedback_control_v2): the two
// ground failures of 2026-11-30 (firmware 04a9f5a4a, stampc3_pwm45).
void realVehicleFeedback() {
    const Compensation& C = DEPLOYED_COMPENSATION;
    require(C.movingCounts == 2 && C.pivotFallbackDecisions == 2 && C.pivotFallbackHold == 10 &&
            C.compCeiling == 45, "deployed real-vehicle feedback parameters");
    Compensation previousRound = C;
    previousRound.movingCounts = 1; previousRound.pivotFallbackDecisions = 0; previousRound.compCeiling = 0;
    // Scenario A: ROTATE 35/-35 from rest, both wheels stalled; after 6 decisions the right
    // wheel shows a single count (-1) of jitter. Previous round: the right boost is cleared
    // and the synchronised-spin rule caps the right wheel to its sustain floor (-25).
    for (int variant = 0; variant < 2; ++variant) {
        const Compensation& comp = variant == 0 ? previousRound : C;
        MotionState st; Feedback fb; fb.valid = true;
        std::int16_t pl = 0, pr = 0; Result r;
        for (int k = 0; k < 7; ++k) {
            fb.left = 0; fb.right = k == 6 ? -1 : 0;
            r = allocateRotation(35, -35, pl, pr, k ? &fb : nullptr, &st, 100, FORWARD_LIMITS, REVERSE_LIMITS, comp);
            pl = r.left; pr = r.right;
        }
        if (variant == 0) {
            require(r.movingRight && r.synced && r.right == -25, "previous round: 1-count jitter capped the stalled right wheel to -25");
        } else {
            require(!r.movingRight && !r.synced && r.right <= -37, "1-count jitter is not motion: right wheel keeps its boosted command");
            require(st.boost[1] > 0, "1-count jitter does not clear the boost");
        }
    }
    // Moving wheel (>= 2 counts) still clears the boost.
    {
        MotionState st; Feedback fb; fb.valid = true; std::int16_t pl = 0, pr = 0; Result r;
        for (int k = 0; k < 5; ++k) { r = allocateRotation(35, -35, pl, pr, k ? &fb : nullptr, &st, 100, FORWARD_LIMITS, REVERSE_LIMITS, C); pl = r.left; pr = r.right; }
        require(st.boost[0] > 0, "stalled rotation builds a boost");
        fb.left = 2; fb.right = -2;
        r = allocateRotation(35, -35, pl, pr, &fb, &st, 100, FORWARD_LIMITS, REVERSE_LIMITS, C);
        require(r.movingLeft && r.movingRight && st.boost[0] == 0 && st.boost[1] == 0, "2 counts prove motion and clear the boost");
    }
    // Scenario B: FORWARD corner, base 11.2, difference 18.6 (Tree 2 at the 180 mm square corner).
    {
        MotionState st; Feedback fb; fb.valid = true; fb.left = 0; fb.right = 0;
        std::int16_t pl = 29, pr = 26; Result r;
        r = allocateForward(11.2, 18.6, pl, pr, 27.9, &fb, &st, 100, true, C);
        require(r.status == Status::Pivot && r.left == 0 && r.right >= 25, "corner request pivots on the left wheel");
        require(st.infeasible == 1, "pivot counts as curvature-infeasible");
        pl = r.left; pr = r.right;
        r = allocateForward(11.2, 18.6, pl, pr, 27.9, &fb, &st, 100, true, C);
        require(r.status == Status::Pivot && st.pivotStall == 1, "first stalled pivot decision");
        pl = r.left; pr = r.right;
        r = allocateForward(11.2, 18.6, pl, pr, 27.9, &fb, &st, 100, true, C);
        require(r.status == Status::LiftFallback, "outer wheel still for 2 decisions: two-wheel LIFT fallback");
        require(r.left >= r.minLeft && r.right >= r.minRight && r.left > 0 && r.right > r.left,
                "fallback drives both wheels forward, right faster (left turn kept)");
        require(r.left <= 45 && r.right <= 45, "fallback respects the compensation ceiling");
        require(st.infeasible == 3, "fallback still reported as curvature-infeasible");
        int fallback = 1;
        for (int k = 0; k < 20; ++k) {
            pl = r.left; pr = r.right; fb.left = 4; fb.right = 6;  // the fallback arc moves
            r = allocateForward(11.2, 18.6, pl, pr, 27.9, &fb, &st, 100, true, C);
            if (r.status == Status::LiftFallback) ++fallback; else break;
        }
        require(fallback == C.pivotFallbackHold, "fallback held for pivotFallbackHold decisions");
        require(r.status == Status::Pivot || r.status == Status::Lifted, "after the hold the normal allocation resumes");
        // A feasible request resets the infeasible counter.
        r = allocateForward(40, 2, r.left, r.right, 45, &fb, &st, 100, true, C);
        require(st.infeasible == 0 && st.pivotStall == 0 && st.pivotHold == 0, "feasible decision clears the infeasible report");
        // A rotation also clears it.
        st.infeasible = 9;
        allocateRotation(35, -35, 0, 0, nullptr, &st, 100, FORWARD_LIMITS, REVERSE_LIMITS, C);
        require(st.infeasible == 0, "rotation clears the infeasible report");
    }
    // Pivot whose outer wheel moves never falls back.
    {
        MotionState st; Feedback fb; fb.valid = true; std::int16_t pl = 29, pr = 26; Result r;
        for (int k = 0; k < 15; ++k) {
            fb.left = 0; fb.right = k ? 5 : 0;
            r = allocateForward(11.2, 18.6, pl, pr, 27.9, &fb, &st, 100, true, C);
            require(r.status == Status::Pivot, "moving pivot is kept");
            pl = r.left; pr = r.right;
        }
        require(st.infeasible == 15, "persistent pivot is reported");
    }
    // Compensation ceiling: the boosted minimum never exceeds max(|nominal|, 45).
    {
        MotionState st; st.learned[1][0] = 10; st.boost[1] = 12; st.stalled[1] = 5;
        Feedback fb; fb.valid = true; fb.left = 3; fb.right = 0;
        Result r = allocateRotation(35, 35, 35, 35, &fb, &st, 100, FORWARD_LIMITS, REVERSE_LIMITS, C);
        require(r.right == 45, "rotation floor 27+10+12 capped at the 45 PWM ceiling");
        MotionState st2; st2.learned[1][0] = 10; st2.boost[1] = 12; st2.stalled[1] = 5;
        Result r2 = allocateRotation(35, 35, 35, 35, &fb, &st2, 100, FORWARD_LIMITS, REVERSE_LIMITS, previousRound);
        require(r2.right > 45, "without the ceiling the same state exceeds 45");
        MotionState st3; st3.learned[1][0] = 10; st3.boost[1] = 12; st3.stalled[1] = 5;
        Result r3 = allocateRotation(60, 60, 60, 60, &fb, &st3, 100, FORWARD_LIMITS, REVERSE_LIMITS, C);
        require(r3.right == 60, "ceiling never reduces a nominal Tree 2 command");
    }
}
}  // namespace
#endif

int main() {
#if !TREE2_MOTOR_FEASIBILITY || TREE2_USE_LEGACY
    std::puts("SKIP: feasibility layer disabled in this build");
    return 0;
#else
    physicalStallInputs(); anomalyTable(); feasibleRequestsUntouched(); startVersusSustain();
    stallRecovery(); nearGoal(); adapterBranches(); reverseAndSpin(); deadZoneCompensation();
    sweep(); realVehicleFeedback();
    std::printf("PASS: %d Tree2 feasibility checks\n", checks);
    return 0;
#endif
}
