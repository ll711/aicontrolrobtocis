// Unit tests for the Tree 1 heading-feedback supervisor and the Tree 1 speed
// demand consumed by the Tree 2 adapter. Desktop only; no Arduino APIs.
#include "Tree1PathController.h"
#include "Tree2MotorController.h"
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
int checks = 0;
void require(bool ok, const char* what) {
    ++checks;
    if (!ok) { std::printf("FAIL: %s\n", what); std::exit(1); }
}
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
using tree1_model::Action;
using tree1_embedded::HeadingFeedbackConfig;
using tree1_embedded::Output;
using tree1_embedded::Point;
using tree1_embedded::Pose;
using tree1_embedded::Supervisor;
using tree1_embedded::Tree1PathController;

// Fixed reference parameters, independent of the deployed macros.
HeadingFeedbackConfig reference() {
    HeadingFeedbackConfig c;
    c.gate_deg = 40; c.exit_deg = 8; c.exit_rate_deg_s = 30; c.hysteresis = true;
    c.predict_s = 0.08; c.max_rotate_decisions = 100;
    c.corner_preview_m = 0.04; c.corner_min_scale = 0.6;
    c.lookahead_time_s = 0.15; c.lookahead_max_m = 0.04;
    return c;
}

const Point kStraight[]{{0, 0}, {0.3, 0}};

// yaw_deg is the CCW odometry yaw; on a +x route the clockwise error equals yaw.
Output at(Tree1PathController& p, double yaw_deg, unsigned long t, double x = 0, double y = 0) {
    Output o;
    require(p.stepAt({x, y, yaw_deg * kDeg}, t, o), "step accepted");
    return o;
}

void gateAndHysteresis() {
    static Tree1PathController p;
    require(p.loadPath(kStraight, 2), "straight loads");
    p.setHeadingFeedback(reference());
    Output o = at(p, 60, 0);
    require(o.mode == Action::ROTATE && o.supervisor == Supervisor::Gate, "60 deg FORWARD request is gated to ROTATE");
    require(o.delta_theta > 0 && !o.heading_rate_valid, "first decision: clockwise request, no rate yet");
    // Rotate clockwise at 60 deg/s (3 deg per 50 ms decision).
    double yaw = 60; unsigned long t = 0;
    bool saw_hold = false;
    while (yaw > 12) {
        yaw -= 3; t += 50;
        o = at(p, yaw, t);
        require(o.heading_rate_valid && std::abs(o.heading_rate_cw - 60 * kDeg) < 1e-6, "60 deg/s heading rate measured");
        require(o.mode == Action::ROTATE, "rotation held above the exit band");
        if (yaw < 40) saw_hold = saw_hold || o.supervisor == Supervisor::Hold;
    }
    require(saw_hold, "below the gate the rotation is held by hysteresis");
    // e = 9 deg, rate 60 deg/s -> predicted 9 - 4.8 = 4.2 deg: coast, not yet settled (rate > 30).
    yaw = 9; t += 50;
    o = at(p, yaw, t);
    require(o.mode == Action::ROTATE && o.supervisor == Supervisor::Coast && o.delta_theta == 0,
            "predicted error inside the band: zero rotation request (coast)");
    require(std::abs(o.predicted_delta - (9 - 60 * 0.08) * kDeg) < 1e-9, "predicted error = e - rate * tau");
    // Coasting slows to 20 deg/s: settled -> the tree's FORWARD resumes.
    yaw = 8; t += 50;
    o = at(p, yaw, t);
    require(o.mode == Action::FORWARD && o.supervisor == Supervisor::Settled, "settled rotation returns to FORWARD");
    yaw = 7.5; t += 50;
    o = at(p, yaw, t);
    require(o.mode == Action::FORWARD && o.supervisor == Supervisor::None, "no hold after settling");
}

void overshootPrediction() {
    static Tree1PathController p;
    require(p.loadPath(kStraight, 2), "straight loads");
    p.setHeadingFeedback(reference());
    unsigned long t = 0;
    for (double yaw : {60.0, 52.0, 44.0, 36.0, 28.0, 20.0}) { at(p, yaw, t); t += 50; }
    // 20 -> 12 deg in 50 ms = 160 deg/s: predicted 12 - 12.8 = -0.8 deg -> sign flip -> coast.
    const Output o = at(p, 12, t);
    require(o.mode == Action::ROTATE && o.delta_theta == 0 && o.supervisor == Supervisor::Coast,
            "a predicted overshoot stops the rotation request");
    require(o.predicted_delta < 0, "prediction crosses the target");
}

void invalidTiming() {
    static Tree1PathController p;
    require(p.loadPath(kStraight, 2), "straight loads");
    p.setHeadingFeedback(reference());
    at(p, 60, 1000);
    Output o = at(p, 45, 1050);
    require(o.heading_rate_valid && o.mode == Action::ROTATE, "300 deg/s over 50 ms is a valid rate sample");
    // A 500 ms gap (> 3 x nominal) invalidates the rate; settling then uses the error alone.
    o = at(p, 6, 1550);
    require(!o.heading_rate_valid && o.heading_rate_cw == 0, "irregular interval: rate marked invalid");
    require(o.mode == Action::FORWARD && o.supervisor == Supervisor::Settled, "invalid rate: settle on the error band only");
    // Implausible rate (> 10 rad/s) is rejected as well.
    static Tree1PathController q;
    require(q.loadPath(kStraight, 2), "straight loads");
    q.setHeadingFeedback(reference());
    at(q, 0, 0);
    o = at(q, 35, 50);  // 700 deg/s
    require(!o.heading_rate_valid, "heading jump above the plausibility cap is rejected");
    // Clock wrap-around: 20 ms before ULONG_MAX to 30 ms after -> 50 ms.
    static Tree1PathController w;
    require(w.loadPath(kStraight, 2), "straight loads");
    w.setHeadingFeedback(reference());
    at(w, 20, ULONG_MAX - 19);
    o = at(w, 17, 30);
    require(o.heading_rate_valid && std::abs(o.heading_rate_cw - 60 * kDeg) < 1e-6, "millisecond clock wrap handled");
    // step() without a clock assumes the nominal period.
    static Tree1PathController n;
    require(n.loadPath(kStraight, 2), "straight loads");
    n.setHeadingFeedback(reference());
    require(n.step({0, 0, 20 * kDeg}, o) && n.step({0, 0, 17 * kDeg}, o), "untimed steps accepted");
    require(o.heading_rate_valid && std::abs(o.heading_rate_cw - 60 * kDeg) < 1e-6, "untimed step uses the nominal 50 ms");
}

void safetyRelease() {
    static Tree1PathController p;
    require(p.loadPath(kStraight, 2), "straight loads");
    HeadingFeedbackConfig c = reference();
    c.max_rotate_decisions = 3;
    p.setHeadingFeedback(c);
    unsigned long t = 0;
    Output o = at(p, 60, t);
    // The cap counts every held decision, including the one that started the rotation.
    for (int i = 0; i < 2; ++i) { t += 50; o = at(p, 20, t); }  // stuck at 20 deg (e.g. stalled)
    require(o.mode == Action::ROTATE, "held for the permitted decisions");
    t += 50; o = at(p, 20, t);
    require(o.supervisor == Supervisor::Released && o.mode == Action::FORWARD, "held rotation released to the tree");
}

void stopPriorityAndNearGoal() {
    static Tree1PathController p;
    require(p.loadPath(kStraight, 2), "straight loads");
    p.setHeadingFeedback(reference());
    Output o = at(p, 60, 0, 0.299, 0);
    require(o.terminal && o.mode == Action::STOP && o.supervisor == Supervisor::None,
            "geometric endpoint STOP is never overridden");
    p.reset();
    o = at(p, 60, 0, 0.285, 0);  // 15 mm from the end: target is the endpoint
    require(o.supervisor == Supervisor::None, "supervisor inactive within near_goal of the endpoint");
}

void reverseRoute() {
    static Tree1PathController p;
    const Point back[]{{0, 0}, {-0.3, 0}};
    require(p.loadPath(back, 2), "reverse route loads");
    p.setHeadingFeedback(reference());
    Output o = at(p, 0, 0);
    require(o.mode == Action::REVERSE && o.speed_scale == 1.0, "straight reverse route backs up at full demand");
    p.reset();
    o = at(p, 60, 0);
    require(o.mode == Action::ROTATE && o.supervisor == Supervisor::Gate, "reverse route with 60 deg error rotates first");
    unsigned long t = 0; double yaw = 60;
    while (o.mode == Action::ROTATE && t < 6000) { yaw -= 1; t += 50; o = at(p, yaw, t); }  // 20 deg/s
    require(o.mode == Action::REVERSE, "after settling the reverse route resumes REVERSE, not FORWARD");
}

void cornerSpeedAndLookahead() {
    static Tree1PathController p;
    const Point corner[]{{0, 0}, {0.1, 0}, {0.1, 0.1}};
    require(p.loadPath(corner, 3), "corner loads");
    p.setHeadingFeedback(reference());
    Output o = at(p, 0, 0, 0.02, 0);
    require(o.mode == Action::FORWARD && std::abs(o.speed_scale - 1.0) < 1e-12, "straight ahead: full speed demand");
    p.reset();
    o = at(p, 0, 0, 0.07, 0);
    require(std::abs(o.speed_scale - 0.6) < 1e-9, "90 deg corner within 40 mm: minimum speed demand");
    // Speed-adaptive lookahead on the straight route.
    static Tree1PathController s;
    require(s.loadPath(kStraight, 2), "straight loads");
    s.setHeadingFeedback(reference());
    at(s, 0, 0, 0.0, 0);
    o = at(s, 0, 50, 0.015, 0);  // 300 mm/s -> 45 mm, capped at 40 mm
    require(std::abs(o.lookahead_m - 0.04) < 1e-12 && o.geometry.target_index == o.geometry.progress_index + 40,
            "fast travel: lookahead capped at 40 mm");
    o = at(s, 0, 100, 0.017, 0);  // 40 mm/s -> 6 mm, floored at 20 mm
    require(std::abs(o.lookahead_m - 0.02) < 1e-12, "slow travel: trained 20 mm lookahead");
}

void latchedTarget() {
    // Hairpin: the fold-back extension switches target when the robot crosses a
    // 10 mm distance threshold. Find two nearby poses with the same progress
    // where the unlatched selection differs.
    const Point hairpin[]{{0, 0}, {0.1, 0}, {0.1, 0.01}, {0, 0.01}};
    double found_x = -1, y1 = 0, y2 = 0;
    std::size_t t1 = 0, t2 = 0;
    for (double x = 0.080; x < 0.0995 && found_x < 0; x += 0.0005) {
        for (double y = -0.004; y < 0.004 && found_x < 0; y += 0.0005) {
            static Tree1PathController a, b;
            require(a.loadPath(hairpin, 4) && b.loadPath(hairpin, 4), "hairpin loads");
            a.setHeadingFeedback(HeadingFeedbackConfig::off());
            b.setHeadingFeedback(HeadingFeedbackConfig::off());
            Output oa, ob;
            require(a.step({x, y, 0}, oa) && b.step({x, y + 0.0005, 0}, ob), "scan steps");
            if (oa.geometry.progress_index == ob.geometry.progress_index &&
                oa.geometry.target_index != ob.geometry.target_index) {
                found_x = x; y1 = y; y2 = y + 0.0005;
                t1 = oa.geometry.target_index; t2 = ob.geometry.target_index;
            }
        }
    }
    require(found_x >= 0 && t1 != t2, "a fold-back target switch exists near the hairpin");
    static Tree1PathController p;
    require(p.loadPath(hairpin, 4), "hairpin loads");
    p.setHeadingFeedback(reference());
    Output o = at(p, 120, 0, found_x, y1);  // large error: gate -> held rotation
    require(o.mode == Action::ROTATE && o.geometry.target_index == t1, "rotation starts towards the first target");
    const std::size_t progress = o.geometry.progress_index;
    o = at(p, 118, 50, found_x, y2);         // 0.5 mm shift while turning on the spot
    require(o.geometry.progress_index == progress && o.geometry.target_index >= t1 &&
            (t2 > t1 || o.geometry.target_index == t1),
            "held rotation: the committed target never moves back across the fold-back threshold");

    // The commitment does not depend on the rotation: after settling, and while
    // progress is unchanged, the target still cannot move back along the route.
    static Tree1PathController q;
    require(q.loadPath(hairpin, 4), "hairpin loads");
    q.setHeadingFeedback(reference());
    o = at(q, 0, 0, found_x, y1);
    const double yaw60 = -(o.target_heading_cw / kDeg) - 60;
    q.reset();
    o = at(q, yaw60, 0, found_x, y1);
    require(o.mode == Action::ROTATE && o.geometry.target_index == t1, "60 deg error to t1 is gated");
    HeadingFeedbackConfig wide = reference();
    wide.exit_deg = 179; wide.exit_rate_deg_s = 0;  // force the held rotation to settle next decision
    q.setHeadingFeedback(wide);
    o = at(q, yaw60, 50, found_x, y2);
    // (Here t2 > t1, so the target may move forward to t2 and the turn continues.)
    require(o.geometry.target_index >= t1 &&
            o.geometry.progress_index == progress, "unchanged progress after the hold: target not behind t1");
    const std::size_t settled_target = o.geometry.target_index;
    o = at(q, yaw60, 100, found_x, y1);
    require(o.geometry.target_index >= settled_target, "target index is monotone while progress is unchanged");
    o = at(q, yaw60, 150, found_x + 0.006, y2);
    require(o.geometry.progress_index > progress, "progress advanced");
    static Tree1PathController fresh;
    require(fresh.loadPath(hairpin, 4), "hairpin loads");
    fresh.setHeadingFeedback(HeadingFeedbackConfig::off());
    Output ref;
    require(fresh.step({found_x + 0.006, y2, yaw60 * kDeg}, ref), "reference step");
    require(o.geometry.target_index >= ref.geometry.target_index,
            "after progress advances the target is never behind the unsupervised selection");

    // Driving onto the committed point extends the preview instead of closing onto the
    // robot, so the tree's near-target STOP leaf (<= 7 mm) cannot end the route early.
    static Tree1PathController r2;
    require(r2.loadPath(hairpin, 4), "hairpin loads");
    r2.setHeadingFeedback(reference());
    o = at(r2, yaw60, 0, found_x, y1);
    require(o.mode == Action::ROTATE && o.geometry.target_index == t1, "hold commits t1");
    const Point tp = o.geometry.target;
    o = at(r2, yaw60, 50, tp.x - 0.002, tp.y);
    require(!o.terminal && o.mode != Action::STOP && o.geometry.target_index > t1 &&
            std::hypot(o.geometry.target.x - (tp.x - 0.002), o.geometry.target.y - tp.y) >= 0.01,
            "2 mm from the committed point: preview extended (>= 10 mm), no premature STOP");
}


void settleResidual() {
    // Held rotation that has nearly stopped 12 deg short: residual band 15 settles it.
    for (int band : {0, 15}) {
        static Tree1PathController p;
        require(p.loadPath(kStraight, 2), "straight loads");
        HeadingFeedbackConfig c = reference(); c.settle_residual_deg = band;
        p.setHeadingFeedback(c);
        Output o = at(p, 60, 0);
        require(o.mode == Action::ROTATE && o.supervisor == Supervisor::Gate, "60 deg error gated");
        o = at(p, 12.5, 50);   // fast turn: rate too high to settle
        require(o.mode == Action::ROTATE, "still turning");
        o = at(p, 12, 100);    // 10 deg/s: nearly stopped, 12 deg error
        if (band == 0) o = at(p, 12, 150);   // stopped
        if (band == 0) require(o.mode == Action::ROTATE, "without the band the hold continues (floor pulses)");
        else require(o.mode == Action::FORWARD && o.supervisor == Supervisor::Settled, "nearly stopped within 15 deg: settled to FORWARD");
    }
    static Tree1PathController q;
    require(q.loadPath(kStraight, 2), "straight loads");
    HeadingFeedbackConfig c = reference(); c.settle_residual_deg = 15;
    q.setHeadingFeedback(c);
    Output o = at(q, 60, 0); o = at(q, 20, 50); o = at(q, 20, 100); o = at(q, 20, 150);
    require(o.mode == Action::ROTATE, "20 deg (outside the band) keeps rotating");
}

void endApproachDemand() {
    static Tree1PathController p;
    require(p.loadPath(kStraight, 2), "straight loads");
    HeadingFeedbackConfig c = reference();
    c.end_zone_m = 0.08; c.end_min_scale = 0.35;
    p.setHeadingFeedback(c);
    Output o = at(p, 0, 0, 0.100, 0);
    require(o.mode == Action::FORWARD && std::abs(o.speed_scale - 1.0) < 1e-12, "200 mm from the end: full demand");
    p.reset();
    o = at(p, 0, 0, 0.260, 0);
    require(o.mode == Action::FORWARD && std::abs(o.speed_scale - 0.5) < 1e-9, "40 mm from the end: demand 40/80");
    p.reset();
    o = at(p, 0, 0, 0.285, 0);
    require(o.mode == Action::FORWARD && std::abs(o.speed_scale - 0.35) < 1e-9, "15 mm from the end: demand floor 0.35");
    static Tree1PathController q;
    require(q.loadPath(kStraight, 2), "straight loads");
    q.setHeadingFeedback(HeadingFeedbackConfig::off());
    o = at(q, 0, 0, 0.285, 0);
    require(std::abs(o.speed_scale - 1.0) < 1e-12, "feedback off: no endpoint demand");
}

void finalApproachWatchdog() {
    static Tree1PathController p;
    require(p.loadPath(kStraight, 2), "straight loads");
    HeadingFeedbackConfig c = reference();
    c.final_max_decisions = 5;
    p.setHeadingFeedback(c);
    Output o;
    unsigned long t = 0;
    for (int i = 0; i < 5; ++i, t += 50) {
        o = at(p, 120, t, 0.290, 0.012);  // 15.6 mm from the end, facing away: cannot finish
        require(o.mode != Action::STOP, "inside the final approach the watchdog waits");
    }
    o = at(p, 120, t, 0.290, 0.012);
    require(o.mode == Action::STOP && !o.terminal && o.supervisor == Supervisor::FinalTimeout,
            "sixth unfinished final-approach decision: safe non-terminal STOP");
    p.reset();
    o = at(p, 120, 0, 0.290, 0.012);
    require(o.mode != Action::STOP, "reset clears the watchdog");
    static Tree1PathController q;
    require(q.loadPath(kStraight, 2), "straight loads");
    q.setHeadingFeedback(HeadingFeedbackConfig::off());
    for (int i = 0; i < 300; ++i) o = at(q, 120, 50ul * i, 0.290, 0.012);
    require(o.mode != Action::STOP, "feedback off: no watchdog");
}

void offIsNeutral() {
    static Tree1PathController p;
    require(p.loadPath(kStraight, 2), "straight loads");
    p.setHeadingFeedback(HeadingFeedbackConfig::off());
    const Output o = at(p, 60, 0);
    require(o.mode == Action::FORWARD && o.supervisor == Supervisor::None && o.speed_scale == 1.0 &&
            o.lookahead_m == 0.02, "off(): the tree's FORWARD, unit demand, trained lookahead");
}

void tree2SpeedDemand() {
    Output o;
    o.mode = Action::FORWARD;
    o.geometry.features[7] = o.geometry.features[8] = 1;
    tree2_motor::Command full, half;
    tree2_motor::Diagnostics df, dh;
    require(tree2_motor::predict(o, 0, 0, nullptr, nullptr, full, &df), "unit demand accepted");
    o.speed_scale = 0.5;
    require(tree2_motor::predict(o, 0, 0, nullptr, nullptr, half, &dh), "half demand accepted");
    require(std::abs(dh.base - 0.5 * df.base) < 1e-12 && dh.demandScale == 0.5, "Tree 2 base scales with the Tree 1 demand");
    o.speed_scale = NAN;
    require(!tree2_motor::predict(o, 0, 0, nullptr, nullptr, half, &dh), "non-finite demand is rejected");
    o.speed_scale = 3.0;
    require(tree2_motor::predict(o, 0, 0, nullptr, nullptr, half, &dh) && dh.demandScale == 1.0, "demand clamped to 1");
}

// Tree 2 -> Tree 1 feasibility feedback (real-vehicle feedback round). Scenario B on the
// ground: FORWARD with a heading error below the 40 deg gate, Tree 2 pivoting without
// motion, robot stationary.
HeadingFeedbackConfig feasibilityConfig(unsigned decisions) {
    HeadingFeedbackConfig c = reference();
    c.settle_residual_deg = 15;
    c.feas_decisions = decisions; c.feas_speed_mps = 0.010; c.feas_slow_decisions = 4;
    c.feas_min_hold = 4; c.feas_cooldown = 20;
    return c;
}

void feasibilityFeedback() {
    const double x = 0.05, yaw = -12;  // 12 deg heading error, inside the 15 deg residual band
    // Disabled, or report below the threshold: FORWARD is kept (gate unchanged).
    for (unsigned report : {0u, 5u}) {
        static Tree1PathController p;
        require(p.loadPath(kStraight, 2), "straight loads");
        p.setHeadingFeedback(feasibilityConfig(6));
        for (unsigned long k = 0; k < 30; ++k) {
            p.setMotionReport(report);
            Output o = at(p, yaw, 50 * k, x);
            require(o.mode == Action::FORWARD && o.supervisor != Supervisor::Feasibility, "no feasibility rotation below the report threshold");
        }
    }
    {
        static Tree1PathController p;
        require(p.loadPath(kStraight, 2), "straight loads");
        p.setHeadingFeedback(feasibilityConfig(0));
        for (unsigned long k = 0; k < 30; ++k) {
            p.setMotionReport(100);
            require(at(p, yaw, 50 * k, x).mode == Action::FORWARD, "feas_decisions 0 disables the feedback");
        }
    }
    // Enabled: rotation after 4 slow decisions (the first decision has no speed yet).
    static Tree1PathController p;
    require(p.loadPath(kStraight, 2), "straight loads");
    p.setHeadingFeedback(feasibilityConfig(6));
    unsigned long t = 0;
    Output o;
    int k = 0;
    for (; k < 10; ++k, t += 50) {
        p.setMotionReport(6);
        o = at(p, yaw, t, x);
        if (o.mode == Action::ROTATE) break;
    }
    require(k == 4 && o.supervisor == Supervisor::Feasibility && o.feasibility_rotation,
            "stationary + 6 infeasible decisions: supervised rotation on the 5th decision");
    require(o.delta_theta != 0 && (o.delta_theta > 0) == (o.predicted_delta > 0), "rotation towards the target heading");
    // Minimum hold: 12 deg is inside the 15 deg residual band, but the rotation is held.
    int held = 0;
    for (; held < 10; ++held) {
        t += 50; p.setMotionReport(0);
        o = at(p, yaw, t, x);
        if (o.mode != Action::ROTATE) break;
    }
    // The triggering decision counts as the first of the 4 held decisions.
    require(held == 3 && o.mode == Action::FORWARD && o.supervisor == Supervisor::Settled,
            "residual settle suppressed for the 4-decision minimum hold, then settled");
    require(o.feasibility_cooldown == 20, "cooldown armed after the feasibility rotation");
    // Cooldown: no re-trigger for 20 decisions although Tree 2 reports infeasible again.
    int quiet = 0;
    for (; quiet < 40; ++quiet) {
        t += 50; p.setMotionReport(50);
        o = at(p, yaw, t, x);
        if (o.mode == Action::ROTATE) break;
    }
    // The settling decision is the first of the 20 decisions without re-trigger.
    require(quiet == 19 && o.supervisor == Supervisor::Feasibility, "re-trigger only after the 20-decision cooldown");
    // A moving robot never triggers it.
    static Tree1PathController q;
    require(q.loadPath(kStraight, 2), "straight loads");
    q.setHeadingFeedback(feasibilityConfig(6));
    for (int j = 0; j < 30; ++j) {
        q.setMotionReport(50);
        o = at(q, yaw, 50 * j, 0.02 + 0.001 * j);  // 20 mm/s
        require(o.mode == Action::FORWARD, "moving robot keeps FORWARD");
    }
    // Inside the exit band: no rotation (nothing to correct).
    static Tree1PathController r;
    require(r.loadPath(kStraight, 2), "straight loads");
    r.setHeadingFeedback(feasibilityConfig(6));
    for (int j = 0; j < 30; ++j) {
        r.setMotionReport(50);
        require(at(r, -5, 50 * j, x).mode == Action::FORWARD, "|error| inside the exit band keeps FORWARD");
    }
    // Final approach (near the goal): excluded.
    static Tree1PathController g;
    require(g.loadPath(kStraight, 2), "straight loads");
    g.setHeadingFeedback(feasibilityConfig(6));
    for (int j = 0; j < 30; ++j) {
        g.setMotionReport(50);
        require(at(g, yaw, 50 * j, 0.285).supervisor != Supervisor::Feasibility, "final approach excluded");
    }
}
}  // namespace

int main() {
#if !TREE1_KEEP_ROUTE_DIRECTION
    // Rollback builds (no direction lock, no fold-back preview) cannot enable the supervisor.
    std::printf("SKIP: heading-feedback supervisor requires the direction-lock build\n");
    return 0;
#endif
    gateAndHysteresis();
    overshootPrediction();
    invalidTiming();
    safetyRelease();
    stopPriorityAndNearGoal();
    reverseRoute();
    cornerSpeedAndLookahead();
    latchedTarget();
    settleResidual();
    endApproachDemand();
    finalApproachWatchdog();
    offIsNeutral();
    tree2SpeedDemand();
    feasibilityFeedback();
    std::printf("PASS: %d Tree 1 heading-feedback checks\n", checks);
    return 0;
}
