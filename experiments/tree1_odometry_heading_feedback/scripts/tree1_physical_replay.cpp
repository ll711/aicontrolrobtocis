// Open-loop replay of a logged physical run through the real firmware Tree1 and
// Tree2 adapters (compile against the firmware version that produced the log).
// This is NOT a closed-loop test: poses come from the log, so the replay only
// reconstructs what the controller would have decided at each logged pose.
//
// stdin : t_ms x_mm y_mm yaw_rad left_pwm right_pwm enc_left enc_right signal
// args  : routeX0 routeY0 routeX1 routeY1 ... (mm)
// stdout: one CSV row per logged sample inside the first signal=1 run.
#include "Tree1PathController.h"
#include "Tree2MotorController.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

int main(int argc, char** argv) {
    std::vector<tree1_embedded::Point> route;
    for (int i = 1; i + 1 < argc; i += 2)
        route.push_back({std::atof(argv[i]) / 1000.0, std::atof(argv[i + 1]) / 1000.0});
    static tree1_embedded::Tree1PathController tree1;
    if (!tree1.loadPath(route.data(), route.size())) { std::fprintf(stderr, "route rejected\n"); return 1; }
    std::printf("t_ms,action,delta_theta_rad,target_heading_cw_rad,heading_cw_rad,target_x_mm,target_y_mm,"
                "goal_mm,remaining_mm,progress,target_index,terminal,pred_left,pred_right,feasibility,"
                "enc_dl,enc_dr\n");
    long t; double x, y, yaw; int l, r, sig; long el, er;
    long prevEl = 0, prevEr = 0; bool started = false, havePrevEnc = false;
    tree2_feasibility::MotionState state;
    while (std::scanf("%ld %lf %lf %lf %d %d %ld %ld %d", &t, &x, &y, &yaw, &l, &r, &el, &er, &sig) == 9) {
        if (!sig) {
            if (started) break;
            prevEl = el; prevEr = er; havePrevEnc = true;
            continue;
        }
        started = true;
        tree1_embedded::Output d;
        if (!tree1.step({x / 1000.0, y / 1000.0, yaw}, d)) { std::fprintf(stderr, "step failed\n"); return 2; }
        tree2_feasibility::Feedback fb;
        fb.valid = havePrevEnc;
        fb.left = havePrevEnc ? static_cast<int32_t>(el - prevEl) : 0;
        fb.right = havePrevEnc ? static_cast<int32_t>(er - prevEr) : 0;
        tree2_motor::Command c; tree2_motor::Diagnostics diag;
        const bool ok = tree2_motor::predict(d, static_cast<int16_t>(l), static_cast<int16_t>(r), &fb, &state, c, &diag);
        const char* act = d.mode == tree1_model::Action::FORWARD ? "FORWARD" :
                          d.mode == tree1_model::Action::ROTATE ? "ROTATE" :
                          d.mode == tree1_model::Action::REVERSE ? "REVERSE" : "STOP";
        std::printf("%ld,%s,%.9f,%.9f,%.9f,%.4f,%.4f,%.4f,%.4f,%zu,%zu,%d,%d,%d,%d,%ld,%ld\n", t, act,
                    d.delta_theta, d.target_heading_cw, d.geometry.heading_cw,
                    d.geometry.target.x * 1000, d.geometry.target.y * 1000,
                    d.geometry.features[7] * 1000, d.geometry.features[8] * 1000,
                    d.geometry.progress_index, d.geometry.target_index, d.terminal ? 1 : 0,
                    ok ? c.left : 0, ok ? c.right : 0, static_cast<int>(diag.feasibility.status),
                    static_cast<long>(fb.left), static_cast<long>(fb.right));
        prevEl = el; prevEr = er; havePrevEnc = true;
        if (d.mode == tree1_model::Action::STOP) state.reset();
    }
    return 0;
}
