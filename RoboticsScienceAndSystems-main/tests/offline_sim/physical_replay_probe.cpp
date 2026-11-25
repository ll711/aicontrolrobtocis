// Replays a logged physical run through the real Tree1PathController and the
// measured Tree2 forward chain, with FORWARD_PWM / ROTATE limit as parameters
// (the tested firmware used values that differ from this repository). For
// P=45,Q=35 every row is cross-checked against the real tree2_motor::predict.
// Input on stdin: t_ms x_mm y_mm yaw_rad left_pwm right_pwm signal per line.
// Args: forwardPWM rotateLimit routeX0 routeY0 routeX1 routeY1 ... (mm)
#include "Tree1PathController.h"
#include "Tree2MotorController.h"
#include "Tree2ControlPolicy.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

static long rnd(double v) { v = v < -100 ? -100 : (v > 100 ? 100 : v); return std::lround(v); }

int main(int argc, char** argv) {
    const double P = std::atof(argv[1]), Q = std::atof(argv[2]);
    std::vector<tree1_embedded::Point> route;
    for (int i = 3; i + 1 < argc; i += 2) route.push_back({std::atof(argv[i]) / 1000, std::atof(argv[i + 1]) / 1000});
    static tree1_embedded::Tree1PathController tree1;
    if (!tree1.loadPath(route.data(), route.size())) { std::fprintf(stderr, "route\n"); return 1; }
    std::printf("t_ms,action,delta_theta_rad,delta_theta_deg,target_x_mm,target_y_mm,target_heading_ccw_deg,goal_mm,remaining_mm,progress,leaf_id,leaf_value,interpolated,envelope,difference,nominal,speed_scale,cos_scale,distance_scale,base,left_pred,right_pred,repo_predict_left,repo_predict_right\n");
    long t; double x, y, yaw; int l, r, sig; int prevL = 0, prevR = 0; bool started = false;
    const double pi = 3.14159265358979323846;
    while (std::scanf("%ld %lf %lf %lf %d %d %d", &t, &x, &y, &yaw, &l, &r, &sig) == 7) {
        if (!sig) { if (started) break; prevL = l; prevR = r; continue; }
        started = true;
        tree1_embedded::Output d;
        if (!tree1.step({x / 1000, y / 1000, yaw}, d)) { std::fprintf(stderr, "step\n"); return 2; }
        double a = std::fmod(d.delta_theta, 2 * pi); if (a <= -pi) a += 2 * pi; if (a > pi) a -= 2 * pi;
        const char* act = d.mode == tree1_model::Action::FORWARD ? "FORWARD" : d.mode == tree1_model::Action::ROTATE ? "ROTATE" : d.mode == tree1_model::Action::REVERSE ? "REVERSE" : "STOP";
        int leaf = -1; float lv = NAN, in = NAN, env = NAN, diff = NAN, nom = NAN, s = NAN; double c = NAN, ds = NAN, base = NAN; long L = 0, R = 0;
        if (d.mode == tree1_model::Action::ROTATE) {
            const double turn = std::max(-Q, std::min(Q, 45.0 * a)); L = rnd(turn); R = rnd(-turn);
        } else if (d.mode == tree1_model::Action::FORWARD) {
            const float af = static_cast<float>(a);
            leaf = static_cast<int>(tree2_measured::leafIndex(af)); lv = tree2_measured::LEAVES[leaf].difference;
            in = tree2_measured::interpolate(af); env = tree2_measured::GAIN * (std::abs(af) - tree2_measured::DEADBAND_RAD);
            diff = tree2_measured::predict(af, 1, prevL, prevR);
            nom = std::min(env, tree2_measured::TEACHER_TARGET_LIMIT); s = tree2_measured::forwardSpeedScale(af, diff);
            c = std::max(0.0, std::min(1.0, std::cos(a)));
            const double dist = std::max(d.geometry.features[7], d.geometry.features[8]);
            ds = std::max(0.0, std::min(1.0, dist / tree1::Config{}.lookahead_distance));
            base = P * c * ds * s;
            const double lim = 2 * (100 - std::abs(base)); const double dd = std::max(-lim, std::min(lim, static_cast<double>(diff)));
            L = rnd(base - dd / 2); R = rnd(base + dd / 2);
        }
        tree2_motor::Command repo{}; tree2_motor::predict(d, prevL, prevR, repo);
        if (P == 45 && Q == 35 && (repo.left != L || repo.right != R)) { std::fprintf(stderr, "MISMATCH t=%ld\n", t); return 3; }
        std::printf("%ld,%s,%.6f,%.3f,%.2f,%.2f,%.3f,%.3f,%.3f,%zu,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.6f,%.6f,%.6f,%.4f,%ld,%ld,%d,%d\n",
            t, act, a, a * 180 / pi, d.geometry.target.x * 1000, d.geometry.target.y * 1000, -d.target_heading_cw * 180 / pi,
            d.geometry.features[7] * 1000, d.geometry.features[8] * 1000, d.geometry.progress_index,
            leaf, lv, in, env, diff, nom, s, c, ds, base, L, R, repo.left, repo.right);
        prevL = l; prevR = r;  // firmware passes the last written command
    }
}
