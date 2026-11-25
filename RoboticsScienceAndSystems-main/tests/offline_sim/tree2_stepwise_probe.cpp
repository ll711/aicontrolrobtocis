// Stepwise recomputation of the deployed forward Tree2 motor chain, using the
// real firmware headers and the real tree2_motor::predict for the final value.
// Modes:
//   grid    : angle sweep, CSV of every intermediate quantity (distance scale 1)
//   match   : find (angle, distance scale) that reproduce given (L,R) commands
//   legacy  : same match against the archived legacy Tree2 (history = command)
#include "Tree1PathController.h"
#include "Tree2MotorController.h"
#include "Tree2ControlPolicy.h"
#include "Tree2Model.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

static tree1_embedded::Output forward(double angle, double distanceM) {
    tree1_embedded::Output o{};
    o.mode = tree1_model::Action::FORWARD;
    o.delta_theta = angle;
    o.geometry.features[7] = distanceM;  // goal
    o.geometry.features[8] = distanceM;  // remaining
    return o;
}

int main(int argc, char** argv) {
    const double pi = 3.14159265358979323846;
    const char* mode = argc > 1 ? argv[1] : "grid";
    if (!std::strcmp(mode, "grid")) {
        std::printf("angle_deg,turn,leaf_raw,interpolated,envelope,difference,nominal,speed_scale,cos_scale,distance_scale,base,left_float,right_float,left_cmd,right_cmd,predict_left,predict_right\n");
        for (int tenth = -900; tenth <= 900; tenth += 5) {
            if (tenth == 0) continue;
            const double deg = tenth / 10.0;
            const float a = static_cast<float>(deg * pi / 180.0);
            const auto leaf = tree2_measured::LEAVES[tree2_measured::leafIndex(a)].difference;
            const float interp = tree2_measured::interpolate(a);
            const float env = tree2_measured::GAIN * (std::abs(a) - tree2_measured::DEADBAND_RAD);
            const float diff = tree2_measured::predict(a, 1, 0, 0);
            const float nominal = std::min(env, tree2_measured::TEACHER_TARGET_LIMIT);
            const float s = tree2_measured::forwardSpeedScale(a, diff);
            const double c = std::max(0.0, std::min(1.0, std::cos(static_cast<double>(a))));
            const double base = 45.0 * c * 1.0 * s;
            const double lim = 2.0 * (100 - std::abs(base));
            const double d = std::max(-lim, std::min(lim, static_cast<double>(diff)));
            tree2_motor::Command cmd;
            tree2_motor::predict(forward(a, 0.05), 0, 0, cmd);
            std::printf("%.1f,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,1,%.6f,%.6f,%.6f,%ld,%ld,%d,%d\n",
                        deg, deg < 0 ? "left(ccw)" : "right(cw)", leaf, interp, env, diff, nominal, s, c, base,
                        base - d / 2, base + d / 2, std::lround(base - d / 2), std::lround(base + d / 2),
                        cmd.left, cmd.right);
        }
        return 0;
    }
    // match L R [L R ...]
    const bool legacy = !std::strcmp(mode, "legacy");
    std::printf("left,right,matches,angle_min_deg,angle_max_deg,distance_scale_min,distance_scale_max,example_angle_deg,example_distance_scale\n");
    for (int k = 2; k + 1 < argc; k += 2) {
        const int L = std::atoi(argv[k]), R = std::atoi(argv[k + 1]);
        long n = 0; double amin = 1e9, amax = -1e9, smin = 1e9, smax = -1e9, ea = 0, es = 0;
        for (int t = -1800; t <= 1800; ++t) {
            const double a = t * pi / 1800.0;  // 0.1 degree
            for (int ds = 1; ds <= 100; ++ds) {
                const double scale = ds / 100.0;
                tree2_motor::Command cmd{};
                bool ok;
                if (legacy) {
                    // Legacy adapter (archived synthetic teacher) with history = target command.
                    const float diff = Tree2Model::predict(static_cast<float>(a), 1, L, R);
                    const double c = std::max(0.0, std::min(1.0, std::cos(a)));
                    const double base = 45.0 * c * scale;
                    const double lim = 2.0 * (100 - std::abs(base));
                    const double d = std::max(-lim, std::min(lim, static_cast<double>(diff)));
                    cmd.left = static_cast<std::int16_t>(std::lround(base - d / 2));
                    cmd.right = static_cast<std::int16_t>(std::lround(base + d / 2));
                    ok = std::isfinite(diff);
                } else {
                    ok = tree2_motor::predict(forward(a, 0.02 * scale), 0, 0, cmd);
                }
                if (ok && cmd.left == L && cmd.right == R) {
                    ++n; const double deg = a * 180 / pi;
                    amin = std::min(amin, deg); amax = std::max(amax, deg);
                    smin = std::min(smin, scale); smax = std::max(smax, scale);
                    if (ds == 100 || es == 0) { ea = deg; es = scale; }
                }
            }
        }
        if (n) std::printf("%d,%d,%ld,%.1f,%.1f,%.2f,%.2f,%.1f,%.2f\n", L, R, n, amin, amax, smin, smax, ea, es);
        else std::printf("%d,%d,0,,,,,,\n", L, R);
    }
    return 0;
}
