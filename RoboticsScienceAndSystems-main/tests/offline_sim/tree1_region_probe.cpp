// Tabulates frozen Tree1 actions. The tree reads only feature 2 (distance to
// the look-ahead target), 9 (|heading error|) and 10 (|tangent heading error|).
#include "tree1_model.hpp"
#include <cmath>
#include <cstdio>
#include <string>
int main() {
    const double pi = 3.14159265358979323846;
    std::printf("abs_heading_deg,abs_tangent_deg,target_distance_mm,action\n");
    const double dists[] = {3, 3.6, 4, 5, 5.1, 6, 7, 8, 10, 15, 20};
    for (double dmm : dists)
        for (int h = 0; h <= 180; h += 1)
            for (int tg : {-1, 0, 45, 80, 85, 90, 100, 130, 180}) {
                const double he = h * pi / 180, te = (tg < 0 ? h : tg) * pi / 180;
                tree1_model::Features f{};
                f[2] = dmm / 1000; f[9] = he; f[10] = te; f[5] = he; f[6] = te;
                std::printf("%d,%s,%.1f,%s\n", h, tg < 0 ? "same" : std::to_string(tg).c_str(), dmm,
                            tree1_model::name(tree1_model::predict(f)));
            }
}
