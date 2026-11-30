// Dead-zone compensation: C++ side of the Java/C++ sequence parity (stateful feasibility
// layer with encoder feedback). Prints one line per step; tests/DzSequenceParity.java
// prints the same sequence from DigitalTwin/MotorFeasibility.java. Compared by
// experiments/tree2_deadzone_compensation/scripts/dz_parity.py.
#include "Tree2MotorFeasibility.h"
#include <cstdio>
#include <cstdint>
using namespace tree2_feasibility;
static std::uint32_t seed = 20261130u;
static int rnd(int n) { seed = seed * 1664525u + 1013904223u; return static_cast<int>((seed >> 8) % static_cast<std::uint32_t>(n)); }
int main() {
    for (int run = 0; run < 400; ++run) {
        MotionState st; std::int16_t pl = 0, pr = 0;
        for (int k = 0; k < 120; ++k) {
            const int kind = rnd(3);
            Feedback fb; fb.valid = rnd(10) != 0;
            // encoder response: a wheel moves (in its command direction) unless "stuck"
            const bool stuckL = (run % 10 == 0) || rnd(4) == 0;
            const bool stuckR = (run % 10 == 0) || rnd(4) == 0;
            fb.left = (pl != 0 && !stuckL) ? (pl > 0 ? 1 + rnd(8) : -1 - rnd(8)) : 0;
            fb.right = (pr != 0 && !stuckR) ? (pr > 0 ? 1 + rnd(8) : -1 - rnd(8)) : 0;
            Result r;
            if (kind == 0) {
                const std::int16_t l0 = static_cast<std::int16_t>(rnd(61) - 30), r0 = static_cast<std::int16_t>(-l0 + rnd(5) - 2);
                r = allocateRotation(l0, r0, pl, pr, &fb, &st, 100);
            } else if (kind == 1) {
                const double b = rnd(450) / 10.0, d = (rnd(801) - 400) / 10.0, cap = rnd(450) / 10.0;  // fixed order
                r = allocateForward(b, d, pl, pr, cap, &fb, &st, 100, true);
            } else {
                const double b = -rnd(350) / 10.0, d = (rnd(801) - 400) / 10.0, cap = rnd(350) / 10.0;
                r = allocateReverse(b, d, pl, pr, cap, &fb, &st, 100, true);
            }
            std::printf("%d %d %d %d %d %d %d %d %d %d %d %d %d %d\n", run, k, r.left, r.right, static_cast<int>(r.status), r.boostLeft,
                        r.boostRight, r.learnedLeft, r.learnedRight, r.synced ? 1 : 0, r.abort ? 1 : 0,
                        static_cast<int>(st.infeasible), static_cast<int>(st.pivotStall), static_cast<int>(st.pivotHold));
            if (r.abort || rnd(40) == 0) { st.reset(); pl = pr = 0; continue; }
            pl = r.left; pr = r.right;
        }
    }
    return 0;
}
