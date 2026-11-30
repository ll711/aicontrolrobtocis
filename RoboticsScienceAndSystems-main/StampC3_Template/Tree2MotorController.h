#pragma once

#include "Tree1PathController.h"
#include "Tree2MotorFeasibility.h"
#include <cstdint>

#ifndef TREE2_USE_LEGACY
#define TREE2_USE_LEGACY 0
#endif

// 1: FORWARD commands pass through the measured dead-zone/stall feasibility
// layer (Tree2MotorFeasibility.h). 0: bit-identical to measured-forward-v1.
#ifndef TREE2_MOTOR_FEASIBILITY
#define TREE2_MOTOR_FEASIBILITY 1
#endif
// Only with TREE2_MOTOR_FEASIBILITY=1:
// SPIN: counter-rotation requests turn in place (both wheels above their dead
// zone), and ROTATE commands get the same per-wheel floor and stall recovery.
#ifndef TREE2_FEASIBILITY_SPIN
#define TREE2_FEASIBILITY_SPIN 1
#endif
// REVERSE: the REVERSE branch is allocated with the mirrored rules
// (REVERSE_LIMITS are unverified placeholders, see Tree2MotorFeasibility.h).
#ifndef TREE2_FEASIBILITY_REVERSE
#define TREE2_FEASIBILITY_REVERSE 1
#endif

namespace tree2_motor {

struct Command {
    std::int16_t left = 0;
    std::int16_t right = 0;
};

// Signed integer PWM units in the robot middleware protocol.
constexpr int PWM_LIMIT = 100;
// PWM set, selectable at build time (platformio env stampc3_pwm45 selects 45/35/35).
// 80/60: set used by the team route reproduction (Path_Reproduction_方向修正).
// 45/35 is the only set inside the measured motor range (controldata: 22-46 PWM) and the
// set the Tree 1 heading-feedback supervisor is validated for; see
// experiments/tree1_odometry_heading_feedback/FINAL_REPORT.md before a physical test.
#ifndef TREE2_FORWARD_PWM
#define TREE2_FORWARD_PWM 80.0
#endif
#ifndef TREE2_REVERSE_PWM
#define TREE2_REVERSE_PWM 35.0
#endif
#ifndef TREE2_ROTATE_PWM_LIMIT
#define TREE2_ROTATE_PWM_LIMIT 60.0
#endif
constexpr double FORWARD_PWM = TREE2_FORWARD_PWM;
constexpr double REVERSE_PWM = TREE2_REVERSE_PWM;
constexpr double ROTATE_PWM_LIMIT = TREE2_ROTATE_PWM_LIMIT;

enum class Branch : std::uint8_t {
    Invalid = 0, Stop = 1, Rotate = 2, ForwardMeasured = 3, ForwardLegacy = 4, Reverse = 5
};
const char* branchName(Branch b);

// Every intermediate value of one decision, for the DBG telemetry line.
struct Diagnostics {
    Branch branch = Branch::Invalid;
    double headingErrorRad = 0;     // wrapped delta_theta, clockwise positive
    double targetHeadingCwRad = 0;  // Tree 1 target heading, clockwise positive
    int leafId = -1;                // measured CART leaf (FORWARD only)
    float leafValue = 0;            // raw CART leaf mean, right-minus-left PWM
    float interpolated = 0;         // after leaf interpolation / zero anchor
    float envelope = 0;             // 90 PWM/rad angle envelope
    float difference = 0;           // final Tree 2 prediction used for mixing
    float speedScale = 1;           // forwardSpeedScale
    double cosScale = 0, distanceScale = 0;
    double demandScale = 1;         // Tree 1 speed demand (Output::speed_scale), clamped to [0, 1]
    double base = 0;                // average PWM before feasibility
    std::int16_t preLeft = 0, preRight = 0;  // before dead-zone compensation
    tree2_feasibility::Result feasibility{};
    bool stallAbort = false;        // dead-zone compensation: no encoder motion for too long
    std::int16_t finalLeft = 0, finalRight = 0;
};

// Tree 2 predicts right-minus-left PWM, not two independent motor commands.
// STOP bypasses inference. ROTATE uses a separate signed rotation controller:
// the measured forward-turn experiments contain no in-place rotation.
// All moving modes use the shortest clockwise angle in (-pi, pi]. PWM
// difference is limited around the requested base to preserve average speed.
// Returns false and a zero command for invalid inputs or predictions.
bool predict(const tree1_embedded::Output& decision,
             std::int16_t previousLeft, std::int16_t previousRight,
             Command& command);

// Same, with encoder feedback (counts since the previous decision), the per-run
// stall state and an optional diagnostics record. feedback/state may be null.
bool predict(const tree1_embedded::Output& decision,
             std::int16_t previousLeft, std::int16_t previousRight,
             const tree2_feasibility::Feedback* feedback,
             tree2_feasibility::MotionState* state,
             Command& command, Diagnostics* diagnostics);

}  // namespace tree2_motor
