#pragma once
// Straight-line FORWARD / REVERSE hardware test core (StampC3 side).
//
// Pure C++17: no Arduino headers, so the whole safety state machine can be
// unit-tested on a desktop compiler. main.cpp only moves bytes and calls the
// existing Robot_c I2C interface.
//
// Motion is disabled by default. A motion needs:  ARM  (within kArmWindowMs)
// followed by  FWD <pwm> <ms>  or  REV <pwm> <ms>  from the SAME channel.
// Every motion ends in POST (zero PWM, coast logging) and then DISARMED, so
// each run needs a fresh ARM: nothing executes back-to-back automatically.

#include <cstddef>
#include <cstdint>

namespace straight_test {

// ---- Limits (see hardware_tests/straight_test/README for the evidence) -----
// Ground forward data (controldata/, 720 trials) is concentrated at PWM 28..36;
// first encoder movement was seen at PWM 23..25; the spin calibration CSV
// starts at |PWM| 40. Values below 28 are treated as the unverified low-PWM
// region and refused. 40 is the upper bound for this low-speed test.
constexpr int kPwmMinAbs = 20;
constexpr int kPwmMaxAbs = 100;   // v3: same +-100 limit as the Tree controller
constexpr std::uint32_t kDurationMinMs = 100;
constexpr std::uint32_t kDurationMaxMs = 2000;   // hard test-length cap
constexpr std::uint32_t kArmWindowMs = 10000;    // ARM expires if unused
constexpr std::uint32_t kHeartbeatTimeoutMs = 400; // no valid line -> stop
constexpr std::uint32_t kPostWindowMs = 1000;    // zero-PWM stop interval (operator spec 1000 ms)
constexpr std::uint32_t kStillMs = 100;          // no counts for this long = stopped
constexpr std::int32_t kMaxTravelCounts = 1100;  // ~309 mm at nominal r = 16 mm
constexpr std::int32_t kDirectionFaultCounts = 15; // wrong-sign travel -> stop
constexpr std::uint32_t kNoMotionCheckMs = 1000;  // v3: allow a slow middleware ramp
constexpr std::int32_t kNoMotionMinCounts = 3;
constexpr float kOverSpeedCps = 3000.0f;         // v3: ~842 mm/s
constexpr int kMaxEncoderFailures = 2;           // consecutive 10 ms cycles
constexpr std::size_t kMaxLine = 95;
constexpr float kHelperMaxAbsMm = 100.0f;           // HELPER distance bound
constexpr std::uint32_t kSelfTestMaxMs = 3000;      // middleware test is ~2 s
constexpr std::int32_t kSelfTestMaxCounts = 4000;   // in-place spin travel cap

// Local = the on-car offline sequencer (main.cpp). It is never reachable from
// Serial/TCP input. Runs it owns have no PC heartbeat; they are bounded by
// their fixed duration plus all the other checks.
enum class Channel : std::uint8_t { Serial = 0, Tcp = 1, Local = 2, None = 255 };
enum class State : std::uint8_t { Disarmed, Armed, Running, Post, Fault, Estop };

const char* stateName(State s);

// Output side: main.cpp implements this. reply() goes only to the channel that
// sent the command; broadcast() (telemetry/events) goes to every channel.
class Sink {
public:
    virtual ~Sink() = default;
    virtual void reply(Channel ch, const char* line) = 0;
    virtual void broadcast(const char* line) = 0;
};

struct Inputs {
    std::uint32_t now_ms = 0;
    bool encoders_ok = false;
    std::int32_t enc_left = 0;
    std::int32_t enc_right = 0;
    bool button_pressed = false;   // StampC3 button, active low, read directly
    bool tcp_connected = false;
    std::uint32_t tcp_generation = 0;
};

struct MotorCommand {
    std::int16_t left = 0;
    std::int16_t right = 0;
    // false while a 32U4-internal motion (helper / self-test) owns the motors:
    // any SET_MOTORS write would cancel it.
    bool write = true;
};

// Kind of run. Pwm = our SET_MOTORS command; the others are executed by the
// 32U4 middleware itself and are used to locate breaks in the drive chain.
enum class RunKind : std::uint8_t { Pwm, Helper, SelfTest };

struct ExternalRequest {
    RunKind kind = RunKind::Pwm;
    float param = 0;      // Helper: distance in mm
    bool pending = false;
};

class Core {
public:
    Core();

    // One complete ASCII line (no CR/LF). Always produces exactly one reply.
    void handleLine(Channel ch, const char* line, std::uint32_t now_ms, Sink& sink);
    // Report a line that overflowed the buffer or was otherwise malformed.
    void handleBadLine(Channel ch, std::uint32_t now_ms, Sink& sink);

    // Called every control period (10 ms). Returns the PWM to write now.
    MotorCommand step(const Inputs& in, Sink& sink);
    // Result of writing the command returned by step() (or a STOP write).
    void afterMotorWrite(bool ok, const MotorCommand& written, std::uint32_t now_ms, Sink& sink);

    // True whenever the motors must be zero (anything but Running).
    bool mustBeStopped() const { return state_ != State::Running; }
    State state() const { return state_; }
    const char* fault() const { return fault_; }
    std::uint32_t testId() const { return test_id_; }

    // Periodic telemetry (20 ms while Running/Post, 500 ms otherwise).
    void maybeTelemetry(std::uint32_t now_ms, Sink& sink);
    void telemetryNow(std::uint32_t now_ms, Sink& sink);
    static const char* telemetryHeader();
    // Middleware-run requests (HELPER / SELFTEST) for main.cpp to execute.
    ExternalRequest takeExternalRequest() { ExternalRequest r = ext_; ext_.pending = false; return r; }
    RunKind runKind() const { return kind_; }
    // Encoder travel of the most recent run (valid after it ends, until the next start).
    std::int32_t runDeltaLeft() const { return enc_l_ - base_l_; }
    std::int32_t runDeltaRight() const { return enc_r_ - base_r_; }
    std::uint32_t runElapsed(std::uint32_t now) const { return now - run_start_ms_; }
    // main.cpp reports the middleware's own completion or a start failure.
    void externalFinished(const char* reason, std::uint32_t now_ms, Sink& sink);
    void externalFailed(const char* reason, std::uint32_t now_ms, Sink& sink);
    // Free text appended to the ID reply (e.g. team-name registration result).
    void setBootInfo(const char* info) { boot_info_ = info ? info : ""; }

private:
    void enterFault(const char* reason, std::uint32_t now_ms, Sink& sink);
    void endRun(const char* reason, std::uint32_t now_ms, Sink& sink);
    void event(Sink& sink, std::uint32_t now_ms, const char* name, const char* detail);
    void updateSpeed(std::uint32_t now_ms);

    State state_ = State::Disarmed;
    const char* fault_ = "none";
    Channel owner_ = Channel::None;
    std::uint32_t arm_ms_ = 0;
    std::uint32_t last_line_ms_ = 0;     // owner channel heartbeat
    std::uint32_t owner_tcp_generation_ = 0;

    // Run parameters
    std::uint32_t test_id_ = 0;
    int direction_ = 0;                  // +1 FWD, -1 REV
    int pwm_abs_ = 0;
    std::uint32_t duration_ms_ = 0;
    std::uint32_t run_start_ms_ = 0;
    std::uint32_t stop_ms_ = 0;          // when zero PWM was first requested
    MotorCommand commanded_{};           // what the state machine wants
    MotorCommand sent_{};                // last command acknowledged over I2C
    bool motor_ok_ = true;

    // Encoders
    bool have_enc_ = false;
    bool enc_ok_ = false;
    int encoder_failures_ = 0;
    std::int32_t enc_l_ = 0, enc_r_ = 0;
    std::int32_t base_l_ = 0, base_r_ = 0;     // counts at run start
    std::int32_t stop_l_ = 0, stop_r_ = 0;     // counts at stop request
    bool first_l_ = false, first_r_ = false;   // first count seen this run
    bool still_reported_ = false;
    std::uint32_t last_change_ms_ = 0;
    static constexpr int kRing = 6;            // 5 x 10 ms speed window
    std::uint32_t ring_t_[kRing]{};
    std::int32_t ring_l_[kRing]{}, ring_r_[kRing]{};
    int ring_n_ = 0, ring_i_ = 0;
    float cps_l_ = 0, cps_r_ = 0;

    std::uint32_t last_telemetry_ms_ = 0;
    std::uint32_t last_now_ms_ = 0;
    bool button_ = false;
    const char* boot_info_ = "";
    RunKind kind_ = RunKind::Pwm;
    ExternalRequest ext_{};
};

}  // namespace straight_test
