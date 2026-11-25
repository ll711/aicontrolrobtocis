// Independent straight FORWARD / REVERSE hardware test for StampC3 + 3pi+ 32U4.
// Does NOT run Tree1 / Tree2. Reuses the unmodified Robot_c (I2C 0x08,
// register 0x06 motor PWM, 0x03 encoders) and RobotWifiAP_c from
// ../../StampC3_Template via reuse_*.cpp wrappers.
//
// Safety summary (details in README.md):
//  * boots DISARMED and writes zero PWM; zero is re-written every 10 ms
//    whenever not RUNNING
//  * motion only after ARM + FWD/REV from the same channel; one run per ARM
//  * |PWM| 28..40, 100..2000 ms, heartbeat 400 ms, travel/direction/speed/
//    encoder/I2C checks -> stop
//  * StampC3 button (GPIO3, active low) = local ESTOP, read every cycle
//  * NOTE: the 32U4 middleware is not in this repository. Whether it keeps
//    the last PWM if the StampC3 resets or the I2C bus dies is UNVERIFIED.
//    The 3pi+ power switch / lifting the robot is the real emergency stop.

#include <Arduino.h>
#include <Wire.h>

#include <Preferences.h>
#include <SPIFFS.h>

#include <cstdio>
#include <cstring>

#include "../../../StampC3_Template/Robot.h"
#include "../../../StampC3_Template/RobotWifiAP.h"
#include "StraightTestCore.h"

using namespace straight_test;

namespace {
constexpr unsigned long kControlPeriodMs = 10;
constexpr int kButtonPin = 3;  // same pin as Robot_c::isButtonPressed()

Robot_c robot;
// Separate SSID so the DigitalTwin route GUI cannot connect by accident.
RobotWifiAP_c server("StraightTest", "myPassword", 80);
Core core;

class LineReader {
public:
    // Returns 1 for a complete line, -1 for an overflowed line, 0 otherwise.
    int feed(char c) {
        if (c == '\r') return 0;
        if (c == '\n') {
            if (overflow_) { overflow_ = false; n_ = 0; return -1; }
            buf_[n_] = '\0';
            n_ = 0;
            return 1;
        }
        if (overflow_) return 0;
        if (n_ >= kMaxLine) { overflow_ = true; return 0; }
        buf_[n_++] = c;
        return 0;
    }
    const char* line() const { return buf_; }
    void reset() { n_ = 0; overflow_ = false; }
private:
    char buf_[kMaxLine + 1]{};
    std::size_t n_ = 0;
    bool overflow_ = false;
};

LineReader serial_reader;
LineReader tcp_reader;
bool tcp_was_connected = false;

// ---- On-car log capture for offline (USB-unplugged) runs --------------------
constexpr std::size_t kLogBytes = 65536;
char log_buf[kLogBytes];
std::size_t log_len = 0;
bool capturing = false;
std::size_t log_dropped = 0;

void capture(const char* line) {
    if (!capturing) return;
    const std::size_t n = std::strlen(line);
    if (log_len + n + 1 >= kLogBytes) { ++log_dropped; return; }
    std::memcpy(log_buf + log_len, line, n);
    log_len += n;
    log_buf[log_len++] = '\n';
}

class OutSink final : public Sink {
public:
    void reply(Channel ch, const char* line) override {
        capture(line);
        if (ch == Channel::Serial) Serial.println(line);
        else if (ch == Channel::Tcp) server.sendLine(line);
    }
    void broadcast(const char* line) override {
        capture(line);
        Serial.println(line);
        if (server.clientConnected()) server.sendLine(line);
    }
} sink;

void writeZeroNow(unsigned long now);

// Read-only snapshot of the 32U4 middleware state. Sends no motor command.
void replyDiag(Channel ch) {
    char b[240];
    const bool ms = robot.getMotionStatus();
    const bool st = robot.getSelfTestResult();
    const bool gm = robot.getMotionHelperGeometry();
    const bool ps = robot.getPose();
    const bool sf = robot.getSurfaceSensors();
    std::snprintf(b, sizeof(b),
        "ACK DIAG motion_ok=%d m_state=%u m_mode=%u m_ms=%lu selftest_ok=%d st_state=%u "
        "motor_mask=%u enc_mask=%u surf_mask=%u st_dl=%ld st_dr=%ld geom_ok=%d rl=%.2f rr=%.2f sep=%.2f "
        "pose_ok=%d x=%.1f y=%.1f th=%.3f surf_ok=%d s=%u,%u,%u,%u,%u",
        ms, robot.motion_status.state, robot.motion_status.mode,
        (unsigned long)robot.motion_status.elapsed_ms, st, robot.self_test.state,
        robot.self_test.motor_pass_mask, robot.self_test.encoder_pass_mask,
        robot.self_test.surface_pass_mask, (long)robot.self_test.encoder_delta[0],
        (long)robot.self_test.encoder_delta[1], gm, robot.motion_geometry.left_wheel_radius_mm,
        robot.motion_geometry.right_wheel_radius_mm, robot.motion_geometry.wheel_separation_mm,
        ps, robot.pose.x, robot.pose.y, robot.pose.theta, sf,
        robot.surface.reading[0], robot.surface.reading[1], robot.surface.reading[2],
        robot.surface.reading[3], robot.surface.reading[4]);
    sink.reply(ch, b);
}

bool isDiag(const char* line) {
    return (line[0] == 'D' || line[0] == 'd') && (line[1] == 'I' || line[1] == 'i') &&
           (line[2] == 'A' || line[2] == 'a') && (line[3] == 'G' || line[3] == 'g') && line[4] == '\0';
}

// Start a middleware-run motion requested by the core (HELPER / SELFTEST).
bool ext_seen_running = false;
void startExternal(unsigned long now) {
    const ExternalRequest r = core.takeExternalRequest();
    if (!r.pending) return;
    ext_seen_running = false;
    bool ok = false;
    if (r.kind == RunKind::Helper) ok = robot.startMoveDistance(r.param);
    else if (r.kind == RunKind::SelfTest) ok = robot.startSelfTest();
    char d[64];
    std::snprintf(d, sizeof(d), "E,%lu,%lu,EXT_START,%s;i2c_ok=%d", now,
                  (unsigned long)core.testId(), r.kind == RunKind::Helper ? "HELPER" : "SELFTEST", ok ? 1 : 0);
    sink.broadcast(d);
    if (!ok) {
        core.externalFailed("external_start_i2c_failed", now, sink);
        writeZeroNow(now);
    }
}

// Poll the middleware's own status while it owns the motors.
void pollExternal(unsigned long now) {
    if (core.state() != State::Running || core.runKind() == RunKind::Pwm) return;
    const unsigned long elapsed = core.runElapsed(now);
    char d[200];
    if (core.runKind() == RunKind::Helper) {
        if (!robot.getMotionStatus()) return;
        const uint8_t st = robot.motion_status.state;
        if (st == MOTION_STATUS_RUNNING) { ext_seen_running = true; return; }
        if (!ext_seen_running && elapsed < 300) return;   // not picked up yet
        const char* why = st == MOTION_STATUS_COMPLETE ? "HELPER_COMPLETE" :
                          st == MOTION_STATUS_TIMEOUT ? "HELPER_TIMEOUT" :
                          st == MOTION_STATUS_CANCELLED ? "HELPER_CANCELLED" : "HELPER_IDLE";
        std::snprintf(d, sizeof(d), "E,%lu,%lu,EXT_STATUS,%s;state=%u;mode=%u;mw_elapsed_ms=%lu;seen_running=%d",
                      now, (unsigned long)core.testId(), why, st, robot.motion_status.mode,
                      (unsigned long)robot.motion_status.elapsed_ms, ext_seen_running ? 1 : 0);
        sink.broadcast(d);
        core.externalFinished(why, now, sink);
    } else {
        if (!robot.getSelfTestResult()) return;
        const uint8_t st = robot.self_test.state;
        if (st == SELF_TEST_STATUS_RUNNING) { ext_seen_running = true; return; }
        if (!ext_seen_running && elapsed < 300) return;
        const char* why = st == SELF_TEST_STATUS_COMPLETE ? "SELFTEST_COMPLETE" :
                          st == SELF_TEST_STATUS_CANCELLED ? "SELFTEST_CANCELLED" : "SELFTEST_IDLE";
        std::snprintf(d, sizeof(d),
                      "E,%lu,%lu,EXT_STATUS,%s;state=%u;motor_mask=%u;enc_mask=%u;surf_mask=%u;"
                      "mw_elapsed_ms=%lu;mw_dl=%ld;mw_dr=%ld;seen_running=%d",
                      now, (unsigned long)core.testId(), why, st, robot.self_test.motor_pass_mask,
                      robot.self_test.encoder_pass_mask, robot.self_test.surface_pass_mask,
                      (unsigned long)robot.self_test.elapsed_ms, (long)robot.self_test.encoder_delta[0],
                      (long)robot.self_test.encoder_delta[1], ext_seen_running ? 1 : 0);
        sink.broadcast(d);
        core.externalFinished(why, now, sink);
    }
}

// ---- Offline sequencer ----------------------------------------------------
// AUTO <program> (sent over USB while connected) loads a bounded program. The
// operator unplugs USB, the car runs on battery, and a press of the StampC3
// button starts a 2 s countdown, then the program. Any button press while it
// runs = ESTOP (core). Logs stay in RAM and are saved to SPIFFS for DUMP.
struct Step { RunKind kind; int dir; int pwm; int ms; };
constexpr int kMaxSteps = 6;
Step prog[kMaxSteps];
int prog_n = 0, prog_i = 0;
char prog_name[40] = "";
enum class Auto : uint8_t { None, Pending, Countdown, Running, Done };
Auto auto_state = Auto::None;
unsigned long auto_t0 = 0, auto_expire_ms = 0, auto_done_ms = 0;
bool step_active = false;
bool btn_prev = false, btn_wait_release = false;
bool saved_after_done = true;
constexpr unsigned long kAutoValidMs = 600000;  // pending program expires after 10 min
constexpr unsigned long kCountdownMs = 2000;
Preferences prefs;

void autoEvent(unsigned long now, const char* name, const char* detail) {
    char d[160];
    std::snprintf(d, sizeof(d), "E,%lu,%lu,%s,%s", now, (unsigned long)core.testId(), name, detail);
    sink.broadcast(d);
}

bool parseProgram(const char* spec) {
    // spec: "AIR" | "SELFTEST" | "FWD <pwm> <ms>" | "REV <pwm> <ms>"
    char buf[48];
    std::snprintf(buf, sizeof(buf), "%s", spec);
    for (char* p = buf; *p; ++p) *p = (char)toupper((unsigned char)*p);
    prog_n = 0;
    int pwm = 0, ms = 0;
    if (std::strcmp(buf, "AIR") == 0) {
        prog[prog_n++] = {RunKind::SelfTest, 0, 0, 0};
        prog[prog_n++] = {RunKind::Pwm, +1, 30, 500};
        prog[prog_n++] = {RunKind::Pwm, -1, 30, 500};
    } else if (std::strcmp(buf, "SELFTEST") == 0) {
        prog[prog_n++] = {RunKind::SelfTest, 0, 0, 0};
    } else if (std::sscanf(buf, "FWD %d %d", &pwm, &ms) == 2) {
        prog[prog_n++] = {RunKind::Pwm, +1, pwm, ms};
    } else if (std::sscanf(buf, "REV %d %d", &pwm, &ms) == 2) {
        prog[prog_n++] = {RunKind::Pwm, -1, pwm, ms};
    } else {
        return false;
    }
    for (int i = 0; i < prog_n; ++i) {
        if (prog[i].kind != RunKind::Pwm) continue;
        if (prog[i].pwm < kPwmMinAbs || prog[i].pwm > kPwmMaxAbs) return false;
        if (prog[i].ms < (int)kDurationMinMs || prog[i].ms > (int)kDurationMaxMs) return false;
    }
    std::snprintf(prog_name, sizeof(prog_name), "%s", buf);
    return true;
}

void cancelAuto(unsigned long now, const char* why) {
    if (auto_state == Auto::None) return;
    if (auto_state == Auto::Pending || auto_state == Auto::Countdown) {
        prefs.begin("sttest", false); prefs.remove("auto"); prefs.end();
        auto_state = Auto::None;
        autoEvent(now, "AUTO_CANCELLED", why);
        robot.setLED(0, 0, 255, 40);
    }
}

void saveLog(unsigned long now) {
    char d[96];
    bool ok = SPIFFS.begin(true);
    if (ok) {
        File f = SPIFFS.open("/auto_last.log", FILE_WRITE);
        ok = f && f.write((const uint8_t*)log_buf, log_len) == log_len;
        if (f) f.close();
    }
    std::snprintf(d, sizeof(d), "saved=%d;bytes=%u;dropped_lines=%u", ok ? 1 : 0,
                  (unsigned)log_len, (unsigned)log_dropped);
    capturing = false;   // stop before the event so the file is final
    autoEvent(now, "LOG_SAVED", d);
}

void dump(Channel ch) {
    if (ch != Channel::Serial) { sink.reply(ch, "ERR DUMP serial_only"); return; }
    if (log_len > 0) {
        Serial.printf("ACK DUMP BEGIN source=ram bytes=%u dropped_lines=%u\n", (unsigned)log_len, (unsigned)log_dropped);
        Serial.write((const uint8_t*)log_buf, log_len);
        Serial.println("ACK DUMP END");
        return;
    }
    if (SPIFFS.begin(true) && SPIFFS.exists("/auto_last.log")) {
        File f = SPIFFS.open("/auto_last.log", FILE_READ);
        Serial.printf("ACK DUMP BEGIN source=spiffs bytes=%u\n", (unsigned)f.size());
        uint8_t b[256];
        while (f.available()) { const int n = f.read(b, sizeof(b)); if (n <= 0) break; Serial.write(b, n); }
        f.close();
        Serial.println("ACK DUMP END");
        return;
    }
    Serial.println("ACK DUMP BEGIN source=none bytes=0");
    Serial.println("ACK DUMP END");
}

// Returns true if the line was an offline-mode command handled here.
bool handleAutoCommand(Channel ch, const char* line, unsigned long now) {
    char up[16] = {0};
    for (int i = 0; i < 15 && line[i] && line[i] != ' '; ++i) up[i] = (char)toupper((unsigned char)line[i]);
    if (std::strcmp(up, "DUMP") == 0) { dump(ch); return true; }
    if (std::strcmp(up, "STOP") == 0) { cancelAuto(now, "STOP_cmd"); return false; }  // core handles STOP too
    if (std::strcmp(up, "AUTO") != 0) return false;
    const char* spec = line + 4;
    while (*spec == ' ') ++spec;
    char r[120];
    if (core.state() != State::Disarmed || (auto_state != Auto::None && auto_state != Auto::Done)) {
        std::snprintf(r, sizeof(r), "ERR AUTO busy state=%s", stateName(core.state()));
        sink.reply(ch, r);
        return true;
    }
    if (!parseProgram(spec)) { sink.reply(ch, "ERR AUTO bad_program (AIR|SELFTEST|FWD p ms|REV p ms)"); return true; }
    auto_state = Auto::Pending;
    auto_expire_ms = now + kAutoValidMs;
    prefs.begin("sttest", false); prefs.putString("auto", prog_name); prefs.end();
    log_len = 0; log_dropped = 0; capturing = true; saved_after_done = false;
    std::snprintf(r, sizeof(r), "ACK AUTO program=%s steps=%d press_button_to_start valid_s=%lu",
                  prog_name, prog_n, kAutoValidMs / 1000);
    sink.reply(ch, r);
    autoEvent(now, "AUTO_PENDING", prog_name);
    robot.setLED(160, 0, 255, 40);   // purple = program loaded, waiting for button
    return true;
}

// Button routing: in Pending/Countdown the button starts/cancels the program
// and is NOT passed to the core. While a program runs it is the core's ESTOP.
bool routeButton(bool raw, unsigned long now) {
    const bool edge = raw && !btn_prev;
    btn_prev = raw;
    if (btn_wait_release) { if (!raw) btn_wait_release = false; return false; }
    if (auto_state == Auto::Pending) {
        if ((long)(now - auto_expire_ms) >= 0) { cancelAuto(now, "expired"); return false; }
        if (edge) {
            auto_state = Auto::Countdown;
            auto_t0 = now;
            btn_wait_release = true;
            capturing = true;
            autoEvent(now, "AUTO_COUNTDOWN", prog_name);
            robot.setLED(255, 255, 255, 40);   // white = countdown
        }
        return false;
    }
    if (auto_state == Auto::Countdown) {
        if (edge) { cancelAuto(now, "button_during_countdown"); btn_wait_release = true; return false; }
        if (now - auto_t0 >= kCountdownMs) {
            auto_state = Auto::Running;
            prog_i = 0; step_active = false;
            prefs.begin("sttest", false); prefs.remove("auto"); prefs.end();   // one shot
            autoEvent(now, "AUTO_START", prog_name);
        }
        return false;
    }
    return raw;
}

void finishAuto(unsigned long now, const char* why) {
    auto_state = Auto::Done;
    auto_done_ms = now;
    autoEvent(now, "AUTO_END", why);
}

void sequencerTick(unsigned long now) {
    if (auto_state == Auto::Done && !saved_after_done && now - auto_done_ms >= 500) {
        saved_after_done = true;
        saveLog(now);
        return;
    }
    if (auto_state != Auto::Running) return;
    const State st = core.state();
    if (st == State::Fault || st == State::Estop) { finishAuto(now, st == State::Estop ? "ABORT_ESTOP" : "ABORT_FAULT"); return; }
    if (!step_active) {
        if (st != State::Disarmed) return;           // POST window still running
        if (prog_i >= prog_n) { finishAuto(now, "COMPLETE"); return; }
        const Step& stp = prog[prog_i];
        char cmd[32];
        if (stp.kind == RunKind::SelfTest) std::snprintf(cmd, sizeof(cmd), "SELFTEST");
        else std::snprintf(cmd, sizeof(cmd), "%s %d %d", stp.dir > 0 ? "FWD" : "REV", stp.pwm, stp.ms);
        core.handleLine(Channel::Local, "ARM", now, sink);
        core.handleLine(Channel::Local, cmd, now, sink);
        startExternal(now);
        if (core.state() != State::Running) { finishAuto(now, "ABORT_STEP_REFUSED"); return; }
        step_active = true;
        return;
    }
    if (st == State::Disarmed) {                      // step finished cleanly
        if (prog[prog_i].kind == RunKind::SelfTest) {
            const bool pass = robot.self_test.motor_pass_mask == 3 && robot.self_test.encoder_pass_mask == 3;
            char d[64];
            std::snprintf(d, sizeof(d), "motor_mask=%u;enc_mask=%u;pass=%d",
                          robot.self_test.motor_pass_mask, robot.self_test.encoder_pass_mask, pass ? 1 : 0);
            autoEvent(now, "AUTO_SELFTEST_CHECK", d);
            if (!pass) { finishAuto(now, "ABORT_SELFTEST_FAILED"); step_active = false; return; }
        }
        if (prog[prog_i].kind == RunKind::Pwm) {
            const int sgn = prog[prog_i].dir;
            const long dl = core.runDeltaLeft(), dr = core.runDeltaRight();
            const bool ok = sgn * dl >= kNoMotionMinCounts && sgn * dr >= kNoMotionMinCounts;
            char d[64];
            std::snprintf(d, sizeof(d), "dir=%d;d_l=%ld;d_r=%ld;ok=%d", sgn, dl, dr, ok ? 1 : 0);
            autoEvent(now, "AUTO_MOTION_CHECK", d);
            if (!ok) { finishAuto(now, "ABORT_NO_OR_WRONG_MOTION"); step_active = false; return; }
        }
        step_active = false;
        ++prog_i;
    }
}

void serviceInput(unsigned long now) {
    for (int i = 0; i < 256 && Serial.available() > 0; ++i) {
        const int r = serial_reader.feed(static_cast<char>(Serial.read()));
        if (r == 1 && handleAutoCommand(Channel::Serial, serial_reader.line(), now)) {}
        else if (r == 1 && isDiag(serial_reader.line())) replyDiag(Channel::Serial);
        else if (r == 1) { core.handleLine(Channel::Serial, serial_reader.line(), now, sink); startExternal(now); }
        else if (r == -1) core.handleBadLine(Channel::Serial, now, sink);
        if (r != 0 && core.mustBeStopped()) writeZeroNow(now);
    }
    const bool connected = server.clientConnected();
    if (connected != tcp_was_connected) {
        tcp_reader.reset();
        tcp_was_connected = connected;
        if (connected) {
            server.sendLine("ACK HELLO straight_test v1 (send ID)");
            server.sendLine(Core::telemetryHeader());
        }
    }
    for (int i = 0; i < 256 && server.available() > 0; ++i) {
        const int c = server.read();
        if (c < 0) break;
        const int r = tcp_reader.feed(static_cast<char>(c));
        if (r == 1 && handleAutoCommand(Channel::Tcp, tcp_reader.line(), now)) {}
        else if (r == 1 && isDiag(tcp_reader.line())) replyDiag(Channel::Tcp);
        else if (r == 1) { core.handleLine(Channel::Tcp, tcp_reader.line(), now, sink); startExternal(now); }
        else if (r == -1) core.handleBadLine(Channel::Tcp, now, sink);
        if (r != 0 && core.mustBeStopped()) writeZeroNow(now);
    }
}

unsigned long last_control_ms = 0;
constexpr unsigned long kMotorRefreshMs = 100;
MotorCommand last_written{};
unsigned long last_write_ms = 0;
bool last_write_ok = false;
bool was_running = false;
void writeZeroNow(unsigned long now) {
    MotorCommand zero{};
    const bool ok = robot.setMotorPWM(0, 0);
    core.afterMotorWrite(ok, zero, now, sink);
    last_write_ok = ok;
    if (ok) { last_written = zero; last_write_ms = now; }
}
}  // namespace

void setup() {
    Serial.setTxBufferSize(2048);
    Serial.begin(115200);
    robot.initialise();              // Wire @400 kHz, LED, button pin pull-up
    pinMode(kButtonPin, INPUT_PULLUP);
    // Zero first, before anything else can happen.
    for (int i = 0; i < 5; ++i) {
        if (robot.setMotorPWM(0, 0)) break;
        delay(10);
    }
    // The firmware that previously drove this car registered the team name
    // "scuteam" (string found in the flash backup). The middleware appears to
    // ignore motor commands until a team name is set (air test 2026-11-23:
    // PWM acknowledged, wheels never moved). Same call as Robot_c::initialise(name).
    static char boot_info[48];
    bool team_ok = false;
    for (int i = 0; i < 5 && !team_ok; ++i) {
        team_ok = robot.setTeamname("scuteam");
        if (!team_ok) delay(20);
    }
    std::snprintf(boot_info, sizeof(boot_info), "team=scuteam team_ok=%d", team_ok ? 1 : 0);
    core.setBootInfo(boot_info);
    for (int i = 0; i < 5; ++i) {    // zero again after registration
        if (robot.setMotorPWM(0, 0)) break;
        delay(10);
    }
    robot.setLED(0, 0, 255, 40);     // blue = straight-test firmware, disarmed
    prefs.begin("sttest", false);
    const String pending = prefs.getString("auto", "");
    prefs.end();
    if (pending.length() > 0 && parseProgram(pending.c_str())) {
        auto_state = Auto::Pending;
        auto_expire_ms = millis() + kAutoValidMs;
        log_len = 0; capturing = true; saved_after_done = false;
        robot.setLED(160, 0, 255, 40);
    }
    server.begin();
    delay(50);
    Serial.printf("ACK BOOT straight_test v5 DISARMED %s auto_pending=%s (send ID)\n", boot_info,
                  auto_state == Auto::Pending ? prog_name : "none");
    Serial.println(Core::telemetryHeader());
}

void loop() {
    server.update();
    const unsigned long now = millis();
    serviceInput(now);

    if (now - last_control_ms >= kControlPeriodMs) {
        last_control_ms = now;
        Inputs in;
        in.now_ms = now;
        in.encoders_ok = robot.getEncoders();
        in.enc_left = robot.getLeftEncoderCount();
        in.enc_right = robot.getRightEncoderCount();
        in.button_pressed = routeButton(digitalRead(kButtonPin) == LOW, now);
        in.tcp_connected = server.clientConnected();
        in.tcp_generation = server.connectionGeneration();

        const State before = core.state();
        const MotorCommand cmd = core.step(in, sink);
        // v3: send on change, otherwise refresh every 100 ms (Tree sends every
        // 50 ms while driving). Re-sending every 10 ms might restart a ramp
        // inside the 32U4 middleware.
        const bool running_now = core.state() == State::Running;
        if (was_running && !running_now) writeZeroNow(now);   // any run end: zero at once
        was_running = running_now;
        const bool changed = cmd.left != last_written.left || cmd.right != last_written.right;
        if (cmd.write && (changed || !last_write_ok || now - last_write_ms >= kMotorRefreshMs)) {
            const bool ok = robot.setMotorPWM(cmd.left, cmd.right);
            core.afterMotorWrite(ok, cmd, now, sink);
            last_write_ok = ok;
            if (ok) { last_written = cmd; last_write_ms = now; }
            if (!ok && core.mustBeStopped()) writeZeroNow(now);  // immediate retry
        }

        if (core.state() != before && auto_state != Auto::Pending && auto_state != Auto::Countdown) {
            switch (core.state()) {
                case State::Running: robot.setLED(0, 255, 0, 40); break;    // green
                case State::Armed:   robot.setLED(255, 160, 0, 40); break;  // amber
                case State::Fault:
                case State::Estop:   robot.setLED(255, 0, 0, 60); break;    // red
                default:             robot.setLED(0, 0, 255, 40); break;    // blue
            }
        }
        pollExternal(now);
        sequencerTick(now);
        core.maybeTelemetry(now, sink);
    }
}
