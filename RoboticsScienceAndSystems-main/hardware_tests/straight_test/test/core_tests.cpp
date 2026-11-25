// Desktop tests of the straight-test safety state machine (no hardware).
// Build: g++ -std=c++17 -Wall -Wextra -I../src core_tests.cpp ../src/StraightTestCore.cpp
#include "StraightTestCore.h"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace straight_test;

static int failures = 0, checks = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failures; \
    std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } } while (0)

struct Rec : Sink {
    std::vector<std::string> replies, casts;
    void reply(Channel, const char* l) override { replies.emplace_back(l); }
    void broadcast(const char* l) override { casts.emplace_back(l); }
    bool lastReplyStarts(const char* p) const {
        return !replies.empty() && replies.back().rfind(p, 0) == 0;
    }
    bool hasEvent(const char* name) const {
        const std::string key = std::string(",") + name + ",";
        for (auto& c : casts) if (c.rfind("E,", 0) == 0 && c.find(key) != std::string::npos) return true;
        return false;
    }
};

// Simulated robot: wheels move proportionally to the commanded PWM.
struct Sim {
    Core core;
    Rec rec;
    std::uint32_t t = 1000;
    double l = 0, r = 0;
    MotorCommand last{};
    bool enc_ok = true, motor_ok = true, button = false, tcp = false;
    std::uint32_t gen = 1;
    double gain_l = 0.035, gain_r = 0.035;  // counts per ms per PWM
    int sign_l = 1, sign_r = 1;
    bool stall = false;
    void tick(int n = 1) {
        for (int i = 0; i < n; ++i) {
            t += 10;
            if (!stall) {
                l += sign_l * gain_l * last.left * 10;
                r += sign_r * gain_r * last.right * 10;
            }
            Inputs in;
            in.now_ms = t; in.encoders_ok = enc_ok;
            in.enc_left = static_cast<std::int32_t>(l); in.enc_right = static_cast<std::int32_t>(r);
            in.button_pressed = button; in.tcp_connected = tcp; in.tcp_generation = gen;
            MotorCommand c = core.step(in, rec);
            core.afterMotorWrite(motor_ok, c, t, rec);
            if (motor_ok) last = c;
            core.maybeTelemetry(t, rec);
        }
    }
    void cmd(const char* s, Channel ch = Channel::Serial) {
        core.handleLine(ch, s, t, rec);
        if (core.mustBeStopped() && motor_ok) last = {};
    }
    void ping(Channel ch = Channel::Serial) { cmd("PING", ch); }
    void runPinging(int ticks, Channel ch = Channel::Serial) {
        for (int i = 0; i < ticks; ++i) { if (i % 5 == 0) ping(ch); tick(); }
    }
};

int main() {
    {   // Boot: disarmed, zero output, motion refused without ARM.
        Sim s; s.tick(3);
        CHECK(s.core.state() == State::Disarmed);
        CHECK(s.last.left == 0 && s.last.right == 0);
        s.cmd("FWD 30 500");
        CHECK(s.rec.lastReplyStarts("ERR FWD not_armed"));
        s.tick(5);
        CHECK(s.last.left == 0 && s.last.right == 0);
        CHECK(s.l == 0 && s.r == 0);
    }
    {   // Normal forward run: PWM, duration end, POST, auto-disarm, needs re-ARM.
        Sim s; s.tick(3);
        s.cmd("ARM"); CHECK(s.rec.lastReplyStarts("ACK ARM"));
        CHECK(s.core.state() == State::Armed);
        s.cmd("FWD 30 500"); CHECK(s.rec.lastReplyStarts("ACK FWD test_id=1 pwm=30,30"));
        CHECK(s.core.state() == State::Running);
        s.tick(); CHECK(s.last.left == 30 && s.last.right == 30);
        s.runPinging(48);
        CHECK(s.core.state() == State::Running);
        s.runPinging(2);
        CHECK(s.core.state() == State::Post);
        CHECK(s.last.left == 0 && s.last.right == 0);
        CHECK(s.rec.hasEvent("START") && s.rec.hasEvent("END") && s.rec.hasEvent("FIRST_COUNT"));
        s.tick(20); CHECK(s.rec.hasEvent("STILL"));
        s.tick(140);
        CHECK(s.core.state() == State::Disarmed);
        s.cmd("REV 30 500"); CHECK(s.rec.lastReplyStarts("ERR REV not_armed"));
    }
    {   // Reverse run gives negative PWM on both wheels.
        Sim s; s.tick(3); s.cmd("ARM"); s.cmd("REV 30 300");
        s.tick(); CHECK(s.last.left == -30 && s.last.right == -30);
        s.runPinging(31); CHECK(s.core.state() == State::Post);
        CHECK(s.l < 0 && s.r < 0);
    }
    {   // Range checks; any rejection also drops ARM.
        const char* bad[] = {"FWD 19 500", "FWD 101 500", "FWD 0 500", "FWD -30 500",
                             "FWD 30 99", "FWD 30 2001", "FWD 30", "FWD 3x 500", "FWD 30 500 1"};
        for (const char* b : bad) {
            Sim s; s.tick(3); s.cmd("ARM"); s.cmd(b);
            CHECK(s.rec.lastReplyStarts("ERR"));
            CHECK(s.core.state() == State::Disarmed);
            s.tick(5); CHECK(s.last.left == 0 && s.last.right == 0);
        }
        Sim s; s.tick(3); s.cmd("ARM"); s.cmd("fwd 100 2000");
        CHECK(s.core.state() == State::Running);  // boundaries accepted, case-insensitive
        Sim s2; s2.tick(3); s2.cmd("ARM"); s2.cmd("FWD 20 100");
        CHECK(s2.core.state() == State::Running);
    }
    {   // ARM expires after 10 s.
        Sim s; s.tick(3); s.cmd("ARM"); s.tick(1001);
        CHECK(s.core.state() == State::Disarmed);
        s.cmd("FWD 30 500"); CHECK(s.rec.lastReplyStarts("ERR FWD not_armed"));
    }
    {   // Heartbeat timeout stops the run.
        Sim s; s.tick(3); s.cmd("ARM"); s.cmd("FWD 30 2000");
        s.tick(41);
        CHECK(s.core.state() == State::Fault);
        CHECK(std::strcmp(s.core.fault(), "heartbeat_timeout") == 0);
        CHECK(s.last.left == 0 && s.last.right == 0);
        s.cmd("ARM"); CHECK(s.rec.lastReplyStarts("ERR ARM state=FAULT"));
        s.cmd("STOP"); CHECK(s.core.state() == State::Disarmed);
        s.cmd("ARM"); CHECK(s.core.state() == State::Armed);
    }
    {   // Pings from a non-owner channel do not keep the run alive.
        Sim s; s.tick(3); s.cmd("ARM"); s.cmd("FWD 30 2000");
        s.runPinging(45, Channel::Tcp);
        CHECK(s.core.state() == State::Fault);
    }
    {   // STOP mid-run stops immediately.
        Sim s; s.tick(3); s.cmd("ARM"); s.cmd("FWD 30 2000"); s.runPinging(10);
        s.cmd("STOP");
        CHECK(s.core.mustBeStopped());
        CHECK(s.last.left == 0 && s.last.right == 0);
        s.tick(); CHECK(s.last.left == 0);
        CHECK(s.core.state() == State::Post);
    }
    {   // STOP from another channel is always obeyed.
        Sim s; s.tick(3); s.cmd("ARM"); s.cmd("FWD 30 2000"); s.runPinging(10);
        s.cmd("STOP", Channel::Tcp); CHECK(s.core.mustBeStopped());
    }
    {   // FWD from a different channel than ARM is refused.
        Sim s; s.tick(3); s.cmd("ARM", Channel::Tcp); s.cmd("FWD 30 500", Channel::Serial);
        CHECK(s.rec.lastReplyStarts("ERR FWD channel_not_arm_owner"));
        CHECK(s.core.state() == State::Disarmed);
    }
    {   // Unknown command during a run stops it.
        Sim s; s.tick(3); s.cmd("ARM"); s.cmd("FWD 30 2000"); s.runPinging(5);
        s.cmd("GO_FASTER"); CHECK(s.core.state() == State::Fault);
        s.cmd("FWD 30 500"); CHECK(s.core.mustBeStopped());
    }
    {   // Malformed line during a run stops it.
        Sim s; s.tick(3); s.cmd("ARM"); s.cmd("FWD 30 2000"); s.runPinging(5);
        s.core.handleBadLine(Channel::Serial, s.t, s.rec); CHECK(s.core.state() == State::Fault);
        std::string longline(200, 'A');
        Sim s2; s2.tick(3); s2.cmd("ARM"); s2.cmd("FWD 30 2000"); s2.runPinging(5);
        s2.cmd(longline.c_str()); CHECK(s2.core.state() == State::Fault);
    }
    {   // Wrong encoder sign on one wheel -> direction fault.
        Sim s; s.sign_r = -1; s.tick(3); s.cmd("ARM"); s.cmd("FWD 30 2000");
        s.runPinging(40);
        CHECK(s.core.state() == State::Fault);
        CHECK(std::strcmp(s.core.fault(), "direction_mismatch_right") == 0);
        CHECK(s.last.left == 0 && s.last.right == 0);
    }
    {   // Wheels not turning -> no-motion fault after 500 ms.
        Sim s; s.stall = true; s.tick(3); s.cmd("ARM"); s.cmd("FWD 30 2000");
        s.runPinging(99); CHECK(s.core.state() == State::Running);
        s.runPinging(3); CHECK(s.core.state() == State::Fault);
        CHECK(std::strcmp(s.core.fault(), "no_encoder_motion_left") == 0);
    }
    {   // Encoder read failure x2 -> fault.
        Sim s; s.tick(3); s.cmd("ARM"); s.cmd("FWD 30 2000"); s.runPinging(5);
        s.enc_ok = false; s.tick(); CHECK(s.core.state() == State::Running);
        s.tick(); CHECK(s.core.state() == State::Fault);
        CHECK(std::strcmp(s.core.fault(), "encoder_read_failed") == 0);
    }
    {   // ARM refused while encoders unavailable.
        Sim s; s.enc_ok = false; s.tick(3); s.cmd("ARM");
        CHECK(s.rec.lastReplyStarts("ERR ARM encoders_not_ok"));
    }
    {   // Motor write failure during run -> fault.
        Sim s; s.tick(3); s.cmd("ARM"); s.cmd("FWD 30 2000"); s.runPinging(5);
        s.motor_ok = false; s.tick(); CHECK(s.core.state() == State::Fault);
        CHECK(std::strcmp(s.core.fault(), "motor_write_failed") == 0);
        s.motor_ok = true; s.tick(); CHECK(s.last.left == 0 && s.last.right == 0);
    }
    {   // Over-speed -> fault.
        Sim s; s.gain_l = 0.11; s.gain_r = 0.11; s.tick(3); s.cmd("ARM"); s.cmd("FWD 30 2000");
        s.runPinging(10); CHECK(s.core.state() == State::Fault);
        CHECK(std::strcmp(s.core.fault(), "over_speed") == 0);
    }
    {   // Travel limit -> fault (fast-but-legal wheels, long run).
        Sim s; s.gain_l = 0.025; s.gain_r = 0.025; s.tick(3); s.cmd("ARM"); s.cmd("FWD 40 2000");
        s.runPinging(200);
        CHECK(s.core.state() == State::Fault);
        CHECK(std::strcmp(s.core.fault(), "travel_limit") == 0);
        CHECK(s.l <= 1100 + 20);
    }
    {   // Button ESTOP: latched until released AND STOP.
        Sim s; s.tick(3); s.cmd("ARM"); s.cmd("FWD 30 2000"); s.runPinging(10);
        s.button = true; s.tick();
        CHECK(s.core.state() == State::Estop);
        CHECK(s.last.left == 0 && s.last.right == 0);
        s.cmd("STOP"); CHECK(s.core.state() == State::Estop);
        s.cmd("ARM"); CHECK(s.rec.lastReplyStarts("ERR ARM state=ESTOP"));
        s.button = false; s.tick(); CHECK(s.core.state() == State::Estop);
        s.cmd("STOP"); CHECK(s.core.state() == State::Disarmed);
    }
    {   // TCP owner disconnect / reconnect -> stop.
        Sim s; s.tcp = true; s.tick(3); s.cmd("ARM", Channel::Tcp); s.cmd("FWD 30 2000", Channel::Tcp);
        s.runPinging(10, Channel::Tcp); CHECK(s.core.state() == State::Running);
        s.tcp = false; s.tick(); CHECK(s.core.state() == State::Fault);
        CHECK(std::strcmp(s.core.fault(), "tcp_disconnected") == 0);
        Sim s2; s2.tcp = true; s2.tick(3); s2.cmd("ARM", Channel::Tcp); s2.cmd("FWD 30 2000", Channel::Tcp);
        s2.runPinging(10, Channel::Tcp); s2.gen = 2; s2.tick();
        CHECK(s2.core.state() == State::Fault);
    }
    {   // Telemetry: fast while running, contains commanded and sent PWM.
        Sim s; s.tick(3); s.cmd("ARM"); s.cmd("FWD 30 500");
        const std::size_t before = s.rec.casts.size();
        s.runPinging(10);
        int t_lines = 0;
        for (std::size_t i = before; i < s.rec.casts.size(); ++i)
            if (s.rec.casts[i].rfind("T,", 0) == 0) ++t_lines;
        CHECK(t_lines >= 4);
        bool saw = false;
        for (auto& c : s.rec.casts) if (c.find(",RUNNING,1,30,30,30,30,1,1,") != std::string::npos) saw = true;
        CHECK(saw);
    }
    {   // HELPER: needs ARM, suppresses SET_MOTORS writes, ends on middleware completion.
        Sim s; s.tick(3);
        s.cmd("HELPER 30"); CHECK(s.rec.lastReplyStarts("ERR HELPER not_armed"));
        s.cmd("ARM"); s.cmd("HELPER 30");
        CHECK(s.rec.lastReplyStarts("ACK HELPER test_id=1"));
        ExternalRequest r = s.core.takeExternalRequest();
        CHECK(r.pending && r.kind == RunKind::Helper && r.param == 30.0f);
        CHECK(!s.core.takeExternalRequest().pending);
        Inputs in; in.now_ms = s.t + 10; in.encoders_ok = true;
        MotorCommand c = s.core.step(in, s.rec); s.t += 10;
        CHECK(!c.write && c.left == 0 && c.right == 0);
        s.ping();
        s.core.externalFinished("HELPER_COMPLETE", s.t, s.rec);
        CHECK(s.core.state() == State::Post);
        CHECK(s.rec.hasEvent("END"));
        Sim b; b.tick(3); b.cmd("ARM"); b.cmd("HELPER 0"); CHECK(b.rec.lastReplyStarts("ERR"));
        Sim b2; b2.tick(3); b2.cmd("ARM"); b2.cmd("HELPER 150"); CHECK(b2.rec.lastReplyStarts("ERR"));
        Sim b3; b3.tick(3); b3.cmd("ARM"); b3.cmd("HELPER abc"); CHECK(b3.rec.lastReplyStarts("ERR"));
    }
    {   // HELPER still obeys STOP and heartbeat.
        Sim s; s.tick(3); s.cmd("ARM"); s.cmd("HELPER 30"); s.core.takeExternalRequest();
        s.cmd("STOP"); CHECK(s.core.mustBeStopped());
        Sim h; h.tick(3); h.cmd("ARM"); h.cmd("HELPER 30"); h.core.takeExternalRequest();
        h.tick(41); CHECK(h.core.state() == State::Fault);
        CHECK(std::strcmp(h.core.fault(), "heartbeat_timeout") == 0);
    }
    {   // SELFTEST: opposite wheel motion is not a direction fault; external failure faults.
        Sim s; s.tick(3); s.cmd("ARM"); s.cmd("SELFTEST");
        CHECK(s.rec.lastReplyStarts("ACK SELFTEST"));
        ExternalRequest r = s.core.takeExternalRequest();
        CHECK(r.pending && r.kind == RunKind::SelfTest);
        for (int i = 0; i < 20; ++i) {
            if (i % 5 == 0) s.ping();
            s.l += 10; s.r -= 10;
            Inputs in; in.now_ms = (s.t += 10); in.encoders_ok = true;
            in.enc_left = (std::int32_t)s.l; in.enc_right = (std::int32_t)s.r;
            MotorCommand c = s.core.step(in, s.rec);
            CHECK(!c.write);
        }
        CHECK(s.core.state() == State::Running);
        s.core.externalFailed("selftest_start_failed", s.t, s.rec);
        CHECK(s.core.state() == State::Fault);
    }
    {   // Local (offline) owner: no heartbeat, still bounded by duration and STOP-able.
        Sim s; s.tick(3); s.cmd("ARM", Channel::Local); s.cmd("FWD 30 500", Channel::Local);
        CHECK(s.core.state() == State::Running);
        s.tick(45); CHECK(s.core.state() == State::Running);   // 450 ms, no pings
        s.tick(10); CHECK(s.core.state() == State::Post);
        Sim t; t.tick(3); t.cmd("ARM", Channel::Local); t.cmd("FWD 30 2000", Channel::Local);
        t.tick(10); t.cmd("STOP", Channel::Serial); CHECK(t.core.mustBeStopped());
        Sim u; u.tick(3); u.cmd("ARM", Channel::Local); u.cmd("FWD 30 2000", Channel::Local);
        u.tick(5); u.button = true; u.tick(); CHECK(u.core.state() == State::Estop);
        Sim w; w.sign_l = -1; w.tick(3); w.cmd("ARM", Channel::Local); w.cmd("FWD 30 2000", Channel::Local);
        w.tick(40); CHECK(w.core.state() == State::Fault);
        CHECK(std::strcmp(w.core.fault(), "direction_mismatch_left") == 0);
        Sim x; x.tick(3); x.cmd("ARM", Channel::Local); x.cmd("FWD 30 500", Channel::Serial);
        CHECK(x.rec.lastReplyStarts("ERR FWD channel_not_arm_owner"));
    }
    std::printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
