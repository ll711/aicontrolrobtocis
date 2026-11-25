#include "StraightTestCore.h"

#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace straight_test {

const char* stateName(State s) {
    switch (s) {
        case State::Disarmed: return "DISARMED";
        case State::Armed: return "ARMED";
        case State::Running: return "RUNNING";
        case State::Post: return "POST";
        case State::Fault: return "FAULT";
        case State::Estop: return "ESTOP";
    }
    return "?";
}

namespace {
const char* channelName(Channel c) {
    return c == Channel::Serial ? "SERIAL" : c == Channel::Tcp ? "TCP" :
           c == Channel::Local ? "LOCAL" : "NONE";
}
std::int32_t absi(std::int32_t v) { return v < 0 ? -v : v; }
float absf(float v) { return v < 0 ? -v : v; }

// Parse a strictly decimal unsigned integer token. Returns false on garbage.
bool parseUint(const char* s, long& out) {
    if (s == nullptr || *s == '\0') return false;
    for (const char* p = s; *p; ++p)
        if (!std::isdigit(static_cast<unsigned char>(*p))) return false;
    errno = 0;
    char* end = nullptr;
    const long v = std::strtol(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0') return false;
    out = v;
    return true;
}
}  // namespace

Core::Core() = default;

const char* Core::telemetryHeader() {
    return "H,t_ms,test_id,state,dir,cmd_pwm_l,cmd_pwm_r,sent_pwm_l,sent_pwm_r,"
           "motor_ok,enc_ok,enc_l,enc_r,d_l,d_r,cps_l,cps_r,elapsed_ms,fault";
}

void Core::event(Sink& sink, std::uint32_t now_ms, const char* name, const char* detail) {
    char buf[160];
    std::snprintf(buf, sizeof(buf), "E,%lu,%lu,%s,%s", static_cast<unsigned long>(now_ms),
                  static_cast<unsigned long>(test_id_), name, detail ? detail : "");
    sink.broadcast(buf);
}

void Core::enterFault(const char* reason, std::uint32_t now_ms, Sink& sink) {
    const bool was_running = state_ == State::Running;
    commanded_ = {};
    if (state_ != State::Fault && state_ != State::Estop) {
        state_ = State::Fault;
        fault_ = reason;
    }
    if (was_running) {
        stop_ms_ = now_ms;
        stop_l_ = enc_l_;
        stop_r_ = enc_r_;
        still_reported_ = false;
        last_change_ms_ = now_ms;
    }
    owner_ = Channel::None;
    event(sink, now_ms, "FAULT", reason);
}

void Core::endRun(const char* reason, std::uint32_t now_ms, Sink& sink) {
    commanded_ = {};
    state_ = State::Post;
    stop_ms_ = now_ms;
    stop_l_ = enc_l_;
    stop_r_ = enc_r_;
    still_reported_ = false;
    last_change_ms_ = now_ms;
    char d[96];
    std::snprintf(d, sizeof(d), "%s;elapsed_ms=%lu;d_l=%ld;d_r=%ld", reason,
                  static_cast<unsigned long>(now_ms - run_start_ms_),
                  static_cast<long>(enc_l_ - base_l_), static_cast<long>(enc_r_ - base_r_));
    event(sink, now_ms, "END", d);
}

void Core::handleBadLine(Channel ch, std::uint32_t now_ms, Sink& sink) {
    sink.reply(ch, "ERR LINE malformed_or_too_long");
    if (state_ == State::Running) enterFault("bad_line_during_run", now_ms, sink);
    else if (state_ == State::Armed) { state_ = State::Disarmed; owner_ = Channel::None; }
}

void Core::handleLine(Channel ch, const char* raw, std::uint32_t now_ms, Sink& sink) {
    char line[kMaxLine + 1];
    std::size_t n = 0;
    for (; raw[n] && n < kMaxLine; ++n)
        line[n] = static_cast<char>(std::toupper(static_cast<unsigned char>(raw[n])));
    if (raw[n] != '\0') { handleBadLine(ch, now_ms, sink); return; }
    line[n] = '\0';

    char* tok[4] = {nullptr, nullptr, nullptr, nullptr};
    int count = 0;
    for (char* p = std::strtok(line, " \t"); p; p = std::strtok(nullptr, " \t")) {
        if (count == 4) { count = 5; break; }
        tok[count++] = p;
    }
    if (count == 0) { sink.reply(ch, "ERR EMPTY"); return; }
    const char* cmd = tok[0];
    char buf[128];

    // STOP is accepted from every channel, in every state, always.
    if (std::strcmp(cmd, "STOP") == 0 && count == 1) {
        if (state_ == State::Running) endRun("STOP_CMD", now_ms, sink);
        if (state_ == State::Estop && button_) {
            sink.reply(ch, "ACK STOP estop_latched_release_button_then_STOP");
            return;
        }
        if (state_ == State::Estop) event(sink, now_ms, "ESTOP_CLEARED", "button_released");
        if (state_ == State::Fault) event(sink, now_ms, "FAULT_CLEARED", fault_);
        if (state_ != State::Post) state_ = State::Disarmed;
        fault_ = "none";
        owner_ = Channel::None;
        commanded_ = {};
        sink.reply(ch, "ACK STOP");
        return;
    }

    // A valid line from the owner refreshes the heartbeat.
    const bool from_owner = (ch == owner_);

    if (std::strcmp(cmd, "PING") == 0 && count == 1) {
        if (from_owner) last_line_ms_ = now_ms;
        std::snprintf(buf, sizeof(buf), "ACK PING %s", stateName(state_));
        sink.reply(ch, buf);
        return;
    }
    if (std::strcmp(cmd, "ID") == 0 && count == 1) {
        std::snprintf(buf, sizeof(buf),
                      "ACK ID straight_test v5 pwm_abs=%d..%d dur_ms=%lu..%lu hb_ms=%lu %s",
                      kPwmMinAbs, kPwmMaxAbs, static_cast<unsigned long>(kDurationMinMs),
                      static_cast<unsigned long>(kDurationMaxMs),
                      static_cast<unsigned long>(kHeartbeatTimeoutMs), boot_info_);
        sink.reply(ch, buf);
        sink.reply(ch, telemetryHeader());
        return;
    }
    if ((std::strcmp(cmd, "TELEM") == 0 || std::strcmp(cmd, "STATUS") == 0) && count == 1) {
        if (from_owner) last_line_ms_ = now_ms;
        telemetryNow(now_ms, sink);
        std::snprintf(buf, sizeof(buf), "ACK TELEM %s fault=%s", stateName(state_), fault_);
        sink.reply(ch, buf);
        return;
    }

    // Everything below changes motion permission. Unknown or invalid commands
    // during a run stop the robot.
    auto reject = [&](const char* why) {
        std::snprintf(buf, sizeof(buf), "ERR %s %s", cmd, why);
        sink.reply(ch, buf);
        if (state_ == State::Running) enterFault("rejected_command_during_run", now_ms, sink);
        else if (state_ == State::Armed) { state_ = State::Disarmed; owner_ = Channel::None; }
    };

    if (std::strcmp(cmd, "DISARM") == 0 && count == 1) {
        if (state_ == State::Running) endRun("DISARM_CMD", now_ms, sink);
        if (state_ == State::Armed) state_ = State::Disarmed;
        owner_ = Channel::None;
        sink.reply(ch, "ACK DISARM");
        return;
    }

    if (std::strcmp(cmd, "ARM") == 0 && count == 1) {
        if (state_ != State::Disarmed) {
            std::snprintf(buf, sizeof(buf), "ERR ARM state=%s", stateName(state_));
            sink.reply(ch, buf);
            return;
        }
        if (!have_enc_ || !enc_ok_) { sink.reply(ch, "ERR ARM encoders_not_ok"); return; }
        if (!motor_ok_) { sink.reply(ch, "ERR ARM last_motor_write_failed"); return; }
        state_ = State::Armed;
        owner_ = ch;
        arm_ms_ = now_ms;
        last_line_ms_ = now_ms;
        owner_tcp_generation_ = 0;
        std::snprintf(buf, sizeof(buf), "ACK ARM channel=%s window_ms=%lu", channelName(ch),
                      static_cast<unsigned long>(kArmWindowMs));
        sink.reply(ch, buf);
        event(sink, now_ms, "ARMED", channelName(ch));
        return;
    }

    const bool helper = std::strcmp(cmd, "HELPER") == 0;
    const bool selftest = std::strcmp(cmd, "SELFTEST") == 0;
    if (helper || selftest) {
        if ((helper && count != 2) || (selftest && count != 1)) { reject("usage_HELPER_<mm>|SELFTEST"); return; }
        if (state_ != State::Armed) {
            std::snprintf(buf, sizeof(buf), "ERR %s not_armed state=%s", cmd, stateName(state_));
            sink.reply(ch, buf);
            if (state_ == State::Running) enterFault("motion_cmd_during_run", now_ms, sink);
            return;
        }
        if (!from_owner) { reject("channel_not_arm_owner"); return; }
        if (now_ms - arm_ms_ > kArmWindowMs) { reject("arm_expired"); return; }
        if (!enc_ok_) { reject("encoders_not_ok"); return; }
        float mm = 0;
        if (helper) {
            char* end = nullptr;
            mm = std::strtof(tok[1], &end);
            if (end == tok[1] || *end != '\0' || !(mm == mm) || mm == 0.0f ||
                mm > kHelperMaxAbsMm || mm < -kHelperMaxAbsMm) { reject("bad_distance"); return; }
        }
        ++test_id_;
        kind_ = helper ? RunKind::Helper : RunKind::SelfTest;
        direction_ = helper ? (mm > 0 ? 1 : -1) : 0;
        pwm_abs_ = 0;
        duration_ms_ = helper ? kDurationMaxMs : kSelfTestMaxMs;
        run_start_ms_ = now_ms;
        last_line_ms_ = now_ms;
        base_l_ = enc_l_;
        base_r_ = enc_r_;
        first_l_ = first_r_ = false;
        last_change_ms_ = now_ms;
        commanded_ = {0, 0, false};
        state_ = State::Running;
        ext_ = {kind_, mm, true};
        std::snprintf(buf, sizeof(buf), "ACK %s test_id=%lu mm=%.1f", cmd,
                      static_cast<unsigned long>(test_id_), static_cast<double>(mm));
        sink.reply(ch, buf);
        char d[80];
        std::snprintf(d, sizeof(d), "%s;mm=%.1f;enc_l=%ld;enc_r=%ld", cmd, static_cast<double>(mm),
                      static_cast<long>(base_l_), static_cast<long>(base_r_));
        event(sink, now_ms, "START", d);
        return;
    }

    const bool fwd = std::strcmp(cmd, "FWD") == 0;
    const bool rev = std::strcmp(cmd, "REV") == 0;
    if (fwd || rev) {
        if (count != 3) { reject("usage_FWD|REV_<pwm>_<ms>"); return; }
        if (state_ != State::Armed) {
            std::snprintf(buf, sizeof(buf), "ERR %s not_armed state=%s", cmd, stateName(state_));
            sink.reply(ch, buf);
            if (state_ == State::Running) enterFault("motion_cmd_during_run", now_ms, sink);
            return;
        }
        if (!from_owner) { reject("channel_not_arm_owner"); return; }
        if (now_ms - arm_ms_ > kArmWindowMs) { reject("arm_expired"); return; }
        long pwm = 0, ms = 0;
        if (!parseUint(tok[1], pwm) || !parseUint(tok[2], ms)) { reject("bad_number"); return; }
        if (pwm < kPwmMinAbs || pwm > kPwmMaxAbs) { reject("pwm_out_of_verified_range"); return; }
        if (ms < static_cast<long>(kDurationMinMs) || ms > static_cast<long>(kDurationMaxMs)) {
            reject("duration_out_of_range");
            return;
        }
        if (!enc_ok_) { reject("encoders_not_ok"); return; }

        ++test_id_;
        kind_ = RunKind::Pwm;
        direction_ = fwd ? 1 : -1;
        pwm_abs_ = static_cast<int>(pwm);
        duration_ms_ = static_cast<std::uint32_t>(ms);
        run_start_ms_ = now_ms;
        last_line_ms_ = now_ms;
        base_l_ = enc_l_;
        base_r_ = enc_r_;
        first_l_ = first_r_ = false;
        last_change_ms_ = now_ms;
        const std::int16_t v = static_cast<std::int16_t>(direction_ * pwm_abs_);
        commanded_ = {v, v};
        state_ = State::Running;
        std::snprintf(buf, sizeof(buf), "ACK %s test_id=%lu pwm=%d,%d ms=%lu", cmd,
                      static_cast<unsigned long>(test_id_), v, v,
                      static_cast<unsigned long>(duration_ms_));
        sink.reply(ch, buf);
        char d[80];
        std::snprintf(d, sizeof(d), "%s;pwm_l=%d;pwm_r=%d;ms=%lu;enc_l=%ld;enc_r=%ld", cmd, v, v,
                      static_cast<unsigned long>(duration_ms_), static_cast<long>(base_l_),
                      static_cast<long>(base_r_));
        event(sink, now_ms, "START", d);
        return;
    }

    reject("unknown_command");
}

void Core::updateSpeed(std::uint32_t now_ms) {
    ring_t_[ring_i_] = now_ms;
    ring_l_[ring_i_] = enc_l_;
    ring_r_[ring_i_] = enc_r_;
    ring_i_ = (ring_i_ + 1) % kRing;
    if (ring_n_ < kRing) ++ring_n_;
    if (ring_n_ < 2) { cps_l_ = cps_r_ = 0; return; }
    const int newest = (ring_i_ + kRing - 1) % kRing;
    const int oldest = (ring_i_ + kRing - ring_n_) % kRing;
    const std::uint32_t dt = ring_t_[newest] - ring_t_[oldest];
    if (dt == 0) return;
    cps_l_ = 1000.0f * static_cast<float>(ring_l_[newest] - ring_l_[oldest]) / static_cast<float>(dt);
    cps_r_ = 1000.0f * static_cast<float>(ring_r_[newest] - ring_r_[oldest]) / static_cast<float>(dt);
}

MotorCommand Core::step(const Inputs& in, Sink& sink) {
    const std::uint32_t now = in.now_ms;
    last_now_ms_ = now;

    // Encoders
    if (in.encoders_ok) {
        const bool changed = have_enc_ && (in.enc_left != enc_l_ || in.enc_right != enc_r_);
        if (have_enc_ && state_ == State::Running) {
            char d[48];
            if (!first_l_ && in.enc_left != base_l_) {
                first_l_ = true;
                std::snprintf(d, sizeof(d), "L;elapsed_ms=%lu", static_cast<unsigned long>(now - run_start_ms_));
                event(sink, now, "FIRST_COUNT", d);
            }
            if (!first_r_ && in.enc_right != base_r_) {
                first_r_ = true;
                std::snprintf(d, sizeof(d), "R;elapsed_ms=%lu", static_cast<unsigned long>(now - run_start_ms_));
                event(sink, now, "FIRST_COUNT", d);
            }
        }
        enc_l_ = in.enc_left;
        enc_r_ = in.enc_right;
        have_enc_ = true;
        enc_ok_ = true;
        encoder_failures_ = 0;
        if (changed) last_change_ms_ = now;
        updateSpeed(now);
    } else {
        enc_ok_ = false;
        ++encoder_failures_;
    }

    // Local hardware button: highest priority, no network involved.
    button_ = in.button_pressed;
    if (in.button_pressed && state_ != State::Estop) {
        const bool was_running = state_ == State::Running;
        if (was_running) {
            stop_ms_ = now;
            stop_l_ = enc_l_;
            stop_r_ = enc_r_;
            still_reported_ = false;
            last_change_ms_ = now;
        }
        state_ = State::Estop;
        fault_ = "button_estop";
        owner_ = Channel::None;
        commanded_ = {};
        event(sink, now, "ESTOP", "stampc3_button");
    }

    // ARM expiry
    if (state_ == State::Armed && now - arm_ms_ > kArmWindowMs) {
        state_ = State::Disarmed;
        owner_ = Channel::None;
        event(sink, now, "ARM_EXPIRED", "");
    }

    // TCP ownership: remember the generation that owns the session.
    if ((state_ == State::Armed || state_ == State::Running) && owner_ == Channel::Tcp) {
        if (owner_tcp_generation_ == 0 && in.tcp_connected) owner_tcp_generation_ = in.tcp_generation;
        const bool lost = !in.tcp_connected ||
                          (owner_tcp_generation_ != 0 && in.tcp_generation != owner_tcp_generation_);
        if (lost) {
            if (state_ == State::Running) enterFault("tcp_disconnected", now, sink);
            else { state_ = State::Disarmed; owner_ = Channel::None; event(sink, now, "DISARMED", "tcp_disconnected"); }
        }
    }

    if (state_ == State::Running) {
        const std::uint32_t elapsed = now - run_start_ms_;
        const std::int32_t dl = enc_l_ - base_l_;
        const std::int32_t dr = enc_r_ - base_r_;
        const std::int32_t travel_cap = kind_ == RunKind::SelfTest ? kSelfTestMaxCounts : kMaxTravelCounts;
        const bool straight = kind_ != RunKind::SelfTest;   // self-test spins in place
        if (encoder_failures_ >= kMaxEncoderFailures) {
            enterFault("encoder_read_failed", now, sink);
        } else if (owner_ != Channel::Local && now - last_line_ms_ > kHeartbeatTimeoutMs) {
            enterFault("heartbeat_timeout", now, sink);
        } else if (absi(dl) > travel_cap || absi(dr) > travel_cap) {
            enterFault("travel_limit", now, sink);
        } else if (straight && direction_ * dl <= -kDirectionFaultCounts) {
            enterFault("direction_mismatch_left", now, sink);
        } else if (straight && direction_ * dr <= -kDirectionFaultCounts) {
            enterFault("direction_mismatch_right", now, sink);
        } else if (absf(cps_l_) > kOverSpeedCps || absf(cps_r_) > kOverSpeedCps) {
            enterFault("over_speed", now, sink);
        } else if (kind_ == RunKind::Pwm && elapsed >= kNoMotionCheckMs && absi(dl) < kNoMotionMinCounts) {
            enterFault("no_encoder_motion_left", now, sink);
        } else if (kind_ == RunKind::Pwm && elapsed >= kNoMotionCheckMs && absi(dr) < kNoMotionMinCounts) {
            enterFault("no_encoder_motion_right", now, sink);
        } else if (elapsed >= duration_ms_) {
            endRun(kind_ == RunKind::Pwm ? "DURATION_DONE" : "EXTERNAL_TIMEOUT", now, sink);
        }
    }

    // Stop response: report once both wheels have been still for kStillMs.
    if ((state_ == State::Post || state_ == State::Fault || state_ == State::Estop) &&
        stop_ms_ != 0 && !still_reported_ && enc_ok_ && now - last_change_ms_ >= kStillMs) {
        still_reported_ = true;
        char d[96];
        std::snprintf(d, sizeof(d), "since_stop_ms=%lu;last_motion_ms=%lu;coast_l=%ld;coast_r=%ld",
                      static_cast<unsigned long>(now - stop_ms_),
                      static_cast<unsigned long>(last_change_ms_ > stop_ms_ ? last_change_ms_ - stop_ms_ : 0),
                      static_cast<long>(enc_l_ - stop_l_), static_cast<long>(enc_r_ - stop_r_));
        event(sink, now, "STILL", d);
    }

    if (state_ == State::Post && now - stop_ms_ >= kPostWindowMs) {
        state_ = State::Disarmed;
        owner_ = Channel::None;
        event(sink, now, "DISARMED", "post_window_done");
    }
    if (state_ != State::Running) commanded_ = {};
    else if (kind_ != RunKind::Pwm) commanded_ = {0, 0, false};
    return commanded_;
}

void Core::afterMotorWrite(bool ok, const MotorCommand& written, std::uint32_t now_ms, Sink& sink) {
    motor_ok_ = ok;
    if (ok) {
        sent_ = written;
        return;
    }
    if (state_ == State::Running) enterFault("motor_write_failed", now_ms, sink);
}

void Core::externalFinished(const char* reason, std::uint32_t now_ms, Sink& sink) {
    if (state_ == State::Running && kind_ != RunKind::Pwm) endRun(reason, now_ms, sink);
}

void Core::externalFailed(const char* reason, std::uint32_t now_ms, Sink& sink) {
    if (state_ == State::Running && kind_ != RunKind::Pwm) enterFault(reason, now_ms, sink);
}

void Core::telemetryNow(std::uint32_t now_ms, Sink& sink) {
    char buf[200];
    const bool active = state_ == State::Running || state_ == State::Post;
    std::snprintf(buf, sizeof(buf),
                  "T,%lu,%lu,%s,%d,%d,%d,%d,%d,%d,%d,%ld,%ld,%ld,%ld,%.1f,%.1f,%lu,%s",
                  static_cast<unsigned long>(now_ms), static_cast<unsigned long>(test_id_),
                  stateName(state_), direction_, commanded_.left, commanded_.right, sent_.left,
                  sent_.right, motor_ok_ ? 1 : 0, enc_ok_ ? 1 : 0, static_cast<long>(enc_l_),
                  static_cast<long>(enc_r_), static_cast<long>(test_id_ ? enc_l_ - base_l_ : 0),
                  static_cast<long>(test_id_ ? enc_r_ - base_r_ : 0), static_cast<double>(cps_l_),
                  static_cast<double>(cps_r_),
                  static_cast<unsigned long>(active || state_ == State::Fault ? now_ms - run_start_ms_ : 0),
                  fault_);
    sink.broadcast(buf);
    last_telemetry_ms_ = now_ms;
}

void Core::maybeTelemetry(std::uint32_t now_ms, Sink& sink) {
    const bool fast = state_ == State::Running || state_ == State::Post;
    const std::uint32_t period = fast ? 20 : 500;
    if (now_ms - last_telemetry_ms_ >= period) telemetryNow(now_ms, sink);
}

}  // namespace straight_test
