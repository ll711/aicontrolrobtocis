// Desktop stand-in for the robot: runs the real StraightTestCore behind a TCP
// socket with simulated encoders (Linux/POSIX). For protocol / host-script
// testing only -- it says nothing about real motor dynamics.
// Build: g++ -std=c++17 -I../src fake_robot_tcp.cpp ../src/StraightTestCore.cpp -o fake_robot
// Run:   ./fake_robot <port> [right_sign]
#include "StraightTestCore.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>
#include <string>
#include <thread>

using namespace straight_test;

static int client = -1;
struct NetSink : Sink {
    void send(const char* l) {
        if (client < 0) return;
        std::string s = std::string(l) + "\n";
        ::send(client, s.data(), s.size(), MSG_NOSIGNAL);
    }
    void reply(Channel, const char* l) override { send(l); }
    void broadcast(const char* l) override { send(l); }
};

int main(int argc, char** argv) {
    const int port = argc > 1 ? std::atoi(argv[1]) : 18080;
    const int right_sign = argc > 2 ? std::atoi(argv[2]) : 1;
    int srv = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in a{};
    a.sin_family = AF_INET; a.sin_port = htons(port); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(srv, reinterpret_cast<sockaddr*>(&a), sizeof(a)) || listen(srv, 1)) { perror("bind"); return 1; }
    fcntl(srv, F_SETFL, O_NONBLOCK);
    Core core; NetSink sink;
    double l = 1234, r = -77;      // arbitrary non-zero absolute counts
    MotorCommand last{};
    std::uint32_t gen = 0; std::string buf;
    int ext_kind = 0; std::uint32_t ext_t0 = 0;
    const auto t0 = std::chrono::steady_clock::now();
    std::uint32_t last_ms = 0;
    for (;;) {
        const auto now = static_cast<std::uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - t0).count()) + 1000;
        if (client < 0) {
            int c = accept(srv, nullptr, nullptr);
            if (c >= 0) { client = c; fcntl(client, F_SETFL, O_NONBLOCK); ++gen; buf.clear();
                          sink.send("ACK HELLO straight_test v1 (fake)"); }
        } else {
            char tmp[512];
            ssize_t n = recv(client, tmp, sizeof(tmp), 0);
            if (n == 0) { close(client); client = -1; }
            else if (n > 0) {
                buf.append(tmp, n);
                size_t p;
                while ((p = buf.find('\n')) != std::string::npos) {
                    std::string line = buf.substr(0, p); buf.erase(0, p + 1);
                    if (!line.empty() && line.back() == '\r') line.pop_back();
                    if (line == "DIAG") { sink.send("ACK DIAG fake"); continue; }
                    core.handleLine(Channel::Tcp, line.c_str(), now, sink);
                    const ExternalRequest er = core.takeExternalRequest();
                    if (er.pending) { ext_kind = (int)er.kind; ext_t0 = now; }
                    if (core.mustBeStopped()) last = {};
                }
            }
        }
        if (now - last_ms >= 10) {
            last_ms = now;
            // first-order lag + 40 ms dead time-ish: wheels follow 3.0 mm/s per PWM
            static double vl = 0, vr = 0;
            const double cps_per_pwm = 3.0 / (2 * 3.14159265 * 16 / 358.3);
            vl += (last.left * cps_per_pwm - vl) * 0.15;
            vr += (right_sign * last.right * cps_per_pwm - vr) * 0.15;
            if (last.left == 0 && std::abs(vl) < 20) vl = 0;
            if (last.right == 0 && std::abs(vr) < 20) vr = 0;
            l += vl * 0.01; r += vr * 0.01;
            Inputs in; in.now_ms = now; in.encoders_ok = true;
            in.enc_left = static_cast<std::int32_t>(l); in.enc_right = static_cast<std::int32_t>(r);
            in.tcp_connected = client >= 0; in.tcp_generation = gen;
            if (ext_kind && core.state() == State::Running && now - ext_t0 > 800) {
                core.externalFinished(ext_kind == 1 ? "HELPER_COMPLETE" : "SELFTEST_COMPLETE", now, sink);
                ext_kind = 0;
            }
            if (ext_kind && core.state() == State::Running) { l += ext_kind == 1 ? 3 : 3; r += ext_kind == 1 ? 3 : -3; }
            last = core.step(in, sink);
            if (!last.write) last = {};
            core.afterMotorWrite(true, last, now, sink);
            core.maybeTelemetry(now, sink);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}
