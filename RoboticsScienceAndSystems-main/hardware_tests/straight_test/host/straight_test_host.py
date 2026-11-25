#!/usr/bin/env python3
"""Host logger for the StampC3 straight FORWARD / REVERSE hardware test.

Talks to hardware_tests/straight_test firmware over USB serial (pyserial; the
host Python 3.14 has pyserial 3.5) or over WiFi TCP (AP "StraightTest",
192.168.4.1:80, stdlib only).

Every run needs an interactive confirmation typed by the operator; the script
never chains motions on its own. Raw lines are always kept.

  check   : no motion. ID, STOP, read static telemetry for 2 s.
  air     : Phase 3. wheels lifted. STOP -> FWD 0.5 s -> STOP 1 s -> REV 0.5 s -> STOP.
  ground  : Phase 4. one FWD or REV run, then asks for independent measurements.

Examples (PowerShell, from RoboticsScienceAndSystems-main):
  python hardware_tests/straight_test/host/straight_test_host.py check --serial COM3
  python hardware_tests/straight_test/host/straight_test_host.py air --serial COM3 --pwm 30
  python hardware_tests/straight_test/host/straight_test_host.py ground --tcp --dir fwd --pwm 30 --ms 1500 --trial 1
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import os
import queue
import socket
import sys
import threading
import time
from pathlib import Path

# --------------------------------------------------------------------------
# Model predictions recorded as "target" data next to every run.
# Both models come from earlier measurements; neither has reverse ground data.
MM_PER_COUNT = 2 * 3.141592653589793 * 16.0 / 358.3   # nominal r = 16 mm (uncalibrated)

def pred_ground_forward_mm_s(pwm_abs: float) -> tuple[float, float]:
    """controldata/ STRAIGHT phase, elapsed >= 600 ms, 81,466 samples, PWM 28..35 (1-99 pct)."""
    return 2.911 * pwm_abs + 0.34, 3.077 * pwm_abs - 5.95

def pred_spin_cal_mm_s(pwm_abs: float) -> tuple[float, float]:
    """data/转速（正常）.csv: left measured at +40..+200, right at -40..-200 (|PWM| fit)."""
    return ((13.955 * pwm_abs - 72.34) * MM_PER_COUNT,
            (13.505 * pwm_abs - 59.19) * MM_PER_COUNT)

PING_PERIOD_S = 0.05
PWM_MIN, PWM_MAX = 20, 100
STATIC_TOL_COUNTS = 2   # 0.56 mm at nominal r
TEL_COLS = ["t_ms", "test_id", "state", "dir", "cmd_pwm_l", "cmd_pwm_r", "sent_pwm_l",
            "sent_pwm_r", "motor_ok", "enc_ok", "enc_l", "enc_r", "d_l", "d_r", "cps_l",
            "cps_r", "elapsed_ms", "fault"]


class Link:
    """Line transport with a background reader and a raw log."""

    def __init__(self, args, raw_path: Path):
        self.q: "queue.Queue[tuple[float,str]]" = queue.Queue()
        self.raw = open(raw_path, "a", encoding="utf-8", newline="")
        self.lock = threading.Lock()
        self.alive = True
        self.stop_on_close = True
        if args.tcp:
            self.sock = socket.create_connection((args.host, args.port), timeout=3)
            self.sock.settimeout(0.2)
            self.kind = "tcp"
        else:
            try:
                import serial  # pyserial
            except ImportError:
                sys.exit("pyserial missing: pip install pyserial "
                         "or use --tcp")
            s = serial.Serial()
            s.port, s.baudrate, s.timeout = args.serial, 115200, 0.2
            s.dtr = False   # do not hold the ESP32 in reset / boot mode
            s.rts = False
            s.open()
            self.ser = s
            self.kind = "serial"
        self.t = threading.Thread(target=self._reader, daemon=True)
        self.t.start()

    def _log(self, direction: str, line: str):
        with self.lock:
            self.raw.write(f"{time.time():.4f}\t{direction}\t{line}\n")
            self.raw.flush()

    def _reader(self):
        buf = b""
        while self.alive:
            try:
                data = (self.sock.recv(4096) if self.kind == "tcp"
                        else self.ser.read(self.ser.in_waiting or 1))
            except socket.timeout:
                continue
            except Exception as e:  # noqa: BLE001
                self._log("ERR", f"reader: {e!r}")
                self.q.put((time.time(), "#LINK_LOST"))
                return
            if self.kind == "tcp" and data == b"":
                self.q.put((time.time(), "#LINK_LOST"))
                return
            buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").strip("\r")
                self._log("RX", line)
                self.q.put((time.time(), line))

    def send(self, line: str):
        self._log("TX", line)
        data = (line + "\n").encode()
        if self.kind == "tcp":
            self.sock.sendall(data)
        else:
            self.ser.write(data)

    def close(self):
        if self.stop_on_close:
            try:
                self.send("STOP")
            except Exception:  # noqa: BLE001
                pass
        self.alive = False
        time.sleep(0.3)
        (self.sock if self.kind == "tcp" else self.ser).close()
        self.raw.close()


class Session:
    def __init__(self, args):
        stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.dir = Path(args.out) / f"{stamp}_{args.mode}"
        self.dir.mkdir(parents=True, exist_ok=False)
        self.link = Link(args, self.dir / "raw_log.txt")
        self.tel = open(self.dir / "telemetry.csv", "w", newline="", encoding="utf-8")
        self.telw = csv.writer(self.tel)
        self.telw.writerow(["host_time_s"] + TEL_COLS)
        self.ev = open(self.dir / "events.csv", "w", newline="", encoding="utf-8")
        self.evw = csv.writer(self.ev)
        self.evw.writerow(["host_time_s", "t_ms", "test_id", "event", "detail"])
        self.rows: list[dict] = []        # parsed telemetry
        self.events: list[dict] = []
        self.replies: list[str] = []
        self.link_lost = False
        meta = {k: v for k, v in vars(args).items()}
        meta["started"] = stamp
        meta["mm_per_count_nominal"] = MM_PER_COUNT
        (self.dir / "session.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")

    def pump(self, duration_s: float = 0.0, until=None, ping: bool = False) -> bool:
        end = time.time() + duration_s
        next_ping = 0.0
        while True:
            now = time.time()
            if ping and now >= next_ping:
                self.link.send("PING")
                next_ping = now + PING_PERIOD_S
            try:
                ht, line = self.link.q.get(timeout=0.02)
            except queue.Empty:
                ht, line = None, None
            if line is not None:
                self._dispatch(ht, line)
                if until is not None and until(line):
                    return True
            if self.link_lost:
                return False
            if time.time() >= end:
                return until is None

    def _dispatch(self, ht: float, line: str):
        if line == "#LINK_LOST":
            self.link_lost = True
            print("!! link lost (firmware heartbeat will stop the motors)")
            return
        if line.startswith("T,"):
            parts = line.split(",")[1:]
            if len(parts) == len(TEL_COLS):
                self.telw.writerow([f"{ht:.4f}"] + parts)
                self.rows.append(dict(zip(TEL_COLS, parts)))
        elif line.startswith("E,"):
            p = line.split(",", 4)
            if len(p) == 5:
                self.evw.writerow([f"{ht:.4f}", p[1], p[2], p[3], p[4]])
                self.events.append({"t_ms": p[1], "test_id": p[2], "event": p[3], "detail": p[4]})
                print(f"   event {p[3]} {p[4]}")
        elif line.startswith(("ACK", "ERR")):
            self.replies.append(line)
            if not line.startswith("ACK PING"):
                print(f"   {line}")

    def command(self, line: str, expect: str, timeout: float = 1.0, ping=False) -> str | None:
        n = len(self.replies)
        self.link.send(line)
        ok = self.pump(timeout, until=lambda l: l.startswith(("ACK", "ERR")) and len(self.replies) > n,
                       ping=ping)
        if not ok or len(self.replies) <= n:
            return None
        r = self.replies[-1]
        return r if r.startswith(expect) else None

    def stop(self):
        for _ in range(3):
            if self.command("STOP", "ACK STOP"):
                return True
        print("!! STOP not acknowledged - use the 3pi+ power switch / lift the robot")
        return False

    def close(self):
        self.link.close()
        self.tel.close()
        self.ev.close()


YES = False

def confirm(prompt: str, word: str) -> bool:
    print(prompt)
    if YES:
        print(f"   --yes given: operator confirmation recorded in chat ({word})")
        return True
    try:
        ans = input(f"Type {word} to continue, anything else aborts: ").strip()
    except EOFError:
        return False
    return ans == word


def static_check(s: Session, seconds=1.0) -> dict:
    s.command("TELEM", "ACK TELEM")
    n0 = len(s.rows)
    s.pump(seconds)
    s.command("TELEM", "ACK TELEM")
    win = s.rows[n0 - 1 if n0 else 0:]
    if not win:
        return {"ok": False, "why": "no telemetry"}
    first, last = win[0], win[-1]
    dl = int(last["enc_l"]) - int(first["enc_l"])
    dr = int(last["enc_r"]) - int(first["enc_r"])
    # A stopped wheel can still show +-1 count of encoder edge jitter.
    ok = (abs(dl) <= STATIC_TOL_COUNTS and abs(dr) <= STATIC_TOL_COUNTS
          and last["sent_pwm_l"] == "0" and last["sent_pwm_r"] == "0"
          and last["enc_ok"] == "1")
    res = {"ok": ok, "enc_l": last["enc_l"], "enc_r": last["enc_r"], "drift_l": dl, "drift_r": dr,
           "sent_pwm": (last["sent_pwm_l"], last["sent_pwm_r"]), "state": last["state"],
           "enc_ok": last["enc_ok"], "motor_ok": last["motor_ok"]}
    print(f"   static check: {res}")
    return res


def do_run(s: Session, direction: str, pwm: int, ms: int, label: str) -> dict:
    cmd = "FWD" if direction == "fwd" else "REV"
    if not s.command("ARM", "ACK ARM"):
        return {"label": label, "error": "ARM refused"}
    t0 = time.time()
    ack = s.command(f"{cmd} {pwm} {ms}", f"ACK {cmd}", ping=True)
    if not ack:
        s.stop()
        return {"label": label, "error": f"{cmd} refused: {s.replies[-1] if s.replies else 'none'}"}
    test_id = int(ack.split("test_id=")[1].split()[0])
    # Keep the heartbeat alive until the run ends, then log the POST window.
    s.pump(ms / 1000 + 1.0, ping=True,
           until=lambda l: l.startswith("E,") and ("," + str(test_id) + ",END," in l
                                                    or "," + str(test_id) + ",FAULT," in l
                                                    or ",ESTOP," in l))
    s.pump(1.7, ping=True,
           until=lambda l: l.startswith("E,") and ",DISARMED," in l)
    s.pump(0.1)
    return summarize(s, test_id, direction, pwm, ms, label, time.time() - t0)


def do_stop_cmd_test(s: Session, pwm: int) -> dict:
    """FWD for up to 2000 ms, explicit STOP command after ~300 ms."""
    if not s.command("ARM", "ACK ARM"):
        return {"label": "air_stop_cmd", "error": "ARM refused"}
    t0 = time.time()
    ack = s.command(f"FWD {pwm} 2000", "ACK FWD", ping=True)
    if not ack:
        s.stop()
        return {"label": "air_stop_cmd", "error": "FWD refused"}
    test_id = int(ack.split("test_id=")[1].split()[0])
    both = lambda: {e["detail"][:1] for e in s.events
                    if e["test_id"] == str(test_id) and e["event"] == "FIRST_COUNT"} >= {"L", "R"}
    t_wait = time.time() + 1.2
    while time.time() < t_wait and not both():
        s.pump(0.05, ping=True)
    s.pump(0.2, ping=True)                  # let them spin up a little
    t_stop = time.time()
    s.link.send("STOP")
    s.pump(1.2, until=lambda l: l.startswith("E,") and ",DISARMED," in l)
    s.pump(0.1)
    r = summarize(s, test_id, "fwd", pwm, 2000, "air_stop_cmd", time.time() - t0)
    r["host_stop_sent_after_s"] = round(t_stop - t0, 3)
    r["stop_cmd_pass"] = bool(r.get("end") and r["end"].startswith("STOP_CMD") and r.get("still"))
    return r


def do_heartbeat_test(s: Session, pwm: int) -> dict:
    """FWD for up to 2000 ms, then the host goes silent: firmware must stop itself."""
    if not s.command("ARM", "ACK ARM"):
        return {"label": "air_heartbeat_loss", "error": "ARM refused"}
    t0 = time.time()
    ack = s.command(f"FWD {pwm} 2000", "ACK FWD", ping=True)
    if not ack:
        s.stop()
        return {"label": "air_heartbeat_loss", "error": "FWD refused"}
    test_id = int(ack.split("test_id=")[1].split()[0])
    both = lambda: {e["detail"][:1] for e in s.events
                    if e["test_id"] == str(test_id) and e["event"] == "FIRST_COUNT"} >= {"L", "R"}
    t_wait = time.time() + 1.0
    while time.time() < t_wait and not both():
        s.pump(0.05, ping=True)
    s.pump(1.5)                     # then no PING on purpose
    r = summarize(s, test_id, "fwd", pwm, 2000, "air_heartbeat_loss", time.time() - t0)
    r["heartbeat_pass"] = bool(r.get("fault") == "heartbeat_timeout" and r.get("still"))
    s.stop()                        # clears the latched FAULT
    return r


def do_diag(s: Session, label: str) -> str:
    r = s.command("DIAG", "ACK DIAG", timeout=1.0) or "no DIAG reply"
    (s.dir / f"diag_{label}.txt").write_text(r + "\n", encoding="utf-8")
    return r


def do_external(s: Session, cmdline: str, label: str, max_s: float) -> dict:
    """HELPER / SELFTEST: the 32U4 middleware drives the motors itself."""
    if not s.command("ARM", "ACK ARM"):
        return {"label": label, "error": "ARM refused"}
    t0 = time.time()
    verb = cmdline.split()[0]
    ack = s.command(cmdline, f"ACK {verb}", ping=True)
    if not ack:
        s.stop()
        return {"label": label, "error": f"{verb} refused: {s.replies[-1] if s.replies else 'none'}"}
    test_id = int(ack.split("test_id=")[1].split()[0])
    s.pump(max_s, ping=True,
           until=lambda l: l.startswith("E,") and ("," + str(test_id) + ",END," in l
                                                    or "," + str(test_id) + ",FAULT," in l
                                                    or ",ESTOP," in l))
    s.pump(1.3, ping=True, until=lambda l: l.startswith("E,") and ",DISARMED," in l)
    s.pump(0.1)
    rows = [r for r in s.rows if r["test_id"] == str(test_id)]
    ev = [e for e in s.events if e["test_id"] == str(test_id)]
    out = {"label": label, "test_id": test_id, "command": cmdline,
           "events": [f"{e['event']}:{e['detail']}" for e in ev],
           "d_l_counts_total": int(rows[-1]["d_l"]) if rows else None,
           "d_r_counts_total": int(rows[-1]["d_r"]) if rows else None,
           "max_abs_cps_l": max((abs(float(r["cps_l"])) for r in rows), default=None),
           "max_abs_cps_r": max((abs(float(r["cps_r"])) for r in rows), default=None),
           "host_wall_s": round(time.time() - t0, 2)}
    out["wheels_moved"] = bool(rows and (abs(int(rows[-1]["d_l"])) >= 3 or abs(int(rows[-1]["d_r"])) >= 3))
    print("   summary:", json.dumps(out, ensure_ascii=False))
    return out


def do_dump(s: Session):
    """Download the on-car offline log and turn it into CSV + per-run summaries."""
    n0 = len(s.rows)
    s.link.send("DUMP")
    ok = s.pump(40.0, until=lambda l: l.startswith("ACK DUMP END"))
    begin = next((r for r in s.replies if r.startswith("ACK DUMP BEGIN")), "none")
    print("   dump:", begin, "complete" if ok else "INCOMPLETE")
    results = []
    starts = [e for e in s.events if e["event"] == "START"]
    for e in starts:
        det = e["detail"]
        tid = int(e["test_id"])
        if det.startswith(("FWD", "REV")):
            kv = dict(x.split("=") for x in det.split(";")[1:] if "=" in x)
            direction = "fwd" if det.startswith("FWD") else "rev"
            results.append(summarize(s, tid, direction, abs(int(kv["pwm_l"])), int(kv["ms"]),
                                     f"offline_{direction}_{tid}", 0.0))
        else:
            ev = [f"{x['event']}:{x['detail']}" for x in s.events if x["test_id"] == str(tid)]
            rows = [r for r in s.rows if r["test_id"] == str(tid)]
            results.append({"label": f"offline_{det.split(';')[0].lower()}_{tid}", "test_id": tid,
                            "events": ev,
                            "d_l_counts_total": int(rows[-1]["d_l"]) if rows else None,
                            "d_r_counts_total": int(rows[-1]["d_r"]) if rows else None})
    auto = [f"{e['event']}:{e['detail']}" for e in s.events if e["event"].startswith(("AUTO", "LOG_"))]
    (s.dir / "auto_events.json").write_text(json.dumps(auto, indent=2), encoding="utf-8")
    end = next((a for a in auto if a.startswith("AUTO_END")), "AUTO_END:missing")
    print("DUMP_RESULT:", end, "| runs:", len(results), "| telemetry rows:", len(s.rows) - n0)
    write_summary(s, results)


def summarize(s: Session, test_id, direction, pwm, ms, label, host_s) -> dict:
    rows = [r for r in s.rows if r["test_id"] == str(test_id)]
    ev = [e for e in s.events if e["test_id"] == str(test_id)]
    def evd(name, key=None):
        for e in ev:
            if e["event"] == name and (key is None or e["detail"].startswith(key)):
                return e["detail"]
        return None
    run = [r for r in rows if r["state"] == "RUNNING"]
    sign = 1 if direction == "fwd" else -1
    out = {"label": label, "test_id": test_id, "direction": direction,
           "target_pwm_l": sign * pwm, "target_pwm_r": sign * pwm, "target_ms": ms,
           "pred_ground_fwd_mm_s_l": round(pred_ground_forward_mm_s(pwm)[0], 1),
           "pred_ground_fwd_mm_s_r": round(pred_ground_forward_mm_s(pwm)[1], 1),
           "pred_spin_cal_mm_s_l": round(pred_spin_cal_mm_s(pwm)[0], 1),
           "pred_spin_cal_mm_s_r": round(pred_spin_cal_mm_s(pwm)[1], 1),
           "prediction_note": ("forward ground data" if direction == "fwd" else
                               "EXTRAPOLATED: no reverse ground data; |PWM| model used"),
           "host_wall_s": round(host_s, 2)}
    if run:
        out["sent_pwm_l_values"] = sorted({r["sent_pwm_l"] for r in run})
        out["sent_pwm_r_values"] = sorted({r["sent_pwm_r"] for r in run})
        out["run_elapsed_ms_last"] = int(run[-1]["elapsed_ms"])
        half = [r for r in run if int(r["elapsed_ms"]) >= ms / 2]
        if half:
            cl = sum(float(r["cps_l"]) for r in half) / len(half)
            cr = sum(float(r["cps_r"]) for r in half) / len(half)
            out["steady_cps_l"] = round(cl, 1)
            out["steady_cps_r"] = round(cr, 1)
            out["steady_mm_s_l_nominal_r16"] = round(cl * MM_PER_COUNT, 1)
            out["steady_mm_s_r_nominal_r16"] = round(cr * MM_PER_COUNT, 1)
    if rows:
        last = rows[-1]
        out["d_l_counts_total"] = int(last["d_l"])
        out["d_r_counts_total"] = int(last["d_r"])
        out["enc_dist_l_mm_nominal"] = round(int(last["d_l"]) * MM_PER_COUNT, 1)
        out["enc_dist_r_mm_nominal"] = round(int(last["d_r"]) * MM_PER_COUNT, 1)
        out["encoder_sign_ok"] = (sign * int(last["d_l"]) > 0 and sign * int(last["d_r"]) > 0)
    out["first_count_l"] = evd("FIRST_COUNT", "L")
    out["first_count_r"] = evd("FIRST_COUNT", "R")
    out["end"] = evd("END")
    out["fault"] = evd("FAULT")
    out["estop"] = evd("ESTOP")
    out["still"] = evd("STILL")
    out["telemetry_rows"] = len(rows)
    print("   summary:", json.dumps(out, ensure_ascii=False))
    return out


def write_summary(s: Session, results: list[dict], name="runs_summary.csv"):
    if not results:
        return
    keys: list[str] = []
    for r in results:
        for k in r:
            if k not in keys:
                keys.append(k)
    with open(s.dir / name, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in results:
            w.writerow({k: (json.dumps(v, ensure_ascii=False) if isinstance(v, (list, dict)) else v)
                        for k, v in r.items()})


def ask_float(prompt: str) -> str:
    v = input(f"  {prompt} (blank = not measured): ").strip()
    if v == "":
        return ""
    try:
        float(v)
        return v
    except ValueError:
        print("   not a number; stored as text")
        return v


def main():
    ap = argparse.ArgumentParser(fromfile_prefix_chars="@")
    ap.add_argument("mode", choices=["check", "air", "ground", "chain", "auto-arm", "dump"])
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--serial", help="COM port, e.g. COM6")
    g.add_argument("--tcp", action="store_true", help="WiFi AP StraightTest")
    ap.add_argument("--host", default="192.168.4.1")
    ap.add_argument("--port", type=int, default=80)
    ap.add_argument("--pwm", type=int, default=30)
    ap.add_argument("--ms", type=int, default=500)
    ap.add_argument("--dir", choices=["fwd", "rev"])
    ap.add_argument("--trial", type=int, default=0)
    ap.add_argument("--program", default="AIR", help="auto-arm: AIR | SELFTEST | 'FWD p ms' | 'REV p ms'")
    ap.add_argument("--yes", action="store_true",
                    help="operator confirmed in chat (non-interactive runner)")
    ap.add_argument("--operator-note", default="")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parent.parent / "runs"))
    args = ap.parse_args()
    if not (PWM_MIN <= args.pwm <= PWM_MAX):
        sys.exit(f"--pwm must be {PWM_MIN}..{PWM_MAX} (firmware refuses others)")

    global YES
    YES = args.yes
    s = Session(args)
    print(f"session folder: {s.dir}")
    results: list[dict] = []
    try:
        s.pump(1.5)
        ident = None
        for _ in range(4):
            ident = s.command("ID", "ACK ID straight_test", timeout=1.0)
            if ident:
                break
            s.pump(1.0)
        if not ident:
            print("ID_RESULT: FAIL firmware did not answer ID as straight_test")
            return
        if "team_ok=0" in ident:
            print("ID_RESULT: FAIL team-name registration was not acknowledged by the 32U4")
            return
        if args.mode == "dump":
            do_dump(s)
            return
        s.stop()
        s.pump(0.3)
        st = static_check(s, 2.0 if args.mode == "check" else 1.0)
        (s.dir / "static_check.json").write_text(json.dumps(st, indent=2), encoding="utf-8")
        if args.mode == "check":
            return
        if args.mode == "auto-arm":
            if not st["ok"]:
                print("AUTO_ARM_RESULT: FAIL static check")
                return
            r = s.command("AUTO " + args.program, "ACK AUTO", timeout=1.5)
            print("AUTO_ARM_RESULT:", "OK " + r if r else "FAIL " + (s.replies[-1] if s.replies else "no reply"))
            s.link.stop_on_close = False      # STOP would cancel the loaded program
            return
        if not st["ok"]:
            print("!! static check failed - aborting before any motion")
            return

        if args.mode == "air":
            if not confirm("\nAIR TEST: both wheels OFF the ground, operator can cut motor power at once.\n"
                           "Sequence: FWD +%d %d ms, stop 1000 ms, REV -%d %d ms, STOP, then\n"
                           "STOP-command check and heartbeat-loss check (FWD +%d)." %
                           (args.pwm, args.ms, args.pwm, args.ms, args.pwm), "LIFTED"):
                return
            verdict = []
            def clean(r, need_sign=True):
                return not (r.get("error") or r.get("fault") or r.get("estop")) and r.get("still") \
                    and (r.get("encoder_sign_ok") or not need_sign)
            results.append(do_run(s, "fwd", args.pwm, args.ms, "air_fwd"))
            if not clean(results[-1]):
                verdict.append("ABORT: forward air run not clean (fault / sign / no stop confirmation)")
            else:
                results.append(do_run(s, "rev", args.pwm, args.ms, "air_rev"))
                if not clean(results[-1]):
                    verdict.append("ABORT: reverse air run not clean (fault / sign / no stop confirmation)")
            s.stop()
            st2 = static_check(s, 1.0)
            if not st2["ok"]:
                verdict.append("ABORT: wheels/encoders not static after STOP")
            if not verdict:
                results.append(do_stop_cmd_test(s, args.pwm))
                if not results[-1].get("stop_cmd_pass"):
                    verdict.append("ABORT: STOP command check failed")
            if not verdict:
                results.append(do_heartbeat_test(s, args.pwm))
                if not results[-1].get("heartbeat_pass"):
                    verdict.append("ABORT: heartbeat-loss check failed")
            s.stop()
            st3 = static_check(s, 1.0)
            if not st3["ok"]:
                verdict.append("ABORT: not static at end")
            final = "AIR_RESULT: PASS" if not verdict else "AIR_RESULT: " + " | ".join(verdict)
            print(final)
            (s.dir / "verdict.txt").write_text(final + "\n", encoding="utf-8")

        if args.mode == "chain":
            if not confirm("\nDRIVE-CHAIN DIAGNOSTIC (wheels lifted): DIAG, HELPER +30 mm (32U4 internal PWM),\n"
                           "DIAG, SELFTEST (~2 s in-place spin, 32U4 internal PWM), DIAG.", "LIFTED"):
                return
            notes = {"diag_before": do_diag(s, "before")}
            results.append(do_external(s, "HELPER 30", "chain_helper_fwd_30mm", 3.0))
            s.stop(); s.pump(0.5)
            notes["diag_after_helper"] = do_diag(s, "after_helper")
            results.append(do_external(s, "SELFTEST", "chain_selftest", 4.0))
            s.stop(); s.pump(0.5)
            notes["diag_after_selftest"] = do_diag(s, "after_selftest")
            st = static_check(s, 1.0)
            notes["static_after"] = st
            (s.dir / "chain_notes.json").write_text(json.dumps(notes, indent=2), encoding="utf-8")
            moved = [r["label"] for r in results if r.get("wheels_moved")]
            final = f"CHAIN_RESULT: moved={moved} static_after_ok={st['ok']}"
            print(final)
            (s.dir / "verdict.txt").write_text(final + "\n", encoding="utf-8")

        if args.mode == "ground":
            if args.dir is None:
                sys.exit("--dir fwd|rev required")
            if not confirm(f"\nGROUND trial {args.trial}: {args.dir.upper()} PWM {args.pwm} for "
                           f"{args.ms} ms (~{pred_ground_forward_mm_s(args.pwm)[0] * args.ms / 1000:.0f} mm "
                           "predicted). Area clear, start mark set, hand ready?", "GO"):
                return
            r = do_run(s, args.dir, args.pwm, args.ms, f"ground_{args.dir}_{args.trial}")
            s.stop()
            r["trial"] = args.trial
            st2 = static_check(s, 1.0)
            ok = (not (r.get("error") or r.get("fault") or r.get("estop")) and r.get("still")
                  and r.get("encoder_sign_ok") and st2["ok"])
            final = "GROUND_RESULT: PASS" if ok else "GROUND_RESULT: ABORT"
            print(final)
            (s.dir / "verdict.txt").write_text(final + "\n", encoding="utf-8")
            if YES:
                r["manual_note"] = "independent measurements recorded separately (manual_measurements.csv)"
                results.append(r)
                return
            print("\nIndependent measurements (tape / ruler / marks, NOT encoder):")
            r["manual_distance_mm"] = ask_float("actual centre travel along start heading, mm")
            r["manual_lateral_offset_mm"] = ask_float("lateral offset, + = left of start line, mm")
            r["manual_heading_deg"] = ask_float("heading change, + = CCW/left, deg")
            r["manual_coast_mm"] = ask_float("travel after the stop command, mm (if marked/video)")
            r["manual_method"] = input("  measurement method (e.g. tape+pen marks, video): ").strip()
            r["notes"] = input("  notes / anomalies: ").strip()
            results.append(r)
    except KeyboardInterrupt:
        print("\nCtrl-C: sending STOP")
        s.stop()
    finally:
        write_summary(s, results)
        s.close()
        print(f"saved in {s.dir}")


if __name__ == "__main__":
    main()
