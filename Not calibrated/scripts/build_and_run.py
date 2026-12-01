#!/usr/bin/env python3
"""Build the headless Digital Twin from the frozen copy in simulation/src and run
(1) the closed-loop seven-route experiments for both twins and
(2) the open-loop replay of the 2026-11-26 physical commands through both twin plants.

Nothing outside the 'Not calibrated' folder is read at run time except the JDK.
  python scripts/build_and_run.py build
  python scripts/build_and_run.py closed     [--twins uncalibrated,calibrated] [--conds native,fw1126,combined,combined_stress]
  python scripts/build_and_run.py replay
"""
import argparse, json, shlex, subprocess, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "simulation/src"
BUILD = ROOT / "simulation/build"
CONF = ROOT / "configurations"
ROUTES = ROOT / "odometry_data/route_vertices.csv"
PHYS = ROOT / "odometry_data/physical_seven_routes_20261126"
RAW = ROOT / "results/raw"
OUT_ROOT = RAW  # --out-root moves the closed-loop output (used for the determinism re-run)

# Physical windows (first non-zero command .. first double-zero stop), taken unchanged from
# Assessment2_Group42_Report/final/scripts/seven_routes.py (used for the 2026-11-26 analysis).
WINDOWS = {
    "square": ("physical-closed-square.csv", 66406, 77395),
    "left_angle": ("physical-left_angle.csv", 141255, 146091),
    "s_curve": ("physical-s_curve.csv", 581159, 591636),
    "straight": ("physical-straight.csv", 456411, 458535),
    "crossing": ("physical-crossing.csv", 1240894, 1251491),
    "reverse": ("physical- reverse.csv", 3881, 6909),
    "rotate_start": ("physical-rotate_start.csv", 201679, 204701),
}
EXTRA = {
    "native": {},
    "fw1126": {"est.radius": 16.0, "est.separation": 90.0},
    "combined": {"pert.reverseMirror": 0.9, "pert.actuationDelayMs": 50, "pert.leftGain": 1.059},
    "combined_stress": {"pert.reverseMirror": 0.9, "pert.actuationDelayMs": 50, "pert.leftGain": 1.059,
                        "pert.yawNoiseDeg": 1.0, "pert.xyNoiseMm": 0.5, "pert.slipProb": 0.2, "pert.slipMax": 0.3,
                        "pert.yawDriftDegS": 0.5},
}
# Physical environment (= simulation/gui/DigitalTwin/PhysicalEnvironment.java, checked identical by
# scripts/check_gui_equivalence.py): measured motor map + dead-zone wheels + 50 ms actuation delay +
# left/right 1.059 + reverse 0.9 + encoder-count odometry. Profile "data" = dead-zone medians of the team
# route logs; "s1130" = load-dependent lower bounds of the 2026-11-30 logs.
PHYS_ENV = {"dz.model": "on", "dz.reverseScale": 0.9, "pert.actuationDelayMs": 50, "pert.leftGain": 1.059}
S1130 = {"dz.left.fwd.start": 47, "dz.right.fwd.start": 41}
for _w in ("left", "right"):
    S1130.update({f"dz.{_w}.pivot.start": 42, f"dz.{_w}.pivot.sustain": 27, f"dz.{_w}.spin.start": 40,
                  f"dz.{_w}.spin.sustain": 30, f"dz.{_w}.tailProb": 0})
EXTRA.update({
    "phys": dict(PHYS_ENV),
    "phys_fw1126": {**PHYS_ENV, "est.radius": 16.0, "est.separation": 90.0},
    "phys_s1130": {**PHYS_ENV, **S1130},
    "phys_stress": {**PHYS_ENV, "pert.yawNoiseDeg": 1.0, "pert.xyNoiseMm": 0.5, "pert.slipProb": 0.2, "pert.slipMax": 0.3,
                    "pert.yawDriftDegS": 0.5},
})
BUILD_GUI = ROOT / "simulation/build_gui"


def twin(name):
    return json.loads((CONF / f"{name}.json").read_text(encoding="utf-8"))


def build():
    subprocess.run([sys.executable, str(SRC / "tests/offline_sim/build_headless_sketch.py"), str(BUILD),
                    str(SRC / "tests/offline_sim/OfflineRollouts.java"), str(SRC / "tests/offline_sim/AblationPolicy.java"),
                    str(SRC / "tests/offline_sim/FeedbackRollouts.java"), str(SRC / "extras/TwinReplay.java")], check=True)
    # Processing GUI copy with the physical environment (headless compile of its physics/controller tabs)
    gui = ROOT / "simulation/gui"
    subprocess.run([sys.executable, str(gui / "tests/offline_sim/build_headless_sketch.py"), str(BUILD_GUI),
                    str(gui / "tests/offline_sim/OfflineRollouts.java"), str(gui / "tests/offline_sim/AblationPolicy.java"),
                    str(gui / "tests/offline_sim/FeedbackRollouts.java"), str(gui / "extras/GuiEnvRollouts.java"),
                    str(gui / "extras/TwinReplayPhysical.java")], check=True)


def closed(twins, conds):
    shared = json.loads((CONF / "shared.json").read_text(encoding="utf-8"))
    for t in twins:
        for c in conds:
            props = {**twin(t)["jvm_properties"], **EXTRA[c], "est": "counts", "pert.seed": shared["seed"],
                     "routes": "team", "team.routes": str(ROUTES)}
            out = OUT_ROOT / "closed_loop" / t / c
            out.mkdir(parents=True, exist_ok=True)
            cmd = ["java", *[f"-D{k}={v}" for k, v in props.items()], "-cp", str(BUILD), "FeedbackRollouts",
                   "deployed", shared["motor_dynamics"].split()[0], str(out)]
            (out / "command.txt").write_text(shlex.join(cmd) + "\n", encoding="utf-8")
            r = subprocess.run(cmd, capture_output=True, text=True)
            if r.returncode:
                raise RuntimeError(r.stderr[-2000:])
            print(t, c, r.stdout.strip())


def replay():
    for t in ("uncalibrated", "calibrated"):
        g = twin(t)["plant"]
        out = RAW / "replay" / t
        out.mkdir(parents=True, exist_ok=True)
        for route, (f, a, b) in WINDOWS.items():
            cmd = ["java", "-cp", str(BUILD), "TwinReplay", str(PHYS / f), "calibrated", str(out / f"{route}.csv"),
                   str(g["wheel_radius_mm"]), str(g["wheel_separation_mm"]), str(a), str(b)]
            subprocess.run(cmd, check=True, capture_output=True, text=True)
        print("replay", t, len(WINDOWS))
        # physical environment (GUI copy build): profiles data and s1130
        for prof in ("data", "s1130"):
            outp = RAW / f"replay_phys_{prof}" / t
            outp.mkdir(parents=True, exist_ok=True)
            for route, (f, a, b) in WINDOWS.items():
                cmd = ["java", "-cp", str(BUILD_GUI), "TwinReplayPhysical", str(PHYS / f), str(outp / f"{route}.csv"),
                       t, prof, str(a), str(b)]
                subprocess.run(cmd, check=True, capture_output=True, text=True)
            print("replay physical", prof, t, len(WINDOWS))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("phase", choices=["build", "closed", "replay"])
    ap.add_argument("--twins", default="uncalibrated,calibrated")
    ap.add_argument("--conds", default="native,fw1126,combined,combined_stress,phys,phys_fw1126,phys_s1130,phys_stress")
    ap.add_argument("--out-root", type=Path, default=RAW)
    a = ap.parse_args()
    global OUT_ROOT
    OUT_ROOT = a.out_root
    if a.phase == "build":
        build()
    elif a.phase == "closed":
        closed(a.twins.split(","), a.conds.split(","))
    else:
        replay()


if __name__ == "__main__":
    main()
