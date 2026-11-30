#!/usr/bin/env python3
"""TSV -> CSV converter, version 2 (real-vehicle feedback round). Superset of the user's
experiments/real_vehicle_validation/convert_tsv.py; that script is left unchanged.

Input : Processing recordings "host_ms<TAB>raw line" (old files and files with the new lines).
Output: <out>/<run>/ with
  telemetry.csv  - the 14-field robot telemetry (same columns as convert_tsv.py)
  debug.csv      - the 36-token DBG line (same columns as convert_tsv.py)
  dbx.csv        - new DBX line: PWM tiers, learned floors, stall counters, Tree1 switch reason
  config.csv     - new CFG line after each START (firmware tag, PWM and feasibility parameters)
  tx.csv         - commands sent by the GUI ("TX <command>"); route.csv rebuilt from ROUTE_POINT
  status.csv     - STATUS lines split into fields
  acks.csv       - ACK lines
  events.csv     - everything else, verbatim (unknown prefixes never break the conversion)
  meta.json      - copy of <run>.meta.json when the GUI wrote one
and <out>/run_index.csv (one row per recording, including very short ones: nothing is dropped).

Usage: python convert_tsv_v2.py [SRC_DIR] [OUT_DIR]
  default SRC_DIR = experiments/real_vehicle_validation, OUT_DIR = SRC_DIR/converted_v2
"""
import csv, json, shutil, sys
from pathlib import Path

TELEMETRY_HEADER = ["host_ms", "timestamp_ms", "x", "y", "theta", "pwm_left", "pwm_right", "encoder_left",
                    "encoder_right", "sensor_0", "sensor_1", "sensor_2", "sensor_3", "sensor_4", "signal"]
DEBUG_HEADER = ["host_ms", "type", "timestamp_ms", "action", "branch", "target_heading_ccw_deg",
                "heading_error_cw_deg", "leaf_id", "leaf_value", "interpolated", "envelope", "tree2_difference",
                "speed_scale", "cos_scale", "distance_scale", "base", "pre_left", "pre_right", "feasibility",
                "min_left", "min_right", "boost_left", "boost_right", "moving_left", "moving_right", "base_min",
                "final_left", "final_right", "enc_delta_left", "enc_delta_right", "reason",
                "heading_rate_cw_deg_s", "rate_valid", "predicted_error_cw_deg", "tree1_speed_scale",
                "lookahead_mm", "supervisor"]
DBX_HEADER = ["host_ms", "type", "timestamp_ms", "status", "nominal_left", "nominal_right", "min_left", "min_right",
              "learned_left", "learned_right", "boost_left", "boost_right", "final_left", "final_right",
              "comp_ceiling", "stall_left", "stall_right", "no_motion", "pivot_stall", "pivot_hold", "infeasible",
              "speed_mm_s", "supervisor", "feas_rotation", "feas_cooldown", "reason"]
SUPERVISOR = {0: "NONE", 1: "GATE", 2: "HOLD", 3: "SETTLED", 4: "RELEASED", 5: "COAST", 6: "FINAL_TIMEOUT",
              7: "TREE2_INFEASIBLE_ROTATE"}


def convert(path, out_root):
    out = out_root / path.stem
    out.mkdir(parents=True, exist_ok=True)
    files = {k: (out / f"{k}.csv").open("w", newline="", encoding="utf-8-sig")
             for k in ("telemetry", "debug", "dbx", "config", "tx", "status", "acks", "events")}
    w = {k: csv.writer(f) for k, f in files.items()}
    w["telemetry"].writerow(TELEMETRY_HEADER)
    w["debug"].writerow(DEBUG_HEADER + ["supervisor_name"])
    w["dbx"].writerow(DBX_HEADER + ["supervisor_name"])
    w["config"].writerow(["host_ms", "raw"])
    w["tx"].writerow(["host_ms", "command", "arguments"])
    w["status"].writerow(["host_ms", "mode", "route_ready", "action", "progress", "points", "error"])
    w["acks"].writerow(["host_ms", "raw"])
    w["events"].writerow(["host_ms", "raw_message"])
    counts = dict.fromkeys(files, 0)
    route, longest_dbg = [], 0
    try:
        with path.open("r", encoding="utf-8-sig") as src:
            for line in src:
                line = line.rstrip("\r\n")
                if "\t" not in line:
                    continue
                host, raw = line.split("\t", 1)
                if host == "host_ms":
                    continue
                fields = raw.split(",")
                kind = "events"
                if fields[0] == "DBG" and len(fields) + 1 == len(DEBUG_HEADER):
                    sup = int(fields[-1]) if fields[-1].isdigit() else -1
                    w["debug"].writerow([host] + fields + [SUPERVISOR.get(sup, "")]); kind = "debug"
                    longest_dbg = max(longest_dbg, len(raw))
                elif fields[0] == "DBX" and len(fields) + 1 == len(DBX_HEADER):
                    sup = int(fields[22]) if fields[22].isdigit() else -1
                    w["dbx"].writerow([host] + fields + [SUPERVISOR.get(sup, "")]); kind = "dbx"
                elif fields[0] == "CFG":
                    w["config"].writerow([host, raw]); kind = "config"
                elif raw.startswith("TX "):
                    parts = raw[3:].split(" ", 1)
                    w["tx"].writerow([host, parts[0], parts[1] if len(parts) > 1 else ""]); kind = "tx"
                    if parts[0] == "ROUTE_BEGIN":
                        route = []
                    elif parts[0] == "ROUTE_POINT" and len(parts) > 1:
                        xy = parts[1].split()
                        if len(xy) == 2:
                            route.append((float(xy[0]) * 1000.0, float(xy[1]) * 1000.0))
                elif raw.startswith("STATUS"):
                    kv = dict(p.split("=", 1) for p in raw.split()[1:] if "=" in p)
                    w["status"].writerow([host, kv.get("mode"), kv.get("route_ready"), kv.get("action"),
                                          kv.get("progress"), kv.get("points"),
                                          raw.split("error=", 1)[1] if "error=" in raw else ""]); kind = "status"
                elif raw.startswith("ACK"):
                    w["acks"].writerow([host, raw]); kind = "acks"
                elif len(fields) == 14:
                    try:
                        [float(x) for x in fields]
                        w["telemetry"].writerow([host] + fields); kind = "telemetry"
                    except ValueError:
                        pass
                if kind == "events":
                    w["events"].writerow([host, raw])
                counts[kind] += 1
    finally:
        for f in files.values():
            f.close()
    if route:
        with (out / "route.csv").open("w", newline="", encoding="utf-8-sig") as f:
            c = csv.writer(f); c.writerow(["vertex", "x_mm", "y_mm"])
            for i, (x, y) in enumerate(route):
                c.writerow([i, f"{x:.3f}", f"{y:.3f}"])
    meta = path.with_name(path.stem + ".meta.json")
    if meta.exists():
        shutil.copy(meta, out / "meta.json")
    return dict(run=path.stem, **counts, route_vertices=len(route), longest_dbg_chars=longest_dbg,
                meta=meta.exists())


def main():
    src = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[2] / "real_vehicle_validation"
    out = Path(sys.argv[2]) if len(sys.argv) > 2 else src / "converted_v2"
    out.mkdir(parents=True, exist_ok=True)
    rows = [convert(p, out) for p in sorted(src.glob("*.tsv"))]
    if not rows:
        print("No TSV files found in", src)
        return
    with (out / "run_index.csv").open("w", newline="", encoding="utf-8-sig") as f:
        c = csv.DictWriter(f, fieldnames=list(rows[0])); c.writeheader(); c.writerows(rows)
    for r in rows:
        print(r)
    print("Output:", out)


if __name__ == "__main__":
    main()
