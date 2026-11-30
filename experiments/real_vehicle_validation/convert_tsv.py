
import csv
from pathlib import Path

ROOT = Path(__file__).resolve().parent

TELEMETRY_HEADER = [
    "host_ms", "timestamp_ms", "x", "y", "theta",
    "pwm_left", "pwm_right",
    "encoder_left", "encoder_right",
    "sensor_0", "sensor_1", "sensor_2",
    "sensor_3", "sensor_4", "signal"
]

DEBUG_HEADER = [
    "host_ms", "type", "timestamp_ms", "action",
    "branch", "target_heading_ccw_deg",
    "heading_error_cw_deg", "leaf_id", "leaf_value",
    "interpolated", "envelope", "tree2_difference",
    "speed_scale", "cos_scale", "distance_scale",
    "base", "pre_left", "pre_right", "feasibility",
    "min_left", "min_right", "boost_left", "boost_right",
    "moving_left", "moving_right", "base_min",
    "final_left", "final_right",
    "enc_delta_left", "enc_delta_right", "reason",
    "heading_rate_cw_deg_s", "rate_valid",
    "predicted_error_cw_deg", "tree1_speed_scale",
    "lookahead_mm", "supervisor"
]


def convert(path):
    output = ROOT / "converted" / path.stem
    output.mkdir(parents=True, exist_ok=True)

    counts = {"telemetry": 0, "debug": 0, "events": 0}

    with (
        path.open("r", encoding="utf-8-sig") as source,
        (output / "telemetry.csv").open(
            "w", newline="", encoding="utf-8-sig"
        ) as telemetry_file,
        (output / "debug.csv").open(
            "w", newline="", encoding="utf-8-sig"
        ) as debug_file,
        (output / "events.csv").open(
            "w", newline="", encoding="utf-8-sig"
        ) as events_file
    ):
        telemetry = csv.writer(telemetry_file)
        debug = csv.writer(debug_file)
        events = csv.writer(events_file)

        telemetry.writerow(TELEMETRY_HEADER)
        debug.writerow(DEBUG_HEADER)
        events.writerow(["host_ms", "raw_message"])

        for line in source:
            line = line.rstrip("\r\n")

            if "\t" not in line:
                continue

            host_ms, raw = line.split("\t", 1)

            if host_ms == "host_ms":
                continue

            fields = raw.split(",")

            if fields[0] == "DBG":
                if len(fields) + 1 == len(DEBUG_HEADER):
                    debug.writerow([host_ms] + fields)
                    counts["debug"] += 1
                else:
                    events.writerow([host_ms, raw])
                    counts["events"] += 1

            elif len(fields) == 14:
                try:
                    numbers = [float(x) for x in fields]
                    telemetry.writerow([host_ms] + fields)
                    counts["telemetry"] += 1
                except ValueError:
                    events.writerow([host_ms, raw])
                    counts["events"] += 1

            else:
                events.writerow([host_ms, raw])
                counts["events"] += 1

    print(f"\nConverted: {path.name}")
    print(f"Telemetry: {counts['telemetry']}")
    print(f"Debug:     {counts['debug']}")
    print(f"Events:    {counts['events']}")
    print(f"Output:    {output}")


files = sorted(ROOT.glob("*.tsv"))

if not files:
    print("No TSV files found.")

for path in files:
    convert(path)

print("\nConversion complete.")
