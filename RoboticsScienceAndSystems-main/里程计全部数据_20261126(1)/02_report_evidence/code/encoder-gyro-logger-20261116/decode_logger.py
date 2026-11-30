"""Decode closed raw bytes only; never opens a serial port or alters its input."""
import argparse
import csv
import json
import math
import re
from pathlib import Path

WIDTHS = [8, 8, 4, 4, 4, 8, 8, 4, 4, 4, 2, 2, 4, 4, 4, 4]
ROW = re.compile(b",".join(b"[0-9a-fA-F]{%d}" % n for n in WIDTHS))

def signed(v, bits):
    return v - (1 << bits) if v & (1 << (bits - 1)) else v

def decode(data):
    rows, rejected, metadata, events = [], [], [], []
    epoch, previous, unwrapped = 0, None, 0
    for line_number, raw in enumerate(data.splitlines(keepends=True), 1):
        complete = raw.endswith(b"\n")
        body = raw.rstrip(b"\r\n")
        if body.startswith(b"#"):
            metadata.append({"line": line_number, "text": body.decode("ascii", "replace")})
            if b"# RSS_ENCODER_GYRO_LOGGER_V1;" in body and previous is not None:
                epoch += 1
                previous = None
                events.append({"line": line_number, "kind": "boot_banner_new_epoch"})
            continue
        if not body:
            continue
        if not complete or not ROW.fullmatch(body) or line_number == 1:
            rejected.append({"line": line_number, "reason": "unanchored_first_line" if line_number == 1 else
                             "partial_last_line" if not complete else "non_schema_line",
                             "raw_hex": raw.hex()})
            continue
        v = [int(p, 16) for p in body.split(b",")]
        seq, t0, ed, go, gd, left, right, gx, gy, gz, flags, status, zf, ef, gf, drop = v
        if previous is None:
            unwrapped = t0
        else:
            dt = (t0 - previous[1]) & 0xffffffff
            ds = (seq - previous[0]) & 0xffffffff
            if dt >= 0x80000000 or ds >= 0x80000000 or ds == 0:
                epoch += 1
                unwrapped = t0
                events.append({"line": line_number, "kind": "reset_or_order_ambiguity_new_epoch"})
            else:
                unwrapped += dt
                if t0 < previous[1]:
                    events.append({"line": line_number, "kind": "micros_wrap"})
                if ds != 1:
                    events.append({"line": line_number, "kind": "sequence_gap", "missing_rows": ds - 1})
        previous = (seq, t0)
        good_time = not flags & 0x40
        gyro_ok = bool(flags & 8) and bool(flags & 1) and bool(flags & 0x20) and bool(flags & 4) and good_time
        axes = [signed(x, 16) for x in (gx, gy, gz)]
        record = dict(line=line_number, epoch=epoch, sequence=seq, t0_u32_us=t0,
                      encoder_begin_unwrapped_us=unwrapped,
                      encoder_end_unwrapped_us=unwrapped + ed if good_time else "",
                      gyro_begin_unwrapped_us=unwrapped + go if good_time else "",
                      gyro_end_unwrapped_us=unwrapped + go + gd if good_time else "",
                      encoder_duration_us=ed, gyro_offset_us=go, gyro_duration_us=gd,
                      left_raw_signed=signed(left, 32), right_raw_signed=signed(right, 32),
                      gyro_x_raw=axes[0], gyro_y_raw=axes[1], gyro_z_raw=axes[2],
                      config_ok=bool(flags & 1), encoder_ok=bool(flags & 2),
                      gyro_ready=bool(flags & 4), gyro_ok=gyro_ok,
                      zero_ack=bool(flags & 0x10), status_ok=bool(flags & 0x20),
                      timing_clipped=not good_time, flags=flags, status_raw=status,
                      zero_fail=zf, encoder_fail=ef, gyro_fail=gf, dropped_rows=drop,
                      raw_hex_csv=body.decode("ascii"))
        for name, value in zip("xyz", axes):
            record[f"gyro_{name}_dps_uncorrected"] = value * 0.00875 if gyro_ok else ""
            record[f"gyro_{name}_rad_s_uncorrected"] = value * 0.00875 * math.pi / 180 if gyro_ok else ""
        rows.append(record)
    return rows, {"rows": len(rows), "epochs": 1 + epoch if rows else 0,
                  "metadata": metadata, "events": events, "rejected_fragments": rejected,
                  "sensor_updates_missed": "UNKNOWN: no FIFO, hardware sample sequence, or source timestamp",
                  "time_limitation": "Unwrapped only within continuous capture epochs; gaps >=2^31 us ambiguous; first wrap count unknown",
                  "physical_validation": False, "invalid_raw_values_are_placeholders": True}

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("raw", type=Path)
    p.add_argument("--output-prefix", type=Path, required=True)
    args = p.parse_args()
    csv_path, json_path = (Path(str(args.output_prefix) + suffix) for suffix in (".csv", ".json"))
    if csv_path.exists() or json_path.exists():
        raise SystemExit("Refusing to overwrite output")
    rows, summary = decode(args.raw.read_bytes())
    summary["input_path"] = str(args.raw.resolve())
    with csv_path.open("x", encoding="utf-8", newline="") as f:
        if rows:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    with json_path.open("x", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)
    print(json.dumps({"rows": len(rows), "csv": str(csv_path), "json": str(json_path)}))

if __name__ == "__main__":
    main()
