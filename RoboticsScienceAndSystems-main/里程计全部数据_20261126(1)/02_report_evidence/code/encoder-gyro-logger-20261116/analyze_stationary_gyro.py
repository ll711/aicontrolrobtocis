"""OFFLINE analysis of preassigned, CLOSED stationary records. No serial access."""
import argparse
import csv
import hashlib
import json
import statistics
from datetime import datetime, timezone
from pathlib import Path
from decode_logger import decode

SCALE_DPS_PER_LSB = 0.00875
MAX_VALID_GAP_US = 30000
MAX_POLL_GAP_US = 15000
MIN_SPAN_US = 20000000

def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest().upper()

def distribution(values):
    if not values:
        return {"n": 0}
    return {"n": len(values), "mean": statistics.mean(values),
            "sd_sample": statistics.stdev(values) if len(values) > 1 else 0,
            "min": min(values), "max": max(values), "median": statistics.median(values)}

def clean(row):
    return (row["config_ok"] and row["encoder_ok"] and row["zero_ack"] and
            row["status_ok"] and not row["timing_clipped"] and
            row["flags"] in (0x33, 0x3f) and not row["status_raw"] & 0xf8 and
            all(row[k] == 0 for k in ("zero_fail", "encoder_fail", "gyro_fail", "dropped_rows")))

def classify(row):
    if not clean(row):
        return "INVALID_HEALTH_OR_CONFIG"
    if row["gyro_ok"] and row["gyro_ready"] and row["status_raw"] & 2:
        return "VALID"
    if (not row["gyro_ok"] and not row["gyro_ready"] and not row["status_raw"] & 2 and
            all(row[f"gyro_{axis}_raw"] == 0 for axis in "xyz")):
        return "CLEAN_NOT_READY"
    return "INVALID_FLAGS"

def analyse(rows, bias_z_dps):
    """Left rectangle integration. No interpolation across unexplained holes."""
    values = [r for r in rows if classify(r) == "VALID"]
    axes = {a: {"raw_LSB": distribution([r[f"gyro_{a}_raw"] for r in values]),
                "uncorrected_dps": distribution([r[f"gyro_{a}_raw"] * SCALE_DPS_PER_LSB for r in values])}
            for a in "xyz"}
    derived, breaks, segments = [], [], []
    anchor, previous, pending_not_ready, segment = None, None, 0, None
    total_raw = total_corrected = 0.0
    total_dt = bridged = 0
    for r in rows:
        label = classify(r)
        reason = None
        if previous is not None:
            poll_dt = r["encoder_begin_unwrapped_us"] - previous["encoder_begin_unwrapped_us"]
            if r["epoch"] != previous["epoch"]:
                reason = "EPOCH_CHANGE"
            elif (r["sequence"] - previous["sequence"]) & 0xffffffff != 1:
                reason = "SEQUENCE_GAP"
            elif r["line"] != previous["line"] + 1:
                reason = "INTERIOR_RAW_LINE_GAP"
            elif not 0 < poll_dt <= MAX_POLL_GAP_US:
                reason = "UNEXPLAINED_POLL_TIME_GAP"
        if label.startswith("INVALID"):
            reason = label
        if reason:
            breaks.append({"line": r["line"], "sequence": r["sequence"], "reason": reason})
            anchor, pending_not_ready, segment = None, 0, None
        dt, inc_raw, inc_corrected, included_not_ready = 0, 0.0, 0.0, 0
        if label == "VALID":
            if anchor is not None:
                gap = r["gyro_end_unwrapped_us"] - anchor["gyro_end_unwrapped_us"]
                if not 0 < gap <= MAX_VALID_GAP_US or (gap > MAX_POLL_GAP_US and pending_not_ready == 0):
                    reason = "LARGE_OR_UNEXPLAINED_VALID_GAP"
                    breaks.append({"line": r["line"], "sequence": r["sequence"], "reason": reason, "gap_us": gap})
                    anchor, pending_not_ready, segment = None, 0, None
                else:
                    dt = gap
                    previous_rate = anchor["gyro_z_raw"] * SCALE_DPS_PER_LSB
                    inc_raw = previous_rate * dt / 1e6
                    inc_corrected = (previous_rate - bias_z_dps) * dt / 1e6
                    included_not_ready = pending_not_ready
                    bridged += int(pending_not_ready > 0)
                    total_dt += dt
                    total_raw += inc_raw
                    total_corrected += inc_corrected
                    segment["end_us"] = r["gyro_end_unwrapped_us"]
                    segment["duration_us"] += dt
                    segment["raw_integral_deg"] += inc_raw
                    segment["corrected_integral_deg"] += inc_corrected
            if anchor is None:
                segment = {"index": len(segments), "epoch": r["epoch"], "start_us": r["gyro_end_unwrapped_us"],
                           "end_us": r["gyro_end_unwrapped_us"], "duration_us": 0,
                           "raw_integral_deg": 0.0, "corrected_integral_deg": 0.0}
                segments.append(segment)
            anchor, pending_not_ready = r, 0
        elif label == "CLEAN_NOT_READY" and anchor is not None:
            pending_not_ready += 1
        record = dict(r)
        record.update(sample_class=label, integration_segment=segment["index"] if segment else "",
                      integration_break=reason or "", integrated_dt_us=dt,
                      covered_clean_not_ready_rows=included_not_ready,
                      z_bias_used_dps=bias_z_dps,
                      z_uncorrected_increment_deg=inc_raw if dt else "",
                      z_corrected_increment_deg=inc_corrected if dt else "",
                      z_segment_uncorrected_deg=segment["raw_integral_deg"] if segment else "",
                      z_segment_corrected_deg=segment["corrected_integral_deg"] if segment else "")
        derived.append(record)
        previous = r
    counts_constant = all(len({r[k] for r in rows if r["encoder_ok"]}) == 1
                          for k in ("left_raw_signed", "right_raw_signed")) if rows else False
    span = max((s["duration_us"] for s in segments), default=0)
    eligible = (bool(values) and len(segments) == 1 and not breaks and span >= MIN_SPAN_US and
                all(clean(r) for r in rows) and counts_constant)
    return derived, {
        "rows": len(rows), "sample_classes": {label: sum(classify(r) == label for r in rows)
            for label in ("VALID", "CLEAN_NOT_READY", "INVALID_HEALTH_OR_CONFIG", "INVALID_FLAGS")},
        "axes": axes, "constant_encoder_counts": counts_constant,
        "encoder_counts": {k: sorted({r[k] for r in rows if r["encoder_ok"]}) for k in ("left_raw_signed", "right_raw_signed")},
        "telemetry_eligible": eligible, "minimum_continuous_valid_span_us": MIN_SPAN_US,
        "longest_continuous_valid_span_us": span, "segments": segments, "integration_breaks": breaks,
        "covered_not_ready_gaps": bridged, "integrated_duration_us": total_dt,
        "z_integrals_sum_of_segments_deg": {"uncorrected": total_raw, "corrected": total_corrected},
        "z_mean_residual_dps": axes["z"]["uncorrected_dps"].get("mean", 0) - bias_z_dps if values else None,
        "integration_method": "Previous VALID Z rate times actual gyro-poll-end dt; bias held constant. Only clean fully accounted NOT_READY gaps <=30ms are bridged. No bridging across health/sequence/raw-line/epoch issues or a >15ms adjacent host-poll gap.",
        "integration_interpretation": "Estimated drift relative to user-reported stationarity, not independently measured true motion. Multiple segments are kept separate; their sum does not repair missing time."}

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode", choices=("calibrate", "validate"))
    p.add_argument("--capture", type=Path, required=True)
    p.add_argument("--label", choices=("CAL01", "VAL01", "VAL02"), required=True)
    p.add_argument("--closed-capture", action="store_true", required=True)
    p.add_argument("--confirmed-stationary", action="store_true")
    p.add_argument("--observation", default="")
    p.add_argument("--bias-manifest", type=Path)
    p.add_argument("--boot-context", required=True, help="Operator's unchanged MCU/upload epoch identifier, not proof of thermal age")
    args = p.parse_args()
    if (args.mode == "calibrate") != (args.label == "CAL01"):
        p.error("Only preassigned CAL01 may fit a bias; VAL01/VAL02 must validate")
    if args.confirmed_stationary and not args.observation.strip():
        p.error("Confirmed stationarity requires the exact physical report")
    if args.mode == "validate" and not args.bias_manifest:
        p.error("Validation needs the immutable CAL01 bias manifest")
    here = Path(__file__).resolve().parent
    raw_path = args.capture / "serial-raw.bin"
    raw = raw_path.read_bytes()
    rows, decoding = decode(raw)
    if not rows:
        p.error("No complete schema rows")
    capture_metadata = json.loads((args.capture / "capture-metadata.json").read_text(encoding="utf-8-sig"))
    source_hashes = {"analysis": sha(__file__), "decoder": sha(here / "decode_logger.py")}
    source_dir = here.parents[1] / "Odometry_Encoder_Gyro_Logger_V1"
    source_hashes.update({n: sha(source_dir / n) for n in ("LoggerTransport.h", "Odometry_Encoder_Gyro_Logger_V1.ino")})
    raw_hash = hashlib.sha256(raw).hexdigest().upper()
    valid = [r for r in rows if classify(r) == "VALID"]
    fitting_mean = (statistics.mean(r["gyro_z_raw"] * SCALE_DPS_PER_LSB for r in valid) if valid else 0) if args.mode == "calibrate" else None
    manifest, bias, checks = None, fitting_mean, {}
    if args.mode == "validate":
        manifest = json.loads(args.bias_manifest.read_text(encoding="utf-8"))
        if manifest.get("status") != "FROZEN_FROM_CONFIRMED_CAL01":
            p.error("Manifest is not a frozen confirmed CAL01 bias")
        bias = manifest["bias_z_dps"]
        checks["same_source_hashes"] = source_hashes == manifest["source_sha256"]
        checks["distinct_raw_capture"] = raw_hash != manifest["calibration_raw_sha256"]
        checks["same_declared_boot_context"] = args.boot_context == manifest["boot_context"]
        checks["later_sequence_and_uptime"] = (rows[0]["sequence"] > manifest["calibration_last_sequence"] and
            rows[0]["encoder_begin_unwrapped_us"] > manifest["calibration_last_t0_us"])
        started = datetime.fromisoformat(capture_metadata["started_utc"])
        cal_started = datetime.fromisoformat(manifest["calibration_started_utc"])
        elapsed = (started - cal_started).total_seconds()
        checks["capture_start_after_CAL_seconds"] = elapsed
        checks["preassigned_delay_met"] = elapsed >= (180 if args.label == "VAL02" else 0)
        if not all(v for k, v in checks.items() if k != "capture_start_after_CAL_seconds"):
            p.error("Validation independence/source/epoch/delay check failed: " + json.dumps(checks))
    derived, summary = analyse(rows, bias)
    boundary_ok = all(x["reason"] in ("unanchored_first_line", "partial_last_line") for x in decoding["rejected_fragments"])
    epoch_ok = decoding["epochs"] == 1
    accepted = summary["telemetry_eligible"] and boundary_ok and epoch_ok and args.confirmed_stationary
    summary.update(label=args.label, mode=args.mode,
        status=("CAL01_ELIGIBLE_TO_FREEZE" if args.mode == "calibrate" else "INDEPENDENT_VALIDATION_ANALYSED") if accepted else "PROVISIONAL_OR_CHECK_REQUIRED",
        recorded_utc=datetime.now(timezone.utc).isoformat(), capture_path=str(args.capture.resolve()),
        raw_sha256=raw_hash, source_sha256=source_hashes, decoding=decoding,
        boundary_fragments_acceptable=boundary_ok, single_epoch=epoch_ok,
        user_observation={"exact": args.observation, "confirmed_stationary": args.confirmed_stationary,
                          "separate_from_telemetry": True},
        source_bias="CAL01_ONLY" if args.mode == "calibrate" else str(args.bias_manifest.resolve()),
        bias_manifest_sha256=sha(args.bias_manifest) if args.bias_manifest else None,
        bias_z_dps=bias, calibration_candidate_mean_z_dps=fitting_mean if args.mode == "calibrate" else None,
        validation_checks=checks, boot_context=args.boot_context,
        age_context={"whole_board_powered_before_upload": True, "cold_start_claim": False,
                     "mcu_first_t0_u32_us": rows[0]["t0_u32_us"],
                     "mcu_last_t0_u32_us": rows[-1]["t0_u32_us"],
                     "micros_first_wrap_count_not_in_log": True,
                     "gyro_init_timestamp_recorded": False, "gyro_init_exact_age_seconds": None,
                     "meaning": "Recorded MCU timestamps plus operator boot context; exact gyro-init age/thermal power age not available. Upload is not a cold start."},
        nominal_factor_dps_per_LSB=SCALE_DPS_PER_LSB,
        gyro_Z_is_confirmed_robot_yaw_axis=False,
        limitations=["XYZ means and SD use clean valid raw records only; invalid placeholders are excluded.",
          "Z bias is a stationary sensor-axis offset; robot yaw axis/sign is unverified until a manual direction check.",
          "X/Y means are descriptive only, not applied calibration parameters.",
          "No fitting from commissioning, VAL01 or VAL02. CAL01 corrected residual is in-sample, not evidence of validation.",
          "Unobserved hardware updates remain unknown; host polling/BDU do not guarantee synchronous conversion.",
          "No firmware, geometry, hardware or report changes performed by this helper."])
    prefix = f"stationary-{args.label}" + ("" if args.confirmed_stationary else "-provisional")
    check_path = args.capture / (prefix + "-check.json")
    readings_path = args.capture / (prefix + "-readings.csv")
    bias_path = args.capture / "stationary-CAL01-bias.json"
    targets = [check_path, readings_path] + ([bias_path] if args.mode == "calibrate" and accepted else [])
    if any(x.exists() for x in targets):
        p.error("Refusing to overwrite an immutable output")
    if raw_path.read_bytes() != raw:
        p.error("Raw capture changed during analysis; capture must be closed")
    with readings_path.open("x", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(derived[0]))
        w.writeheader()
        w.writerows(derived)
    with check_path.open("x", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)
    if args.mode == "calibrate" and accepted:
        frozen = {"status": "FROZEN_FROM_CONFIRMED_CAL01", "calibration_id": "CAL01",
                  "calibration_capture": str(args.capture.resolve()), "calibration_raw_sha256": raw_hash,
                  "calibration_started_utc": capture_metadata["started_utc"],
                  "calibration_last_sequence": rows[-1]["sequence"],
                  "calibration_last_t0_us": rows[-1]["encoder_begin_unwrapped_us"],
                  "source_sha256": source_hashes, "boot_context": args.boot_context,
                  "bias_z_dps": bias, "bias_z_raw_LSB": bias / SCALE_DPS_PER_LSB,
                  "fit_method": "Arithmetic mean of clean valid CAL01 Z only; no validation records used",
                  "nominal_factor_dps_per_LSB": SCALE_DPS_PER_LSB,
                  "valid_rows": len(valid), "continuous_span_us": summary["longest_continuous_valid_span_us"],
                  "physical_report": args.observation, "frozen_at_utc": datetime.now(timezone.utc).isoformat(),
                  "yaw_mapping_validated": False, "firmware_bias_applied": False}
        with bias_path.open("x", encoding="utf-8") as f:
            json.dump(frozen, f, ensure_ascii=False, indent=2)
    print(json.dumps({"status": summary["status"], "check": str(check_path), "readings": str(readings_path),
                      "bias_manifest_created": args.mode == "calibrate" and accepted,
                      "valid_span_s": summary["longest_continuous_valid_span_us"] / 1e6,
                      "bias_z_dps": bias, "z_integrals_deg": summary["z_integrals_sum_of_segments_deg"]}))

if __name__ == "__main__":
    main()
