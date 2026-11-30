"""Reproduce both report figures' numerical values from the original serial bytes.

Run in an extracted copy: python reproduce.py
Pass --export DIRECTORY to write the three tables into a new directory.
"""
import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import statistics
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "code" / "encoder-gyro-logger-20261116"))
from decode_logger import decode
from analyze_stationary_gyro import analyse, classify, SCALE_DPS_PER_LSB
sys.path.insert(0, str(ROOT / "code" / "straight-analysis"))
from analyze_passive_pilot import parse_raw, replay
from preview_common_radius import fit_radius, MM_PER_COUNT, signed_change


def csv_text(rows):
    result = io.StringIO(newline="")
    writer = csv.DictWriter(result, fieldnames=list(rows[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    return result.getvalue()


def check_bytes(data, expected):
    digest = hashlib.sha256(data).hexdigest()
    if digest != expected.lower():
        raise ValueError(f"Unexpected SHA-256: {digest}")


def net_counts(values):
    deltas = ((b - a + 2**31) % 2**32 - 2**31 for a, b in zip(values, values[1:]))
    return sum(deltas)


def read_experiment(row):
    raw = (ROOT / row["raw_file"]).read_bytes()
    check_bytes(raw, row["full_stream_sha256"])
    sample = raw[int(row["byte_start"]):int(row["byte_end_exclusive"])]
    check_bytes(sample, row["analysed_stream_sha256"])
    frames, _ = decode(sample)
    if len(frames) != int(row["valid_frame_count"]):
        raise ValueError(f"Unexpected frame count in {row['trial_id']}")
    counts = {}
    for wheel in ("left", "right"):
        values = [r[wheel + "_raw_signed"] for r in frames]
        counts[wheel] = net_counts(values)
        if counts[wheel] != int(row["delta_" + wheel + "_counts"]):
            raise ValueError(f"Unexpected {wheel} count change in {row['trial_id']}")
    return counts


def scaled_difference(row, mm_per_count):
    counts = read_experiment(row)
    return mm_per_count * (counts["right"] - counts["left"])


def read_tables():
    with (ROOT / "trial-index.csv").open(encoding="utf-8", newline="") as f:
        trials = list(csv.DictReader(f))
    model = json.loads((ROOT / "model.json").read_text(encoding="utf-8"))
    scale = 2 * math.pi * model["effective_radius_mm"] / model["counts_per_wheel_revolution"]
    fit = []
    for row in trials:
        if row["role"] != "calibration":
            continue
        theta = math.radians(int(row["reference_turn_deg"]))
        d = scaled_difference(row, scale)
        fit.append((row, theta, d))
    estimated_b = sum(theta * d for _, theta, d in fit) / sum(theta**2 for _, theta, _ in fit)
    frozen_b = model["frozen_effective_wheelbase_mm"]
    if not math.isclose(estimated_b, frozen_b, rel_tol=1e-12):
        raise ValueError("Calibration does not reproduce the frozen model")
    fig2 = [dict(trial_id=r["trial_id"], direction=r["direction"], reference_deg=int(r["reference_turn_deg"]),
                 delta_left_counts=int(r["delta_left_counts"]), delta_right_counts=int(r["delta_right_counts"]),
                 single_trial_wheelbase_mm=d / t) for r, t, d in fit]
    fig1 = []
    for row in trials:
        if row["role"] != "validation":
            continue
        reference = int(row["reference_turn_deg"])
        d = scaled_difference(row, scale)
        baseline = math.degrees(d / model["baseline_wheelbase_mm"])
        candidate = math.degrees(d / frozen_b)
        defaults = baseline * model["default_radius_mm"] / model["effective_radius_mm"]
        fig1.append(dict(trial_id=row["trial_id"], direction=row["direction"], reference_deg=reference,
                         delta_left_counts=int(row["delta_left_counts"]), delta_right_counts=int(row["delta_right_counts"]),
                         baseline_yaw_deg=baseline, calibrated_yaw_deg=candidate,
                         baseline_error_deg=baseline - reference, calibrated_error_deg=candidate - reference,
                         code_default_yaw_deg=defaults, code_default_error_deg=defaults-reference))
    metrics = []
    for group in ("CCW", "CW", "pooled"):
        subset = [r for r in fig1 if group == "pooled" or r["direction"] == group]
        for name in ("code_default", "baseline", "calibrated"):
            errors = [r[name + "_error_deg"] for r in subset]
            metrics.append(dict(group=group, model=name, n=len(errors),
                                mae_deg=statistics.mean(map(abs, errors)),
                                rmse_deg=math.sqrt(statistics.mean(x*x for x in errors))))
    for group in ("CCW", "CW"):
        if sum(r["direction"] == group for r in fig1) != 5 or sum(r["direction"] == group for r in fig2) != 5:
            raise ValueError("Expected five trials of each direction in each independent set")
    return estimated_b, {"figure2-turns.csv":fig1, "wheelbase-calibration.csv":fig2,
                         "validation-summary.csv":metrics, **support_tables()}


def support_tables():
    with (ROOT / "support-index.csv").open(encoding="utf-8", newline="") as f:
        index = list(csv.DictReader(f))
    straight, repeats, wheels, radius_trials = [], [], [], []
    for row in index:
        raw = (ROOT / row["raw_file"]).read_bytes()
        check_bytes(raw, row["full_stream_sha256"])
        if row["kind"] == "ruler":
            frames, _, errors = parse_raw(raw)
            if errors or len(frames) != int(row["valid_frame_count"]):
                raise ValueError(f"Malformed straight record: {row['trial_id']}")
            ref = float(row["signed_reference_mm"])
            rec = dict(trial_id=row["trial_id"], reference_mm=ref,
                       delta_left_counts=net_counts([v["left_count"] for v in frames]),
                       delta_right_counts=net_counts([v["right_count"] for v in frames]))
            for radius, prefix in [(16., "default"), (16.85, "effective")]:
                x = replay(frames, radius)["x_mm"]
                rec[prefix + "_x_mm"] = x
                rec[prefix + "_signed_x_error_mm"] = x-ref
                rec[prefix + "_direction_normalised_error_mm"] = math.copysign(1., ref) * (x-ref)
            straight.append(rec)
        elif row["kind"] in ("wheel","radius_fit","ruler200"):
            # The archived six-field logger stream contains interleaved health messages.
            # Only complete, correctly typed pose rows contribute encoder endpoints.
            frames = []
            for line in raw.splitlines(keepends=True):
                fields = line.rstrip(b"\r\n").split(b",")
                if len(fields) != 6 or not line.endswith(b"\n"):
                    continue
                try:
                    int(fields[0])
                    left, right = int(fields[1]), int(fields[2])
                    for value in fields[3:]:
                        float(value)
                except ValueError:
                    continue
                frames.append((left,right))
            if len(frames) != int(row["valid_frame_count"]):
                raise ValueError(f"Unexpected wheel record length: {row['trial_id']}")
            if row["kind"] == "ruler200":
                ref=float(row["signed_reference_mm"])
                data=[dict(left_count=l,right_count=r) for l,r in frames]
                rec=dict(trial_id=row["trial_id"],reference_mm=ref)
                for r,prefix in [(16.0,"default"),(16.85,"effective")]:
                    x=replay(data,r)["x_mm"]
                    rec[prefix+"_x_mm"]=x
                    rec[prefix+"_signed_x_error_mm"]=x-ref
                    rec[prefix+"_direction_normalised_error_mm"]=x-ref
                repeats.append(rec)
                continue
            if row["kind"] == "radius_fit":
                terms, heading = [], 0.0
                for a, b in zip(frames, frames[1:]):
                    dl, dr = signed_change(b[0],a[0]), signed_change(b[1],a[1])
                    step = (dl+dr)*MM_PER_COUNT/2
                    if step:
                        terms.append((step,heading))
                    heading += (dr-dl)*MM_PER_COUNT/90.
                radius_trials.append(dict(terms=terms, baseline_final_heading_rad=heading,
                                          reference_mm=float(row["signed_reference_mm"])))
                continue
            dl, dr = (net_counts([pair[i] for pair in frames]) for i in (0,1))
            turns = int(row["observed_revolutions"])
            wheels.append(dict(trial_id=row["trial_id"], marked_wheel=row["direction_or_wheel"],
                               observed_revolutions=turns, delta_left_counts=dl, delta_right_counts=dr,
                               counts_per_revolution=(dl if row["direction_or_wheel"]=="left" else dr)/turns))
    if (len(straight),len(repeats),len(wheels),len(radius_trials)) != (10,5,2,6):
        raise ValueError("Expected ten straight validation runs, two wheel checks, and six radius calibration runs")
    radius,_ = fit_radius(radius_trials)
    model = json.loads((ROOT / "model.json").read_text(encoding="utf-8"))
    if abs(model["unrounded_radius_fit_mm"]-radius) > 1e-7 or round(radius,2) != model["effective_radius_mm"]:
        raise ValueError("Radius estimate disagrees with frozen calibration")
    summary = []
    for label,group in [("100 mm bidirectional",straight),("200 mm forward",repeats)]:
        for name in ("default", "effective"):
            errors = [r[name + "_direction_normalised_error_mm"] for r in group]
            summary.append(dict(condition=label, model=name, n=len(errors), rmse_mm=math.sqrt(statistics.mean(x*x for x in errors))))
    return {"figure1-straight.csv":straight, "repeat200-check.csv":repeats, "straight-summary.csv":summary, "wheel-check.csv":wheels,
            "stationary-check.csv":stationary_check()}


def stationary_check():
    with (ROOT / "stationary-index.csv").open(newline="", encoding="utf-8") as f:
        observations = list(csv.DictReader(f))
    results = []
    bias = None
    for o in observations:
        data = (ROOT / o["raw_file"]).read_bytes()
        check_bytes(data, o["full_stream_sha256"])
        rows, _ = decode(data)
        if o["label"] == "CAL01":
            bias = statistics.mean(r["gyro_z_raw"]*SCALE_DPS_PER_LSB for r in rows if classify(r) == "VALID")
        if bias is None:
            raise ValueError("CAL01 must precede validation")
        _, stats = analyse(rows, bias)
        results.append(dict(label=o["label"], fixed_z_bias_dps=bias,
                            valid_span_s=stats["longest_continuous_valid_span_us"]/1e6,
                            bias_corrected_integral_deg=stats["z_integrals_sum_of_segments_deg"]["corrected"]))
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--export", type=Path, help="Write new CSV copies to a new directory")
    args = parser.parse_args()
    b, tables = read_tables()
    if args.export:
        args.export.mkdir(parents=True, exist_ok=False)
    for name, records in tables.items():
        s = csv_text(records)
        with (ROOT / "tables" / name).open(encoding="utf-8",newline="") as tab:
            archived=list(csv.DictReader(tab))
        if len(archived)!=len(records):
            raise ValueError(f"Unexpected table length: {name}")
        for actual, expected in zip(records,archived):
            for field,value in actual.items():
                equal=(math.isclose(value,float(expected[field]),rel_tol=1e-12,abs_tol=1e-10)
                       if isinstance(value,(float,int)) else value==expected[field])
                if not equal:
                    raise ValueError(f"Bundled table disagrees with original counts: {name} {field}")
        if args.export:
            (args.export / name).write_bytes(s.encode("utf-8"))
    print(f"Verified 20 turn, 21 straight, 2 wheel and 3 stationary recordings and all 8 tables. Fitted wheelbase {b:.8f} mm.")
    print(csv_text(tables["validation-summary.csv"]), end="")


if __name__ == "__main__":
    main()

