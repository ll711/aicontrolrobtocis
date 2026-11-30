"""Offline common-radius preview from six existing CSV captures.

Never contacts hardware or edits firmware. Creates a new common-radius-preview.json
beside this script; refuses to overwrite an existing result. All six captures are
fitting data, with approximate/nominal references rather than exact ground truth.
"""
import csv
import hashlib
import json
import math
from pathlib import Path

BASE_RADIUS_MM = 16.0
CPR = 358.3
SEPARATION_MM = 90.0
MM_PER_COUNT = 2 * math.pi * BASE_RADIUS_MM / CPR
SPECS = [
    ("interface-20261029-155919Z", 203.0, "approximate: 200 mm lines plus about 3 mm overshoot"),
    ("interface-20261029-160225Z", 200.0, "nominal line spacing; visually aligned endpoint"),
    ("interface-20261029-160435Z", 200.0, "nominal line spacing; visually aligned endpoint"),
    ("interface-20261029-161433Z", 400.0, "nominal line spacing; visually aligned endpoint"),
    ("interface-20261029-162150Z", 400.0, "nominal line spacing; visually aligned endpoint"),
    ("interface-20261029-162413Z", 405.0, "approximate: 400 mm lines plus about 5 mm overshoot"),
]
HEADER = ["sample_time_ms", "left_encoder_count", "right_encoder_count",
          "odometry_x_mm", "odometry_y_mm", "odometry_theta_rad"]


def signed_change(current, previous):
    return (current - previous + (1 << 31)) % (1 << 32) - (1 << 31)


def load_trial(base, specification):
    name, reference, status = specification
    path = base / name / "readings.csv"
    with path.open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.reader(handle)
        if next(reader, None) != HEADER:
            raise ValueError(f"Unexpected CSV header: {name}")
        rows = [[int(value) for value in row[:3]] + [float(value) for value in row[3:]]
                for row in reader]
    if len(rows) < 2 or any(len(row) != 6 for row in rows):
        raise ValueError(f"Insufficient or malformed rows: {name}")
    if not all(math.isfinite(value) for row in rows for value in row):
        raise ValueError(f"Non-finite data: {name}")
    if any(b[0] <= a[0] for a, b in zip(rows, rows[1:])):
        raise ValueError(f"Non-increasing timestamps: {name}")
    analysis = json.loads((path.parent / "analysis.json").read_text(encoding="utf-8-sig"))
    if analysis["anomalies"] or analysis["euler_check"]["skipped_pairs"]:
        raise ValueError(f"Capture requires review before fitting: {name}")
    for counter in analysis["health"]["counters"].values():
        if not counter.get("observed") or counter.get("max") != 0:
            raise ValueError(f"Missing/nonzero health counter: {name}")
    increments = [(signed_change(b[1], a[1]), signed_change(b[2], a[2]))
                  for a, b in zip(rows, rows[1:])]
    steps, terms, heading = [], [], 0.0
    for left, right in increments:
        distance = (left + right) * MM_PER_COUNT / 2
        turn = (right - left) * MM_PER_COUNT / SEPARATION_MM
        steps.append((distance, turn))
        terms.append((distance, heading))
        heading += turn
    first, last = rows[0], rows[-1]
    dx, dy = last[3] - first[3], last[4] - first[4]
    c, s = math.cos(first[5]), math.sin(first[5])
    initial_end, final_start = 0, len(rows) - 1
    while initial_end + 1 < len(rows) and rows[initial_end + 1][1:3] == first[1:3]:
        initial_end += 1
    while final_start > 0 and rows[final_start - 1][1:3] == last[1:3]:
        final_start -= 1
    return {
        "capture": name, "source_csv": str(path),
        "source_csv_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "reference_mm": reference, "reference_status": status,
        "reference_is_exact": False,
        "rows": rows, "increments": increments, "steps": steps,
        "terms": terms, "baseline_final_heading_rad": heading,
        "sample_count": len(rows), "sample_span_seconds": (last[0] - first[0]) / 1000,
        "logged_relative_x_mm": c * dx + s * dy,
        "logged_relative_y_mm": -s * dx + c * dy,
        "logged_heading_delta_deg": math.degrees(last[5] - first[5]),
        "signed_center_travel_mm": math.fsum(distance for distance, _ in steps),
        "absolute_integrated_center_distance_mm": math.fsum(abs(distance) for distance, _ in steps),
        "stationary_initial_final_seconds": [(rows[initial_end][0] - first[0]) / 1000,
                                               (last[0] - rows[final_start][0]) / 1000],
        "analysis": analysis,
    }


def replay(trial, radius):
    alpha = radius / BASE_RADIUS_MM
    # With common radius scaling and fixed B, every old heading scales by alpha.
    return {
        "x_mm": alpha * math.fsum(ds * math.cos(alpha * old_theta)
                                   for ds, old_theta in trial["terms"]),
        "y_mm": alpha * math.fsum(ds * math.sin(alpha * old_theta)
                                   for ds, old_theta in trial["terms"]),
        "heading_delta_deg": math.degrees(alpha * trial["baseline_final_heading_rad"]),
    }


def explicit_euler(trial, radius):
    alpha = radius / BASE_RADIUS_MM
    x, y, theta = 0.0, 0.0, 0.0
    for distance, turn in trial["steps"]:
        x += alpha * distance * math.cos(theta)
        y += alpha * distance * math.sin(theta)
        theta += alpha * turn
    return {"x_mm": x, "y_mm": y, "heading_delta_deg": math.degrees(theta)}


def objective(trials, radius):
    return math.fsum((replay(trial, radius)["x_mm"] - trial["reference_mm"]) ** 2
                     for trial in trials)


def fit_radius(trials):
    lower, upper, grid_intervals = 14.0, 19.0, 100
    grid = [lower + (upper - lower) * i / grid_intervals for i in range(grid_intervals + 1)]
    values = [objective(trials, radius) for radius in grid]
    best_index = min(range(len(grid)), key=lambda i: values[i])
    lo, hi = grid[max(0, best_index - 1)], grid[min(grid_intervals, best_index + 1)]
    initial_bracket = [lo, hi]
    ratio = (math.sqrt(5) - 1) / 2
    c, d = hi - ratio * (hi - lo), lo + ratio * (hi - lo)
    fc, fd = objective(trials, c), objective(trials, d)
    iterations = 0
    while hi - lo > 1e-10 and iterations < 100:
        if fc < fd:
            hi, d, fd = d, c, fc
            c = hi - ratio * (hi - lo)
            fc = objective(trials, c)
        else:
            lo, c, fc = c, d, fd
            d = lo + ratio * (hi - lo)
            fd = objective(trials, d)
        iterations += 1
    candidates = [(lo + hi) / 2, lower, upper, grid[best_index]]
    best = min(candidates, key=lambda radius: objective(trials, radius))
    return best, {
        "search_bounds_mm": [lower, upper], "grid_interval_mm": 0.05,
        "grid_best_radius_mm": grid[best_index], "golden_section_initial_bracket_mm": initial_bracket,
        "golden_section_iterations": iterations, "numerical_bracket_width_mm": hi - lo,
        "bounds_checked": True,
        "note": "Bounded coarse-grid search followed by local golden-section refinement; numerical precision is not measurement certainty.",
    }


def main():
    base = Path(__file__).resolve().parent.parent
    trials = [load_trial(base, spec) for spec in SPECS]
    best, search = fit_radius(trials)
    rounded = round(best, 3)
    report_rounded = round(best, 2)
    s_alpha = (math.fsum(trial["signed_center_travel_mm"] * trial["reference_mm"] for trial in trials)
               / math.fsum(trial["signed_center_travel_mm"] ** 2 for trial in trials))
    comparisons, validations = [], []
    for trial in trials:
        before = replay(trial, BASE_RADIUS_MM)
        after = replay(trial, best)
        rounded_pose = replay(trial, rounded)
        report_rounded_pose = replay(trial, report_rounded)
        explicit = explicit_euler(trial, best)
        residual = {key: abs(after[key] - explicit[key]) for key in after}
        if any(value > 1e-8 for value in residual.values()):
            raise AssertionError("Precomputed replay disagrees with explicit Euler integration")
        validations.append({"capture": trial["capture"], "tested_radius_mm": best,
                            "absolute_fast_vs_explicit_residuals": residual})
        comparisons.append({
            key: trial[key] for key in ["capture", "source_csv", "source_csv_sha256", "reference_mm",
                                        "reference_status", "reference_is_exact", "sample_count",
                                        "logged_relative_x_mm", "logged_relative_y_mm", "logged_heading_delta_deg",
                                        "signed_center_travel_mm", "absolute_integrated_center_distance_mm"]
        } | {
            "nominal_radius_replay": before,
            "candidate_radius_replay": after,
            "rounded_candidate_radius_replay": rounded_pose,
            "rounded_report_candidate_radius_replay": report_rounded_pose,
            "before_x_minus_reference_mm": before["x_mm"] - trial["reference_mm"],
            "after_x_minus_reference_mm": after["x_mm"] - trial["reference_mm"],
            "rounded_after_x_minus_reference_mm": rounded_pose["x_mm"] - trial["reference_mm"],
            "rounded_report_after_x_minus_reference_mm": report_rounded_pose["x_mm"] - trial["reference_mm"],
            "nominal_replay_minus_logged_x_mm": before["x_mm"] - trial["logged_relative_x_mm"],
            "naively_scaled_logged_x_mm_for_comparison_only": best / BASE_RADIUS_MM * trial["logged_relative_x_mm"],
        })
    before_sse, after_sse = objective(trials, BASE_RADIUS_MM), objective(trials, best)
    result = {
        "status": "OFFLINE PREVIEW ONLY; no firmware/geometry change, no independent validation",
        "reference_date_local": "2026-10-30", "timezone": "Asia/Shanghai",
        "method": {
            "objective": "Unweighted sum of squared (count-replayed forward X minus provisional ruler reference) residuals in mm^2 across all six trials.",
            "replay": "Start each trial at local pose (0,0,0). Precompute ds and old theta at r=16; X(alpha)=alpha*sum(ds*cos(alpha*theta_old)). Both wheel distances and angular increments scale because B remains fixed. Original old-heading Euler order is preserved.",
            "fitted_parameters": ["one shared effective wheel radius"],
            "fixed_counts_per_revolution": CPR, "fixed_wheel_separation_mm": SEPARATION_MM,
            "original_shared_radius_mm": BASE_RADIUS_MM,
            "weighting": "Equal weights per absolute forward-displacement residual; no justified measurement-variance weights available. Longer distances consequently have greater parameter leverage.",
            "search": search,
        },
        "candidate_shared_radius_mm": best,
        "candidate_scale_alpha": best / BASE_RADIUS_MM,
        "rounded_preview_shared_radius_mm": rounded,
        "rounded_report_shared_radius_mm": report_rounded,
        "signed_center_distance_diagnostic_only": {
            "formula": "alpha_S = sum(S_i*D_i) / sum(S_i^2); r_S = 16*alpha_S",
            "alpha": s_alpha, "radius_mm": BASE_RADIUS_MM * s_alpha,
            "reason_not_primary": "Signed center travel differs from endpoint forward displacement on curved or reversing paths; the second long trial contains appreciable modeled curvature/reversals.",
        },
        "training_fit": {
            "n": len(trials), "before_sse_mm2": before_sse, "after_sse_mm2": after_sse,
            "before_rmse_mm": math.sqrt(before_sse / len(trials)),
            "after_rmse_mm": math.sqrt(after_sse / len(trials)),
            "rounded_candidate_rmse_mm": math.sqrt(objective(trials, rounded) / len(trials)),
            "rounded_report_candidate_rmse_mm": math.sqrt(objective(trials, report_rounded) / len(trials)),
            "interpretation": "Fit to the same six training references, not validation accuracy or an uncertainty interval.",
        },
        "trials": comparisons,
        "fast_replay_validation_against_explicit_euler": validations,
        "limitations": [
            "All six trials are fitting/training data; subsequent held-out trials are required before any validation claim.",
            "References 203 and 405 mm include approximate overshoots. The other distances are nominal line spacings with visual alignment and unquantified placement/targeting uncertainty.",
            "A fitted effective rolling radius is not independently measured tire geometry; slip, deformation, encoder/gear assumptions and reference bias may affect it.",
            "The front body marker and axle-center model can have different displacement when the robot rotates; external heading and marker offset were not measured.",
            "Modeled lateral motion and small reversals are retained, not excluded post hoc. No slip-free straight-motion assumption is established by the user observing no obvious yaw.",
            "A single common radius cannot identify all error causes or calibrate wheel separation, individual radius mismatch, mapping or direction signs.",
            "Changing the common radius changes heading increments as well as distance; scaling logged X directly is not a correct curved-path preview.",
            "Double-precision replay can differ slightly from logged float32 accumulated poses; before/after fit comparisons use the same replay method.",
            "Unrounded/three-decimal candidate values record numerical results, not physical precision or a recommendation to upload.",
        ],
    }
    output = Path(__file__).resolve().parent / "common-radius-preview.json"
    with output.open("x", encoding="utf-8") as handle:
        json.dump(result, handle, ensure_ascii=False, indent=2)
        handle.write("\n")
    print(json.dumps({"saved": str(output), "candidate_shared_radius_mm": best,
                      "rounded_preview_shared_radius_mm": rounded,
                      "rounded_report_shared_radius_mm": report_rounded,
                      "s_diagnostic_radius_mm": BASE_RADIUS_MM * s_alpha,
                      "training_fit": result["training_fit"],
                      "before_residuals_mm": [trial["before_x_minus_reference_mm"] for trial in comparisons],
                      "after_residuals_mm": [trial["after_x_minus_reference_mm"] for trial in comparisons]},
                     ensure_ascii=True, indent=2))


if __name__ == "__main__":
    main()
