"""Offline analysis of a CLOSED, entirely STOPPED Straight_Stop_Pilot_V1 log.

No serial/device access. Original logs are never changed. Replay is a new
double-precision Euler calculation, NOT pose telemetry measured on the robot.
"""
from pathlib import Path
import argparse
import csv
import hashlib
import json
import math
import re

COLUMNS = ('sample_ms,command_ms,left_count,right_count,state,reason,left_request,'
           'right_request,motor_ack,encoder_ok,motor_fail,encoder_fail,dropped_rows,'
           'nz_seq,nz_attempt_ms,nz_result,zero_attempt_ms').split(',')
UINT32 = 2**32
COUNT_KEYS = ('left_count', 'right_count')
UINT_KEYS = ('sample_ms', 'command_ms', 'motor_fail', 'encoder_fail',
             'dropped_rows', 'nz_seq', 'nz_attempt_ms', 'zero_attempt_ms')
FIXED_GEOMETRY = {'radius_mm': [16.0, 16.85], 'separation_mm': 90.0,
                  'counts_per_revolution': 358.3}


def count_delta(current, previous):
    """Course OdometryModel_c::countChange signed 32-bit rollover convention."""
    delta = current - previous
    if delta > 2**31 - 1:
        delta -= UINT32
    if delta < -2**31:
        delta += UINT32
    return delta


def clock_delta(current, previous):
    return (current - previous) % UINT32


def replay(rows, radius_mm):
    """Baseline first count pair; old-heading Euler; no extra multiplication by dt."""
    x = y = theta = mean_travel = 0.0
    scale = 2 * math.pi * radius_mm / 358.3
    for old, new in zip(rows, rows[1:]):
        left = count_delta(new['left_count'], old['left_count']) * scale
        right = count_delta(new['right_count'], old['right_count']) * scale
        ds = (left + right) / 2
        x += ds * math.cos(theta)
        y += ds * math.sin(theta)
        theta += (right - left) / 90.0
        mean_travel += ds
    return {'radius_mm': radius_mm, 'separation_mm': 90.0,
            'counts_per_revolution': 358.3, 'mm_per_count': scale,
            'x_mm': x, 'y_mm': y, 'theta_rad_unwrapped': theta,
            'theta_deg_unwrapped': math.degrees(theta),
            'signed_mean_wheel_travel_mm': mean_travel,
            'initial_local_pose': [0.0, 0.0, 0.0]}


def parse_raw(raw):
    text = raw.decode('utf-8', errors='replace')
    lines = text.splitlines()
    rows, boundaries, problems = [], [], []
    for i, original in enumerate(lines):
        line = original.strip()
        if not line:
            continue
        numeric = line[0].isdigit() or line[0] in '-,'
        # A capture may start halfway through a serial row. Even a plausible
        # numeric first line is unanchored; retain it in raw + exclusion record.
        if numeric and (i == 0 or (i == len(lines)-1 and not text.endswith(('\r', '\n')))):
            boundaries.append({'line': i+1, 'text': original,
                               'reason': 'unanchored first line' if i == 0 else 'unterminated last line'})
            continue
        if not numeric:
            if any(marker in line for marker in ('RSS_STRAIGHT_STOP_PILOT', 'ESP-ROM', 'rst:', 'boot:')):
                problems.append(f'boot/banner text in passive capture at line {i+1}')
            elif line == ','.join(COLUMNS) and not rows:
                continue
            elif i == 0:
                # Opening the read-only capture can leave an undecodable prefix
                # before the first newline. Exclude that entire unanchored line;
                # never salvage its CSV-looking suffix. Boot evidence above is
                # still an error, and identical garble inside the log is an error.
                boundaries.append({'line': i+1, 'text': original,
                                   'reason': 'unanchored nonnumeric first-line fragment'})
            else:
                problems.append(f'unexpected nonnumeric line {i+1}: {original[:120]}')
            continue
        parts = line.split(',')
        if len(parts) != len(COLUMNS) or not all(re.fullmatch(r'-?\d+', p) for p in parts):
            problems.append(f'malformed internal numeric line {i+1}')
            continue
        rows.append(dict(zip(COLUMNS, map(int, parts))))
    return rows, boundaries, problems


def analyse(raw, metadata, label=None, reference_mm=None, max_gap_ms=30):
    rows, boundaries, problems = parse_raw(raw)
    notes = []
    if len(rows) < 2:
        problems.append('fewer than two anchored complete rows')
    if metadata.get('application_bytes_written') != 0:
        problems.append('capture metadata does not establish zero application bytes written')
    for key in COUNT_KEYS:
        if any(not -2**31 <= row[key] < 2**31 for row in rows):
            problems.append(f'{key} outside signed int32 range')
    for key in UINT_KEYS:
        if any(not 0 <= row[key] < UINT32 for row in rows):
            problems.append(f'{key} outside uint32 range')
    required = {'state': 5, 'left_request': 0, 'right_request': 0,
                'motor_ack': 1, 'encoder_ok': 1, 'motor_fail': 0,
                'encoder_fail': 0, 'dropped_rows': 0}
    for key, expected in required.items():
        if any(row[key] != expected for row in rows):
            problems.append(f'{key} not always {expected}')
    for key in ('reason', 'nz_seq', 'nz_attempt_ms', 'nz_result'):
        if rows and any(row[key] != rows[0][key] for row in rows):
            problems.append(f'{key} changed; stop state or nonzero-request history not stable')
    if any(not 1 <= row['reason'] <= 13 for row in rows):
        problems.append('invalid or absent STOPPED reason')
    if any(row['nz_result'] not in (0, 1, 2, 3) for row in rows):
        problems.append('invalid nz_result')
    if any(row['zero_attempt_ms'] != row['command_ms'] for row in rows):
        problems.append('latest motor command is not identified as a zero attempt')
    intervals = [clock_delta(b['sample_ms'], a['sample_ms']) for a, b in zip(rows, rows[1:])]
    command_intervals = [clock_delta(b['command_ms'], a['command_ms']) for a, b in zip(rows, rows[1:])]
    if any(dt == 0 or dt > max_gap_ms for dt in intervals):
        problems.append(f'sample clock duplicate/reset or internal gap exceeds {max_gap_ms} ms; do not bridge')
    if any(dt == 0 or dt > max_gap_ms for dt in command_intervals):
        problems.append(f'command clock duplicate/reset or internal gap exceeds {max_gap_ms} ms')
    if any(clock_delta(row['command_ms'], row['sample_ms']) > 30 for row in rows):
        problems.append('command/sample timing inconsistent or older than 30 ms')
    elapsed = [0]
    for dt in intervals:
        elapsed.append(elapsed[-1] + dt)
    changed = [i for i in range(1, len(rows))
               if any(rows[i][key] != rows[i-1][key] for key in COUNT_KEYS)]
    wheels = {}
    for key in COUNT_KEYS:
        ds = [count_delta(b[key], a[key]) for a, b in zip(rows, rows[1:])]
        wheels[key] = {'first': rows[0][key] if rows else None,
                       'last': rows[-1][key] if rows else None,
                       'net_counts': sum(ds), 'positive_counts': sum(d for d in ds if d > 0),
                       'negative_counts': sum(d for d in ds if d < 0),
                       'absolute_counts': sum(abs(d) for d in ds),
                       'largest_abs_sample_increment': max(map(abs, ds), default=0)}
    if not changed:
        notes.append('No observed count change; this is not a measured displacement validation.')
    timing_valid = not any(dt == 0 or dt > max_gap_ms for dt in intervals)
    stationary = None
    if rows and timing_valid:
        stationary = {
            'pre_motion_stationary_ms': elapsed[changed[0]-1] if changed else elapsed[-1],
            'post_motion_stationary_ms': elapsed[-1]-elapsed[changed[-1]] if changed else elapsed[-1],
            'first_change_interval_elapsed_ms': [elapsed[changed[0]-1], elapsed[changed[0]]] if changed else None,
            'last_change_sample_elapsed_ms': elapsed[changed[-1]] if changed else None,
            'definition': 'Both counts unchanged; durations are observed lower bounds, not proof of chassis stillness.',
        }
        if changed and min(stationary['pre_motion_stationary_ms'], stationary['post_motion_stationary_ms']) < 1000:
            notes.append('Less than 1 second observed unchanged counts at one endpoint; inspect placement/capture timing.')
    replayed = [replay(rows, radius) for radius in FIXED_GEOMETRY['radius_mm']] if not problems else None
    if reference_mm is not None:
        if not math.isfinite(reference_mm):
            raise ValueError('reference displacement must be finite')
        if replayed:
            for model in replayed:
                model['x_estimate_minus_reference_mm'] = model['x_mm'] - reference_mm
                model['reference_minus_x_estimate_mm'] = reference_mm - model['x_mm']
                model['relative_x_error_percent'] = 100 * (model['x_mm'] - reference_mm) / reference_mm if reference_mm else None
    return {
        'status': 'CHECK_REQUIRED' if problems else 'PASS_PASSIVE_TELEMETRY',
        'label': label, 'complete_rows': len(rows), 'motion_count_change_observed': bool(changed),
        'scope': 'Entire capture is STOPPED with fresh encoder/zero-command ACKs; physical power, contact, displacement and slip require user observations.',
        'model_kind': 'OFFLINE_DOUBLE_PRECISION_EULER_REPLAY_NOT_ONBOARD_POSE_TELEMETRY',
        'model_equations': 'ds=(dl+dr)/2; dtheta=(dr-dl)/B; x+=ds*cos(old_theta); y+=ds*sin(old_theta); theta+=dtheta; no extra dt factor',
        'geometry_fixed': FIXED_GEOMETRY,
        'reference': None if reference_mm is None else {
            'signed_displacement_mm_supplied': reference_mm,
            'uncertainty_mm': None,
            'note': 'Supplied scalar only, not an exact ground truth. Keep start/end readings, uncertainty, surface and user wording in trial context. Comparison assumes approximately straight motion along initial +x.'},
        'offline_replays': replayed,
        'replay_suppressed_if_invalid': bool(problems),
        'counts': wheels, 'stationarity': stationary,
        'sample_interval_ms': {'min': min(intervals) if intervals else None,
                               'max': max(intervals) if intervals else None,
                               'mean': sum(intervals)/len(intervals) if intervals else None},
        'observed_duration_ms': elapsed[-1] if rows and timing_valid else None,
        'maximum_accepted_gap_ms': max_gap_ms,
        'first_row': rows[0] if rows else None, 'last_row': rows[-1] if rows else None,
        'boundary_lines_preserved_and_excluded': boundaries,
        'errors': problems, 'notes': notes,
        'raw_sha256': hashlib.sha256(raw).hexdigest(),
        'capture_started_utc': metadata.get('started_utc'),
        'capture_application_bytes_written': metadata.get('application_bytes_written'),
        'source_metadata_fixture': metadata.get('fixture_provenance'),
    }, rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--label')
    parser.add_argument('--reference-mm', type=float, help='Signed independently measured displacement; never substitute target distance')
    parser.add_argument('--max-gap-ms', type=int, default=30, help='Reject rather than interpolate larger internal gaps (default 30)')
    args = parser.parse_args()
    if not 1 <= args.max_gap_ms <= 1000:
        parser.error('--max-gap-ms must be 1..1000; record any departure from default')
    output = args.capture / 'passive-pilot-analysis.json'
    csv_output = args.capture / 'passive-pilot-readings.csv'
    if output.exists() or csv_output.exists():
        raise SystemExit('Refusing to overwrite prior passive analysis; keep original raw and prior result immutable.')
    metadata_path = args.capture / 'capture-metadata.json'
    metadata_bytes = metadata_path.read_bytes()
    metadata = json.loads(metadata_bytes.decode('utf-8-sig'))
    raw = (args.capture / 'serial-raw.bin').read_bytes()
    result, rows = analyse(raw, metadata, args.label, args.reference_mm, args.max_gap_ms)
    result['metadata_sha256'] = hashlib.sha256(metadata_bytes).hexdigest()
    result['analysis_script_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    course_model = Path(__file__).resolve().parents[2] / 'Odometry_Radius_Candidate_V2' / 'OdometryModel.cpp'
    result['model_source'] = str(course_model)
    result['model_source_sha256'] = hashlib.sha256(course_model.read_bytes()).hexdigest() if course_model.is_file() else None
    with csv_output.open('x', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=COLUMNS)
        writer.writeheader()
        writer.writerows(rows)
    with output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({key: result[key] for key in
                     ('status', 'complete_rows', 'motion_count_change_observed', 'stationarity',
                      'counts', 'offline_replays', 'errors', 'notes')}, ensure_ascii=False, indent=2, allow_nan=False))
    return 1 if result['errors'] else 0


if __name__ == '__main__':
    raise SystemExit(main())
