"""Derive the turn-recovery and speed-attribution numbers quoted in the report."""
import json
import math
from pathlib import Path

import numpy as np
import pandas as pd

from analyze_tree2_runs import ROUTES, ORDER, load_trace, path_geometry, wrap
from tree2_dynamics_metrics import geometry, corner_metrics as corrected_corner_metrics

ROOT = Path(__file__).resolve().parents[1]
RESULTS = {'measured': ROOT / 'simulation-results/measured-tree2',
           'legacy': ROOT / 'simulation-results/legacy-tree2'}


def heading_and_cross(trace, route):
    starts, vectors, lengths = path_geometry(route)
    cross = np.full(len(trace['x']), np.inf)
    heading = np.zeros(len(trace['x']))
    cumulative = np.concatenate(([0.0], np.cumsum(lengths)))
    arc = np.zeros(len(trace['x']))
    for index, (start, vector, length) in enumerate(zip(starts, vectors, lengths)):
        tangent = vector / length
        relative = np.stack((trace['x'] - start[0], trace['y'] - start[1]), axis=1)
        along = np.clip(relative @ tangent, 0.0, length)
        closest = start[None, :] + along[:, None] * tangent[None, :]
        distance = np.hypot(trace['x'] - closest[:, 0], trace['y'] - closest[:, 1])
        better = distance < cross
        cross = np.where(better, distance, cross)
        heading = np.where(better, wrap(np.arctan2(vector[1], vector[0]) - trace['yaw']), heading)
        arc = np.where(better, cumulative[index] + along, arc)
    return cross, heading, arc, np.cumsum(lengths)


def corner_metrics(trace, route, window_s=3.0):
    """Lateral/heading error measured from the moment the corner is passed.

    Reference the outgoing segment using monotonic Tree1 progress. Report
    first entry, continuous dwell and sustained-to-window-end separately;
    truncate at the next corner or STOP. Historical unsigned fig5 is superseded.
    """
    if window_s != 3.0:
        raise ValueError('Corrected metric contract uses a 3 s window')
    if 'progress' not in trace:
        raise ValueError('Monotonic Tree1 progress is required; nearest-path corner detection is ambiguous')
    frame = pd.DataFrame(dict(t_ms=trace['t'],x_mm=trace['x'],y_mm=trace['y'],
                              yaw=trace['yaw'],action=trace['action'],progress=trace['progress']))
    return corrected_corner_metrics(frame,geometry(frame,route))


def speed_metrics(trace):
    actions = list(trace['action'])
    forward = np.array([a in ('FORWARD', 'REVERSE') for a in actions])
    average = (trace['left'] + trace['right']) / 2.0
    difference = trace['right'] - trace['left']
    moving = forward
    return dict(
        mean_abs_average_pwm=float(np.mean(np.abs(average[moving]))) if moving.any() else 0.0,
        mean_abs_difference_pwm=float(np.mean(np.abs(difference[moving]))) if moving.any() else 0.0,
        mean_speed_mm_per_s=float(np.sum(np.hypot(np.diff(trace['x']), np.diff(trace['y'])))
                                  / ((trace['t'][-1] - trace['t'][0]) / 1000.0)),
        fraction_forward=float(np.mean(np.array([a == 'FORWARD' for a in actions]))),
    )


def main():
    details = {}
    for label, directory in RESULTS.items():
        details[label] = {}
        for name in ORDER:
            path = directory / f'{name}.csv'
            if not path.is_file():
                continue
            trace = load_trace(path)
            trace['progress'] = pd.read_csv(path).progress.to_numpy()
            entry = dict(
                corners=corner_metrics(trace, ROUTES[name]),
                speed=speed_metrics(trace),
                rotation_samples=int(sum(1 for a in trace['action'] if a == 'ROTATE')),
                reverse_samples=int(sum(1 for a in trace['action'] if a == 'REVERSE')),
            )
            details[label][name] = entry
    # Preserve the historical report and its inputs. This is the corrected
    # signed/censored result, never a silent overwrite of the earlier numbers.
    destination = ROOT / 'docs/tree2_analysis_details_corrected.json'
    destination.write_text(json.dumps(details, indent=2) + '\n', encoding='utf-8')
    for label in details:
        print(label)
        for name, entry in details[label].items():
            corners = entry['corners']
            summary = ', '.join(
                f"segment={c['segment']} status={c['status']} first={c.get('first_entry_s')} "
                f"dwell={c.get('dwell_start_s')} sustained={c.get('sustained_to_window_end_s')}"
                for c in corners) or '-'
            print(f"  {name:14s} v={entry['speed']['mean_speed_mm_per_s']:6.1f}mm/s "
                  f"avgPWM={entry['speed']['mean_abs_average_pwm']:5.1f} "
                  f"|diff|={entry['speed']['mean_abs_difference_pwm']:5.1f} {summary}")
    print('wrote', destination)


if __name__ == '__main__':
    main()
