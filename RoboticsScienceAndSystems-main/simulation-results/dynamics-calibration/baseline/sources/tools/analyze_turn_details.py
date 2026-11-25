"""Derive the turn-recovery and speed-attribution numbers quoted in the report."""
import json
import math
from pathlib import Path

import numpy as np

from analyze_tree2_runs import ROUTES, ORDER, load_trace, path_geometry, wrap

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

    The reference time is the first sample at or beyond the corner arc length,
    which is also the time origin of fig5_post_turn_lateral.png.
    """
    cross, heading, arc, corner_arcs = heading_and_cross(trace, route)
    corners = corner_arcs[:-1]
    output = []
    for corner in corners:
        passed = np.where(arc >= corner)[0]
        if len(passed) == 0:
            continue
        index = int(passed[0])
        window = (trace['t'] >= trace['t'][index]) & (trace['t'] - trace['t'][index] <= window_s * 1000)
        indices = np.where(window)[0]
        if len(indices) < 5:
            continue
        elapsed = (trace['t'][indices] - trace['t'][index]) / 1000.0
        cross_window = cross[indices]
        heading_window = np.degrees(np.abs(heading[indices]))
        peak = int(np.argmax(cross_window))
        settled = np.where((cross_window <= 2.0) & (np.arange(len(cross_window)) > peak))[0]
        output.append(dict(
            corner_mm=float(corner),
            max_cross_after_mm=float(np.max(cross_window)),
            cross_at_1s_mm=float(np.interp(1.0, elapsed, cross_window)),
            cross_at_2s_mm=float(np.interp(2.0, elapsed, cross_window)),
            cross_at_3s_mm=float(np.interp(3.0, elapsed, cross_window)),
            heading_at_1s_deg=float(np.interp(1.0, elapsed, heading_window)),
            heading_at_2s_deg=float(np.interp(2.0, elapsed, heading_window)),
            settled_time_s=float(elapsed[settled[0]]) if len(settled) else None,
            samples=len(indices),
        ))
    return output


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
            entry = dict(
                corners=corner_metrics(trace, ROUTES[name]),
                speed=speed_metrics(trace),
                rotation_samples=int(sum(1 for a in trace['action'] if a == 'ROTATE')),
                reverse_samples=int(sum(1 for a in trace['action'] if a == 'REVERSE')),
            )
            details[label][name] = entry
    destination = ROOT / 'docs/tree2_analysis_details.json'
    destination.write_text(json.dumps(details, indent=2) + '\n', encoding='utf-8')
    for label in details:
        print(label)
        for name, entry in details[label].items():
            corners = entry['corners']
            summary = ', '.join(
                f"corner@{c['corner_mm']:.0f}mm max_xte={c['max_cross_after_mm']:.2f}mm "
                f"xte2s={c['cross_at_2s_mm']:.2f}mm head2s={c['heading_at_2s_deg']:.1f}deg "
                f"settle={c['settled_time_s']}" for c in corners) or '-'
            print(f"  {name:14s} v={entry['speed']['mean_speed_mm_per_s']:6.1f}mm/s "
                  f"avgPWM={entry['speed']['mean_abs_average_pwm']:5.1f} "
                  f"|diff|={entry['speed']['mean_abs_difference_pwm']:5.1f} {summary}")
    print('wrote', destination)


if __name__ == '__main__':
    main()
