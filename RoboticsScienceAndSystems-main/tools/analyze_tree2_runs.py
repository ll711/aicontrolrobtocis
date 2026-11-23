"""Analyse measured-forward-v1 versus the archived synthetic Tree2 rollouts.

Reads the CSV traces written by the real Processing 4 sketch classes, computes
route-following metrics (endpoint error, cross-track error, turn recovery, PWM
sign flips) and writes the comparison figures used by
docs/DIGITAL_TWIN_TREE2_COMPARISON.md.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]

ROUTES = {
    'straight': [(0, 0), (300, 0)],
    'right_angle': [(0, 0), (200, 0), (200, 180)],
    'closed_square': [(0, 0), (200, 0), (200, 160), (0, 160), (0, 0)],
    's_curve': [(0, 0), (100, 40), (180, -40), (260, 40), (340, 0)],
    'crossing': [(0, 0), (180, 180), (0, 180), (180, 0), (300, 0)],
    'reverse': [(0, 0), (300, 0)],
    'rotate_start': [(0, 0), (0, 300)],
    'duplicates': [(0, 0), (0, 0), (150, 0), (150, 0), (150, 150)],
}
INITIAL_YAW = {'reverse': math.pi}
ORDER = list(ROUTES)


def load_trace(path):
    """Load either the headless rollout CSV or the GUI trace CSV."""
    data = {key: [] for key in ('t', 'x', 'y', 'yaw', 'left', 'right', 'action', 'diff')}
    with path.open(newline='') as stream:
        reader = csv.DictReader(stream)
        fields = reader.fieldnames or []
        yaw_key = 'yaw' if 'yaw' in fields else 'yaw_rad'
        action_key = 'action' if 'action' in fields else 'tree1_action'
        diff_key = 'diff_pwm' if 'diff_pwm' in fields else None
        for row in reader:
            data['t'].append(float(row['t_ms']))
            data['x'].append(float(row['x_mm']))
            data['y'].append(float(row['y_mm']))
            data['yaw'].append(float(row[yaw_key]))
            data['left'].append(float(row['left_pwm']))
            data['right'].append(float(row['right_pwm']))
            data['action'].append(row[action_key])
            data['diff'].append(float(row[diff_key]) if diff_key
                                else float(row['right_pwm']) - float(row['left_pwm']))
    return {key: np.asarray(value, dtype=object if key == 'action' else float)
            for key, value in data.items()}


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def path_geometry(route):
    points = np.asarray(route, dtype=float)
    starts = points[:-1]
    vectors = points[1:] - points[:-1]
    lengths = np.linalg.norm(vectors, axis=1)
    keep = lengths > 1e-9
    return starts[keep], vectors[keep], lengths[keep]


def project(x, y, route):
    """Return cross-track error, heading error and arc position for each sample."""
    starts, vectors, lengths = path_geometry(route)
    x = np.asarray(x)
    y = np.asarray(y)
    cross = np.zeros_like(x)
    heading_error = np.zeros_like(x)
    arc = np.zeros_like(x)
    for index, (start, vector, length) in enumerate(zip(starts, vectors, lengths)):
        tangent = vector / length
        relative_x = x - start[0]
        relative_y = y - start[1]
        along = np.clip(relative_x * tangent[0] + relative_y * tangent[1], 0.0, length)
        closest_x = start[0] + along * tangent[0]
        closest_y = start[1] + along * tangent[1]
        distance = np.hypot(x - closest_x, y - closest_y)
        if index == 0:
            cross = distance.copy()
            heading_error = wrap(np.arctan2(vector[1], vector[0]) - np.zeros_like(x))
            arc = along.copy()
        else:
            mask = distance < cross
            cross = np.where(mask, distance, cross)
            heading_error = np.where(mask, np.arctan2(vector[1], vector[0]), heading_error)
            arc = np.where(mask, along + lengths[:index].sum(), arc)
    return cross, heading_error, arc


def heading_errors(yaw, route):
    """Signed heading error against the nearest segment, in radians."""
    starts, vectors, lengths = path_geometry(route)
    x = np.zeros_like(yaw)
    cross, tangent_angle, arc = project(np.full_like(yaw, np.nan), x, route)  # shape helper
    heading_error = np.zeros_like(yaw)
    nearest = np.zeros_like(yaw)
    for index, (vector, length) in enumerate(zip(vectors, lengths)):
        angle = np.arctan2(vector[1], vector[0])
        if index == 0:
            heading_error = wrap(angle - yaw)
        else:
            heading_error = heading_error
        nearest = nearest
    # recompute properly below
    return heading_error


def route_metrics(trace, route, initial_yaw=0.0):
    """Compute the comparison metrics for one rollout."""
    x, y, yaw = trace['x'], trace['y'], trace['yaw']
    starts, vectors, lengths = path_geometry(route)
    sample_count = len(x)
    cross = np.full(sample_count, np.inf)
    heading_error = np.zeros(sample_count)
    cumulative = np.concatenate(([0.0], np.cumsum(lengths)))
    for index, (start, vector, length) in enumerate(zip(starts, vectors, lengths)):
        tangent = vector / length
        relative = np.stack((x - start[0], y - start[1]), axis=1)
        along = np.clip(relative @ tangent, 0.0, length)
        closest = start[None, :] + along[:, None] * tangent[None, :]
        distance = np.hypot(x - closest[:, 0], y - closest[:, 1])
        better = distance < cross
        cross = np.where(better, distance, cross)
        heading_error = np.where(better,
                                 wrap(np.arctan2(vector[1], vector[0]) - yaw),
                                 heading_error)
    route_length = float(cumulative[-1])
    actions = list(trace['action'])
    counts = {name: actions.count(name) for name in ('FORWARD', 'REVERSE', 'ROTATE', 'STOP')}
    # Count contiguous ROTATE and FORWARD episodes rather than samples.
    rotate_episodes = sum(1 for i, a in enumerate(actions)
                          if a == 'ROTATE' and (i == 0 or actions[i - 1] != 'ROTATE'))
    forward_episodes = sum(1 for i, a in enumerate(actions)
                           if a == 'FORWARD' and (i == 0 or actions[i - 1] != 'FORWARD'))
    difference = np.asarray(trace['diff'])
    signs = np.sign(difference)
    flips = int(np.sum((signs[1:] != signs[:-1]) & (signs[1:] != 0) & (signs[:-1] != 0)))
    moving = cross[np.isfinite(cross)]
    return dict(
        samples=sample_count,
        seconds=float(trace['t'][-1] / 1000.0),
        goal_error_mm=float(math.hypot(x[-1] - route[-1][0], y[-1] - route[-1][1])),
        cross_track_rms_mm=float(np.sqrt(np.mean(np.square(moving)))) if len(moving) else 0.0,
        cross_track_max_mm=float(np.max(moving)) if len(moving) else 0.0,
        heading_error_rms_deg=float(np.degrees(np.sqrt(np.mean(np.square(heading_error))))),
        rotate_samples=counts['ROTATE'],
        rotate_episodes=int(rotate_episodes),
        forward_episodes=int(forward_episodes),
        reverse_samples=counts['REVERSE'],
        stop_samples=counts['STOP'],
        pwm_sign_flips=flips,
        route_length_mm=route_length,
    )


def turn_recovery(trace, route, window_s=3.0):
    """Cross-track error after passing each interior corner."""
    starts, vectors, lengths = path_geometry(route)
    corners = np.cumsum(lengths)[:-1]
    cumulative = np.concatenate(([0.0], np.cumsum(lengths)))
    sample_cross = np.full(len(trace['x']), np.inf)
    for index, (start, vector, length) in enumerate(zip(starts, vectors, lengths)):
        tangent = vector / length
        relative = np.stack((trace['x'] - start[0], trace['y'] - start[1]), axis=1)
        along = np.clip(relative @ tangent, 0.0, length)
        closest = start[None, :] + along[:, None] * tangent[None, :]
        distance = np.hypot(trace['x'] - closest[:, 0], trace['y'] - closest[:, 1])
        sample_cross = np.minimum(sample_cross, distance)
    results = []
    for corner_arc in corners:
        # Arc position of every sample estimated from the nearest segment.
        arc = np.zeros(len(trace['x']))
        best = np.full(len(trace['x']), np.inf)
        for index, (start, vector, length) in enumerate(zip(starts, vectors, lengths)):
            tangent = vector / length
            relative = np.stack((trace['x'] - start[0], trace['y'] - start[1]), axis=1)
            along = np.clip(relative @ tangent, 0.0, length)
            closest = start[None, :] + along[:, None] * tangent[None, :]
            distance = np.hypot(trace['x'] - closest[:, 0], trace['y'] - closest[:, 1])
            mask = distance < best
            best = np.where(mask, distance, best)
            arc = np.where(mask, cumulative[index] + along, arc)
        passed = np.where(arc >= corner_arc)[0]
        if len(passed) == 0:
            continue
        start_index = int(passed[0])
        window = trace['t'] - trace['t'][start_index] <= window_s * 1000
        window &= trace['t'] >= trace['t'][start_index]
        if not np.any(window):
            continue
        results.append(dict(
            corner_mm=float(corner_arc),
            start_s=float(trace['t'][start_index] / 1000.0),
            time_s=(trace['t'][window] - trace['t'][start_index]) / 1000.0,
            cross_mm=sample_cross[window],
        ))
    return results


def evaluate(directory, routes):
    traces = {}
    for name in routes:
        path = directory / f'{name}.csv'
        if path.is_file():
            traces[name] = load_trace(path)
    return traces


def figure_trajectories(measured, legacy, destination):
    figure, axes = plt.subplots(2, 4, figsize=(16, 8))
    for axis, name in zip(axes.ravel(), ORDER):
        route = np.asarray(ROUTES[name], dtype=float)
        axis.plot(route[:, 0], route[:, 1], '--', color='0.65', linewidth=1.6, label='route')
        if name in measured:
            axis.plot(measured[name]['x'], measured[name]['y'], color='#1f4fd8', linewidth=1.5,
                      label='measured-forward-v1')
        if name in legacy:
            axis.plot(legacy[name]['x'], legacy[name]['y'], color='#d1601f', linewidth=1.2,
                      alpha=0.85, label='synthetic Tree2')
        axis.set_title(f'{name}  (yaw0={math.degrees(INITIAL_YAW.get(name, 0.0)):.0f}°)', fontsize=10)
        axis.set_aspect('equal', adjustable='datalim')
        axis.grid(alpha=0.3)
        axis.tick_params(labelsize=8)
        axis.set_xlabel('x [mm]', fontsize=8)
        axis.set_ylabel('y [mm]', fontsize=8)
    axes[0, 0].legend(fontsize=8, loc='best')
    figure.suptitle('DigitalTwin closed-loop trajectories: measured-forward-v1 vs synthetic Tree2', fontsize=13)
    figure.tight_layout()
    figure.savefig(destination, dpi=130)
    plt.close(figure)


def figure_heading_error(measured, legacy, destination, routes):
    figure, axes = plt.subplots(2, 2, figsize=(13, 8))
    for axis, name in zip(axes.ravel(), routes):
        route = ROUTES[name]
        for traces, label, colour in ((legacy, 'synthetic Tree2', '#d1601f'),
                                      (measured, 'measured-forward-v1', '#1f4fd8')):
            if name not in traces:
                continue
            trace = traces[name]
            starts, vectors, lengths = path_geometry(route)
            heading_error = np.zeros(len(trace['x']))
            cross = np.full(len(trace['x']), np.inf)
            for index, (start, vector, length) in enumerate(zip(starts, vectors, lengths)):
                tangent = vector / length
                relative = np.stack((trace['x'] - start[0], trace['y'] - start[1]), axis=1)
                along = np.clip(relative @ tangent, 0.0, length)
                closest = start[None, :] + along[:, None] * tangent[None, :]
                distance = np.hypot(trace['x'] - closest[:, 0], trace['y'] - closest[:, 1])
                better = distance < cross
                cross = np.where(better, distance, cross)
                heading_error = np.where(better, wrap(np.arctan2(vector[1], vector[0]) - trace['yaw']),
                                         heading_error)
            axis.plot(trace['t'] / 1000.0, np.degrees(heading_error), label=label, color=colour,
                      linewidth=1.2)
        axis.set_title(f'{name}: heading error against path tangent', fontsize=10)
        axis.set_xlabel('time [s]', fontsize=9)
        axis.set_ylabel('heading error [deg]', fontsize=9)
        axis.grid(alpha=0.3)
        axis.legend(fontsize=8)
    figure.suptitle('Heading error during and after turns (positive = route turns left)', fontsize=13)
    figure.tight_layout()
    figure.savefig(destination, dpi=130)
    plt.close(figure)


def figure_pwm(measured, legacy, destination, routes):
    figure, axes = plt.subplots(2, 2, figsize=(13, 8))
    for axis, name in zip(axes.ravel(), routes):
        if name in measured:
            trace = measured[name]
            axis.plot(trace['t'] / 1000.0, trace['left'], color='#1f4fd8', linewidth=1.0,
                      label='measured L')
            axis.plot(trace['t'] / 1000.0, trace['right'], color='#6f93ff', linewidth=1.0,
                      linestyle='--', label='measured R')
        if name in legacy:
            trace = legacy[name]
            axis.plot(trace['t'] / 1000.0, trace['left'], color='#d1601f', linewidth=1.0,
                      alpha=0.8, label='synthetic L')
            axis.plot(trace['t'] / 1000.0, trace['right'], color='#e9a06f', linewidth=1.0,
                      linestyle='--', alpha=0.9, label='synthetic R')
        axis.set_title(f'{name}: left/right PWM', fontsize=10)
        axis.set_xlabel('time [s]', fontsize=9)
        axis.set_ylabel('PWM', fontsize=9)
        axis.grid(alpha=0.3)
        axis.legend(fontsize=7, ncol=2)
    figure.suptitle('Wheel PWM commands per control cycle (50 ms)', fontsize=13)
    figure.tight_layout()
    figure.savefig(destination, dpi=130)
    plt.close(figure)


def figure_pwm_difference(measured, legacy, destination, routes):
    figure, axes = plt.subplots(2, 2, figsize=(13, 8))
    for axis, name in zip(axes.ravel(), routes):
        if name in measured:
            axis.plot(measured[name]['t'] / 1000.0, measured[name]['diff'], color='#1f4fd8',
                      linewidth=1.1, label='measured-forward-v1')
        if name in legacy:
            axis.plot(legacy[name]['t'] / 1000.0, legacy[name]['diff'], color='#d1601f',
                      linewidth=1.0, alpha=0.85, label='synthetic Tree2')
        axis.axhline(0, color='0.4', linewidth=0.8)
        axis.set_title(f'{name}: right minus left PWM', fontsize=10)
        axis.set_xlabel('time [s]', fontsize=9)
        axis.set_ylabel('PWM difference', fontsize=9)
        axis.grid(alpha=0.3)
        axis.legend(fontsize=8)
    figure.suptitle('Differential PWM: sign flips indicate steering oscillation', fontsize=13)
    figure.tight_layout()
    figure.savefig(destination, dpi=130)
    plt.close(figure)


def figure_turn_recovery(measured, legacy, destination, routes):
    figure, axes = plt.subplots(1, len(routes), figsize=(5 * len(routes), 4.2), squeeze=False)
    for axis, name in zip(axes[0], routes):
        for traces, label, colour in ((legacy, 'synthetic Tree2', '#d1601f'),
                                      (measured, 'measured-forward-v1', '#1f4fd8')):
            if name not in traces:
                continue
            for index, recovery in enumerate(turn_recovery(traces[name], ROUTES[name])):
                axis.plot(recovery['time_s'], recovery['cross_mm'], color=colour,
                          linewidth=1.1, alpha=0.55,
                          label=label if index == 0 else None)
        axis.set_title(f'{name}: lateral error after each corner', fontsize=10)
        axis.set_xlabel('time since corner [s]', fontsize=9)
        axis.set_ylabel('cross-track error [mm]', fontsize=9)
        axis.grid(alpha=0.3)
        axis.legend(fontsize=8)
    figure.suptitle('Post-turn lateral error and oscillation', fontsize=13)
    figure.tight_layout()
    figure.savefig(destination, dpi=130)
    plt.close(figure)


def figure_completion(measured_rows, legacy_rows, destination):
    names = ORDER
    times_measured = [float(measured_rows[name]['seconds']) for name in names]
    times_legacy = [float(legacy_rows[name]['seconds']) for name in names]
    errors_measured = [float(measured_rows[name]['goal_error_mm']) for name in names]
    errors_legacy = [float(legacy_rows[name]['goal_error_mm']) for name in names]
    positions = np.arange(len(names))
    figure, axes = plt.subplots(2, 1, figsize=(13, 8), sharex=True)
    axes[0].bar(positions - 0.2, times_legacy, width=0.4, color='#d1601f', label='synthetic Tree2')
    axes[0].bar(positions + 0.2, times_measured, width=0.4, color='#1f4fd8', label='measured-forward-v1')
    axes[0].set_ylabel('completion time [s]')
    axes[0].set_title('Route completion time (scaled PWM reduces forward speed)')
    axes[0].legend()
    axes[0].grid(alpha=0.3, axis='y')
    axes[1].bar(positions - 0.2, errors_legacy, width=0.4, color='#d1601f')
    axes[1].bar(positions + 0.2, errors_measured, width=0.4, color='#1f4fd8')
    axes[1].axhline(5.0, color='#c02020', linestyle='--', linewidth=1.2, label='5 mm criterion')
    axes[1].set_ylabel('endpoint error [mm]')
    axes[1].set_title('Endpoint error (dashed line = strict 5 mm geometric criterion)')
    axes[1].set_xticks(positions)
    axes[1].set_xticklabels(names, rotation=20)
    axes[1].legend()
    axes[1].grid(alpha=0.3, axis='y')
    figure.tight_layout()
    figure.savefig(destination, dpi=130)
    plt.close(figure)


def figure_ablation(ablation, destination):
    groups = ablation['groups']
    labels = list(groups)
    passed = [groups[name]['passed'] for name in labels]
    times = []
    for name in labels:
        route_times = [groups[name]['routes'][route]['seconds'] for route in ORDER
                       if route in groups[name]['routes']]
        times.append(float(np.mean(route_times)) if route_times else 0.0)
    figure, axes = plt.subplots(1, 2, figsize=(12, 4))
    axes[0].bar(labels, passed, color='#356fbe')
    axes[0].set_ylim(0, 9)
    axes[0].set_ylabel('routes within 5 mm')
    axes[0].set_title('A/B/C ablation: strict endpoint passes (of 8)')
    axes[0].grid(alpha=0.3, axis='y')
    axes[1].bar(labels, times, color='#8a5fbf')
    axes[1].set_ylabel('mean completion time [s]')
    axes[1].set_title('A/B/C ablation: mean route time')
    axes[1].grid(alpha=0.3, axis='y')
    figure.tight_layout()
    figure.savefig(destination, dpi=130)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--measured', type=Path, default=ROOT / 'simulation-results/measured-tree2')
    parser.add_argument('--legacy', type=Path, default=ROOT / 'simulation-results/legacy-tree2')
    parser.add_argument('--figures', type=Path, default=ROOT / 'docs/figures')
    parser.add_argument('--metrics', type=Path, default=ROOT / 'docs/tree2_comparison_metrics.json')
    parser.add_argument('--ablation', type=Path, default=ROOT / 'docs/tree2_ablation.json')
    args = parser.parse_args()
    args.figures.mkdir(parents=True, exist_ok=True)

    measured = evaluate(args.measured, ORDER)
    legacy = evaluate(args.legacy, ORDER)
    if not measured or not legacy:
        raise SystemExit('missing rollout traces; run the rollout harness first')

    rows = {}
    for label, traces in (('measured', measured), ('legacy', legacy)):
        rows[label] = {name: route_metrics(traces[name], ROUTES[name], INITIAL_YAW.get(name, 0.0))
                       for name in traces}

    turns = {}
    for label, traces in (('measured', measured), ('legacy', legacy)):
        turns[label] = {}
        for name in traces:
            recoveries = turn_recovery(traces[name], ROUTES[name])
            turns[label][name] = [
                dict(corner_mm=item['corner_mm'], start_s=item['start_s'],
                     max_cross_mm=float(np.max(item['cross_mm'])),
                     mean_cross_mm=float(np.mean(item['cross_mm'])),
                     settled_cross_mm=float(np.mean(item['cross_mm'][-5:])) if len(item['cross_mm']) >= 5 else None)
                for item in recoveries
            ]

    figure_trajectories(measured, legacy, args.figures / 'fig1_trajectories.png')
    turn_routes = ['right_angle', 'closed_square', 's_curve', 'crossing']
    figure_heading_error(measured, legacy, args.figures / 'fig2_heading_error.png', turn_routes)
    pwm_routes = ['right_angle', 's_curve', 'closed_square', 'crossing']
    figure_pwm(measured, legacy, args.figures / 'fig3_pwm_left_right.png', pwm_routes)
    figure_pwm_difference(measured, legacy, args.figures / 'fig4_pwm_difference.png', pwm_routes)
    figure_turn_recovery(measured, legacy, args.figures / 'fig5_post_turn_lateral.png',
                        ['right_angle', 'closed_square', 'crossing'])
    figure_completion(rows['measured'], rows['legacy'], args.figures / 'fig6_completion_error.png')

    ablation_summary = None
    if args.ablation.is_file():
        ablation = json.loads(args.ablation.read_text(encoding='utf-8'))
        figure_ablation(ablation, args.figures / 'fig7_ablation.png')
        ablation_summary = {name: dict(passed=group['passed'], total=group['total'],
                                       forward=group['forward'], forward_speed=group['forward_speed'],
                                       reverse=group['reverse'])
                            for name, group in ablation['groups'].items()}

    metrics = dict(measured=rows['measured'], legacy=rows['legacy'],
                   turn_recovery=turns, ablation=ablation_summary,
                   routes=ROUTES, initial_yaw_deg={key: math.degrees(value) for key, value in INITIAL_YAW.items()})
    args.metrics.write_text(json.dumps(metrics, indent=2) + '\n', encoding='utf-8')
    print('wrote', args.metrics)
    for label in ('measured', 'legacy'):
        passed = sum(1 for name in rows[label]
                     if rows[label][name]['goal_error_mm'] <= 5.0)
        print(label, 'within 5 mm:', passed, 'of', len(rows[label]))
        for name in ORDER:
            if name in rows[label]:
                row = rows[label][name]
                print(f"  {name:14s} t={row['seconds']:6.2f}s err={row['goal_error_mm']:7.3f}mm "
                      f"rot={row['rotate_episodes']} flips={row['pwm_sign_flips']:3d} "
                      f"xte_rms={row['cross_track_rms_mm']:6.2f}mm")


if __name__ == '__main__':
    main()
