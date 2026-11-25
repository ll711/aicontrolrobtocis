"""Run the targeted control scenarios through the compiled DigitalTwin classes.

Reuses the real Processing 4 compiler and the real sketch classes; exit code 2
means every scenario completed but at least one missed the strict 5 mm endpoint.
"""
import argparse
import csv
import json
import subprocess
import sys
import uuid
from pathlib import Path

from run_processing_simulation_checks import ROOT, compile_processing_tests


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--processing-root', type=Path, default=ROOT/'.tools/processing4/Processing')
    parser.add_argument('--results-dir', type=Path, default=ROOT/'simulation-results/control')
    parser.add_argument('--legacy', action='store_true', help='Run the archived synthetic Tree2 policy')
    args = parser.parse_args()
    output = ROOT/'build-host'/('processing-control-'+uuid.uuid4().hex)
    jdk, classpath = compile_processing_tests(args.processing_root.resolve(), output)
    subprocess.run([str(jdk/'bin/javac.exe'), '-cp', classpath, '-d', str(output),
                    str(ROOT/'tests/ProcessingControlTests.java')], check=True)
    results = output/'results'
    run = subprocess.run([str(jdk/'bin/java.exe'), '-Dtree2.legacy=' + str(args.legacy).lower(),
                          '-cp', classpath, 'ProcessingControlTests', str(results)])
    if run.returncode not in (0, 2):
        raise RuntimeError('Control scenario harness failed')
    destination = args.results_dir.resolve()
    destination.mkdir(parents=True, exist_ok=True)
    for path in results.glob('*.csv'):
        (destination/path.name).write_bytes(path.read_bytes())
    with (results/'control_summary.csv').open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    report = {
        'tree2': 'legacy' if args.legacy else 'measured-forward-v1',
        'physics_step_ms': 10,
        'control_step_ms': 50,
        'goal_tolerance_mm': 5,
        'scenarios': rows,
        'passed': sum(row['success'] == 'true' for row in rows),
        'total': len(rows),
        'harness_exit': run.returncode,
    }
    (destination/'control_report.json').write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    print('Saved control report:', destination/'control_report.json')
    raise SystemExit(run.returncode)


if __name__ == '__main__':
    main()
