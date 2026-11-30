#!/usr/bin/env python3
"""340-run benchmark (4 PWM sets x 5 motor models x 17 routes, true pose) of the current sources,
reusing tests/run_tree2_postfix_validation.py --feedback unchanged except for the output folder and
the prebuilt headless sketch (no git call). Usage: run_benchmark340.py SKETCH OUT phase [--config C]"""
import sys, types
from pathlib import Path
REPO = Path(__file__).resolve().parents[3] / "RoboticsScienceAndSystems-main"
sys.path.insert(0, str(REPO / "tests"))
import run_tree2_postfix_validation as v  # noqa: E402
sketch, out, phase = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
cfg = sys.argv[5] if len(sys.argv) > 5 and sys.argv[4] == "--config" else None
v.BUILD = sketch; v.OUT = out; out.mkdir(parents=True, exist_ok=True)
v.CONTROLLERS = v.FEEDBACK_CONTROLLERS
v.CONTROLLER_PROPS = {"fix_v2_path": {"tree1.keepRouteDirection": "true", "tree1.feedback": "false"},
                      "fix_v2_path_fb": {"tree1.keepRouteDirection": "true", "tree1.feedback": "true"}}
a = types.SimpleNamespace(config=cfg, dynamics=None)
{"rollouts": v.rollouts, "metrics": v.metrics, "aggregate": v.aggregate}[phase](a)
