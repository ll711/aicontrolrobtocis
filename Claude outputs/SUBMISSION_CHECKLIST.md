# SEMTM0043 Assessment 2 — Group 42 submission checklist

Prepared 29 Nov 2026. Report draft: `SEMTM0043_Group42_ScientificReport.docx` (editable) and `.pdf` (rendered).
PDF check: body (title to Conclusion) = 3 A4 pages, Calibri 11 pt, 2 cm margins, about 8 spare lines on page 3;
page 4 = Evidence and sources + References (outside the 3-page body).

## The three Blackboard items

| # | Item | What to upload | Status |
|---|---|---|---|
| 1 | Scientific report | `SEMTM0043_Group42_ScientificReport.pdf` (and the .docx if Word is accepted) | Draft ready. Group must fill student numbers and check against the official template (see below). |
| 2 | Physical-robot and simulation code | `RoboticsScienceAndSystems-main/StampC3_Template/` (firmware), `DigitalTwin/` (Processing simulator), `tests/offline_sim/` (replay and closed-loop tools), `tools/` (analysis), `platformio.ini`, `CMakeLists.txt`, plus this folder's `scripts/` | Choose the firmware version to submit (see open item 6). Exclude `.pio/`, `build-host/`, `.tools/`. |
| 3 | Raw data | `hardware_tests/tree2_physical_runs/physical-1795627750891.csv`, `physical-1795627938649.csv` (unchanged; SHA-256 490e41b5…16a59d, 942935e7…82555c); `simulation-results/tree2-stall-fix/` (replays, ablation, rollouts); calibration data `controldata/`, `data/` | Ready. Third log `physical-1795627526363.csv` is referenced in notes but not present anywhere in the project. |

## Traceability: every figure and key number

| Report item | Source | Configuration / analysis |
|---|---|---|
| Figure 1 | `scripts/make_figures.py` (diagram) | Component split course/group to be confirmed by the group |
| Figure 2, physical numbers in §4 | raw physical CSVs above | `scripts/recompute_physical.py` → `analysis/recomputed_physical_metrics.json`; t = 0 at first `signal == 1` sample |
| δ at hand-back, base 5.87/7.52, 98.7 %/98.5 % match, route, F = 80, rotate 45/60 | `simulation-results/tree2-stall-fix/physical/*_branch_trace.csv`, `*_parameter_fit.csv` | archived replay (`tests/offline_sim/physical_replay_probe.cpp`); δ and base re-read from the traces |
| Figure 3, Table 1, replay headings and wheel speeds | `simulation-results/tree2-stall-fix/physical/open_loop_replay/` | `scripts/recompute_replay.py` → `analysis/recomputed_replay_metrics.json`, `recomputed_replay_phases.json` |
| Closed-loop numbers (E3) | `simulation-results/tree2-stall-fix/ablation/all_runs_metrics.csv`, `run_config.json`, `rollouts/physical_80_45/deadzone_reported_20_23/A_original/right_angle.csv` | scenario `right_angle`; groups `A_original`, `B_original_plus_constraint`; configs `repo_45_35`, `physical_80_45` |
| Tree2 MAE 2.845 PWM | `docs/TREE2_RETRAINING_REPORT.md`, `docs/tree2_evaluation.json` | background only |
| 23 Nov threshold test inconclusive | `hardware_tests/straight_test/analysis/hardware_runs_summary.csv`, `runs/` | self-test displacement −981/+893 → −346/+386 counts |

Rebuild: create a link or copy named `repo` pointing at `RoboticsScienceAndSystems-main`, run `python scripts/recompute_physical.py` and `python scripts/recompute_replay.py` (they read `repo/...`), then `python scripts/make_figures.py repo figures` and `node scripts/build_report.js` (needs the npm `docx` package).

## Open items the group must confirm before submitting

1. **Official template and specification.** The assessment specification PDF, the Group 42 template PDF and the Week 10 slides were not available to me. Check title block, section headings, font/size, whether captions and figures count towards the 3 pages, whether a separate "Evidence and sources" section is allowed, and the required reference style.
2. **Student numbers.** Four placeholders `[ID 1]`–`[ID 4]`. Add a contribution statement only if the template asks for one.
3. **Course-provided versus group-developed components** (Figure 1 and §2). Inferred from the repository: course template = robot I²C interface, 32U4 middleware, odometry template, ideal DT motor model; everything else group. Please confirm.
4. **Firmware constants and route for the 25 Nov runs** (F = 80 with rotate limit 45/60; route (0,0)→(200,0)→(200,180)) are inferred by replay, not recorded. If anyone has the firmware commit or route file, cite it instead.
5. **Source of the 20/23 dead band.** The report says it was reported by group members and is unmeasured. Name the person/method or keep that wording.
6. **Code version to submit.** The current `Tree2MotorController.h` has FORWARD_PWM 80, ROTATE_PWM_LIMIT 60 and the feasibility layer; the 25 Nov runs used firmware without the feasibility layer. State which version the submitted code corresponds to.
7. **Calibrated model provenance.** The report states it was fitted to the 17–19 Nov turning trials (`controldata/`), consistent with its 22–41 / 25–41 PWM support. Confirm.
8. **23 Nov hardware note.** Confirm the group is happy to cite the inconclusive threshold test.
9. **Open the .docx in Microsoft Word** and confirm the body still ends on page 3 (rendered here with Calibri-metric-compatible fonts).
