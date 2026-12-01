# Git audit (read-only)

All commands were run in `D:\Github\aicontrolrobtocis` with `--no-optional-locks`; nothing was checked out, reset or committed.

```bash
git log --all --date=iso-strict --format='%H|%ad|%an|%s' > all_commits.txt
git branch -a -vv > branches.txt ; git remote -v > remotes.txt
# content search (commit names such as "data"/"code" are not informative)
P="RoboticsScienceAndSystems-main/StampC3_Template RoboticsScienceAndSystems-main/DigitalTwin RoboticsScienceAndSystems-main/tests"
for s in 16.85 86.888 ODOMETRY_CALIBRATED_GEOMETRY ODOMETRY_WHEEL_RADIUS_MM est.radius MotorCalibration speedMmS 358.3 wheelRadius; do
  git log --all --format='%h %ad %s' --date=short -S"$s" -- $P; done
git show 8bbd9cc02 -- RoboticsScienceAndSystems-main/StampC3_Template/Controller.h
git show 0a54d0eb3:RoboticsScienceAndSystems-main/StampC3_Template/OdometryModel.h      # defaults 16 / 90 / 358.3
git show 57b0a6300:RoboticsScienceAndSystems-main/tools/analyze_motor_dynamics.py       # MM_COUNT = 2*pi*16/358.3
git diff 0a54d0eb3 8bbd9cc02 -- .../Controller.h .../Controller.cpp > calibration_commit_8bbd9cc02_odometry_diff.patch
git diff 0a54d0eb3 HEAD -- <plant files>   # plant_files_unchanged_check.txt
git merge-base --is-ancestor origin/codex/tree2-measured-forward-v1 main   # true: the side branch is merged
```

Findings: first odometry calibration = `8bbd9cc02` (2026-11-30 14:36:13 UTC); last pre-calibration commit = `0a54d0eb3`
(2026-11-30 14:32:51 UTC). See `../reports/Uncalibrated_Digital_Twin_Reconstruction_Report.md` §2–§4.
