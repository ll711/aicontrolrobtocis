# SEMTM0043 Group 42 – scientific report (whole project)

Built in LaTeX to match the group-report template (A4, two columns, Latin Modern Sans 10 pt).
The whole report – body, Evidence and sources, References – fits in 3 pages.

## Files
- SEMTM0043_42_Groupwork_ScientificReport.pdf – report
- latex/ (also zipped) – .tex source + figures; compile with `pdflatex` twice (works on Overleaf)
- scripts/ – recompute every number and redraw the figures from raw logs
- analysis/ – JSON outputs of the scripts

## Regenerate (Python 3, pandas, numpy, matplotlib)
REPO="<...>/aicontrolrobtocis/RoboticsScienceAndSystems-main"
LOGS="<...>/aicontrolrobtocis/路径复现/logs"
python scripts/seven_routes.py "$LOGS" analysis                                                  # Table 2, Fig. 1 data
python scripts/speed_and_odometry.py "$LOGS" "$REPO/hardware_tests/tree2_physical_runs" analysis  # Fig. 3, odometry check
python scripts/make_figures_v5.py "$REPO" "$LOGS" analysis latex                                # figures
cd latex && pdflatex SEMTM0043_42_Groupwork_ScientificReport.tex && pdflatex SEMTM0043_42_Groupwork_ScientificReport.tex

Table 3 values come directly from simulation-results/tree2-stall-fix/ablation/all_runs_metrics.csv (scenario right_angle).
