Simulation outputs of the real-vehicle feedback round (SIM-ONLY; not hardware results).

main_rv / main_dz / main_all   B, G, G-DZ, G-DZ-V2 and single-module ablations; routes rv (data/rv_routes.csv),
                               dz (tree2_deadzone_compensation/data/dz_routes.csv), all (bench + team).
whatif_rv / whatif_all         WHAT-IF tree2.dz.stallBoostMax=19 (folders *_boost19). NOT deployed.
identity                       G-DZ vs G-DZ-V2 with every new module off (trace-identical).
recheck_tmp                    leftover of a re-run check after the Java no-feedback fix (identical to main_all;
                               could not be deleted: deletion is not permitted in this folder). Ignore.

The s1130_* conditions were re-run once after the straight-start interval of the right wheel was corrected
from the first draft (30/38/45) to the data (41/43/45); the folders contain only the corrected runs.
Each folder: <group>/45/<condition>/calibrated/{summary.csv,routes.csv,<route>.csv}; all_runs.csv per campaign.
