# Reading the odometry comparison tables

The individual straight and turn trials came from one robot moved by hand with motor power off. Each model uses the same recorded signed encoder increments for a given trial. Every replay starts in local coordinates with zero position and heading. Distance is in millimetres. Positive heading is anticlockwise when viewed from above. The repository files described below contain separate motor-driven tests and simulations.

| Model prefix | Common wheel radius (mm) | Wheel spacing (mm) | Counts per revolution |
|---|---:|---:|---:|
| `code` | 16.00 | 90.00 | 358.3 |
| `radius` | 16.85 | 90.00 | 358.3 |
| `calibrated` | 16.85 | 86.88825006977393 | 358.3 |

The original ruler calibration used six forward runs, three each at nominal 200 and 400 mm. The effective radius was fixed before these straight validation runs. The effective spacing was fitted to the ten quarter-turns and fixed before the ten half-turns.

## Trial endpoints

| File | Rows | Fields and interpretation |
|---|---:|---|
| `straight_trials.csv` | 15 | `straight_100` contains five forward and five reverse runs. `straight_200` contains five new forward runs at a distance previously used during radius fitting. `reference_mm` is the observed displacement of the same chassis point along the ruler. `*_x_mm` is the estimated displacement along the initial heading. `*_error_mm` equals estimated x minus the signed ruler reference. |
| `turn_trials.csv` | 20 | `turn_90` contains the ten spacing calibration trials. `turn_180` contains ten independent half-turns. Each angle is the signed net change from the starting heading. `*_error_deg` equals encoder angle minus `reference_deg`. Keep the signs of +180° and −180° when calculating errors. `start_axis_deg`, `end_axis_deg` and `observation` describe the external reference and reported physical conditions. |

`trial_id` joins the endpoint table to the increment file. `source_id` identifies the archived capture. `n_frames` counts the complete frames in the original analysis window. The two count columns at each endpoint are net wheel increments over the whole window. On the straight plot, the extra change in x from also updating the wheel spacing is at most 0.032 mm across the 15 runs. All three results are in the CSV.

Ruler readings and alignment to the printed axes are approximate. Several hand turns ended with a small displacement of the chassis. One observer estimated about 5 mm rightward movement on clockwise validation trial 4. Independent time-resolved lateral position was unavailable.

## Summary statistics

`metrics.csv` gives equal weight to each physical run. `dataset` identifies the measurement and `group` selects all repeats or one direction. Use `turn_180` for independent heading performance. Each row identifies its model, quantity and unit.

- `mean_signed_error` is the mean of estimate minus signed reference.
- `mean_direction_normalized_error` is the mean of sign(reference) times signed error. A negative value indicates a short estimate in the direction of travel. This retains the magnitude bias when the signs of the movements differ.
- `mae` is mean absolute error. `rmse` is the square root of mean squared error.
- `rmse_reduction_vs_code` is the default RMSE minus the listed model’s RMSE on the same trials. `rmse_reduction_vs_code_pct` divides this difference by the default RMSE and multiplies by 100. Its denominator is the default model’s endpoint error on the indicated hand-moved trials. The team robot’s powered path deviation requires separate measurements.

## Replaying the increments

`encoder_changes.csv` contains 16,194 records from 35 trials. The first row of each trial has zero increments. Subsequent rows give signed changes from the previous original frame. All nonzero increments and the final frame are retained. Gaps in `sample_index` contain consecutive original frames with both increments zero. `elapsed_s` is relative device time measured from the first analysed frame of that trial. This compact stream reproduces displacement and heading. Estimating wheel velocity requires restoring the original timing of the stationary intervals.

Read the rows in their original order within each trial. A positive count means forward wheel rotation. Code that expects absolute encoder values can start both counters at zero and take cumulative sums. The first pair initialises the odometry baseline. For each subsequent pair, convert each increment to wheel distance using 2π times radius divided by counts per revolution. Project the mean wheel distance along the previous heading, then add right-minus-left wheel distance divided by spacing to the heading in radians. Convert heading to degrees at the endpoint.

The input archive used for this comparison has SHA-256 `33cbb9dada270e091bffc062313a06d982c45800aa323fa00122e1b9a29afbd7`. The full source and selected angular byte ranges were hash-checked before decoding. The replay also reproduced the verified straight and turning endpoint columns in that archive.

## Native code check and supporting records

| File | Rows | What each row represents |
|---|---:|---|
| `cpp_endpoints.csv` | 105 | One endpoint from the team's C++ model compiled for Windows, keyed by `trial_id` and `model`. Model values `code_default`, `radius_only` and `calibrated` correspond to the three rows of the geometry table. The output gives local x, y and unwrapped heading. Over all 35 trials, the largest absolute differences from independent double-precision replay were 0.000750 mm in x, 0.000046 mm in y and 0.001181° in heading. |
| `straight_calibration_and_pilots.csv` | 10 | Six radius-fit trials and four later pilot runs. Columns distinguish the nominal target from the reported ruler endpoint. For the first nominal 300 mm pilot, the observer confirmed approximately 400 mm of actual travel. The flags identify inclusion in the radius fit and the main validation series. |
| `repo_motor_turns.csv` | 2 | One motor-driven TURN segment in each direction from the team repository. Encoder increments are the differences between the first and last counts within the phase. PWM commands are sample-weighted means over that phase. Logged signed heading change is the difference after unwrapping the recorded heading in radians, converted to degrees. Positive is anticlockwise. The commanded target and recorded encoder heading are both available. Neither run has an independent heading measurement. |
| `repo_simulated_corner.csv` | 2 | One repository simulation of the same right-angle route per motor-dynamics model. Both use the deployed policy at gain 1. The repository computed whole-route cross-track RMS and maximum error and the final goal error. Each row links its archived metrics. |
| `simulated_corner_trace.csv` | 393 | Time samples of the two simulated right-angle trajectories. `motor_dynamics` selects the simulation, `t_ms` gives its elapsed time, `signed_cross_mm` its signed cross-track error and `segment` the route segment. These coordinates and headings describe simulated motion. |
| `matched_pwm_sessions.csv` | 16 | First recorded trial of each of eight held-out physical sessions compared with two motor models. The same recorded PWM sequence drives both simulations. Position and yaw RMS use the recorded onboard encoder estimate as reference. The summary in the handout gives each session equal weight. Source links resolve to the pinned repository report. |
| `matched_pwm_trace.csv` | 2,900 | Two representative sessions at commanded left and right 75°. Each provides a recorded encoder series and two simulated series on their original time grids. `relative_heading_deg` subtracts each series’ starting heading. `recorded_phase` applies to the physical stream. Absolute heading is in radians and elapsed time is in milliseconds. |

In the motor comparisons, `ideal` and `calibrated` label different motor dynamics. The simulation policy called `deployed` is the repository’s policy snapshot. Its name alone does not establish the firmware version used on the team robot. For the simulated corner metric, take the root mean square of `signed_cross_mm` at all samples after time zero. Retain the initial sample when drawing the trajectory.
