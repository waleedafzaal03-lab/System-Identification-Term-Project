# Crazyflie prediction results for SCE 513

## Run in MATLAB

Extract this ZIP into a writable folder. Make that folder MATLAB's Current Folder and run

```matlab
reproduce_nanodrone_predictions
```

If the flight data are already on your computer, pass the path to the folder containing train and test. For example, use `reproduce_nanodrone_predictions('/home/waleed/nanodrone_data_v1')` after replacing the path with yours. The script uses base MATLAB and is written for R2022b or newer. The first run retrieves about 668 MB of archived predictions, plus 13.4 MB if the flight data are missing. It caches the downloads. Subsequent runs use the cached files. MATLAB writes the plots and results to matlab_output.

The included PDFs and CSVs were generated and numerically checked in Python. The supplied MATLAB implementation passed a syntax check. Its runtime outputs can be compared with the included files.

## Figures and table

| File | Interpretation |
|---|---|
| Figure8_horizon_errors.pdf | Mean forecast error for each of four state groups at every horizon from 1 to 50. The curves use the repository's published scoring procedure. |
| Figure9_Melon_run1.pdf | Ground truth and rolling 50-step forecasts at target times 20–25 s. Orientation is shown as roll, pitch and yaw. A centered 20-sample mean is used only for display. |
| Table6_comparison.csv | Published values from arXiv v1, values recomputed from forecasts, signed differences and flight-aware scores. All 80 published entries are recovered to four decimal places with repository scoring. |
| Figure8_horizon_errors.csv | All 1,000 horizon scores, with both scoring conventions. |
| Physics_rollout_check.csv | The maximum difference at each horizon between our independent RK4 implementation and archived physics forecasts over all three test flights. These are implementation differences rather than errors against the drone measurements. |

## What was reproduced

The evaluation uses the v1.0 flight data and forecast files from repository commit 2d921b57d166fe2debe08a5d39bd07297c5abc39. The test set comprises three Melon flights of 6,499 samples each. With 50-step windows, each flight contributes 6,449 starting states. Every prediction has a measured initial state and a sequence of measured motor speeds. The published model comparison uses five sets of forecasts distributed by the authors. Scoring these forecasts does not require retraining the neural networks.

For an independent check, the constant-state baseline was also calculated directly from measured initial states. The simplified rigid-body baseline was propagated from the measured states and motor inputs using RK4, a 0.01 s sample interval, mass 0.045 kg, gravity 9.81 m/s², thrust coefficient 3.72e-8 N s²/rad², a ceiling of twice the vehicle weight and zero angular acceleration. Its largest position difference from the archived physics forecasts across all windows and horizons was 2.92 mm or less. The archived forecasts provide the Physics scores in the published-table comparison.

## Why the CSV includes two scores

Repository_scoring matches how the authors' comparison routine aligns the forecast with the one-step-ahead truth column in a file containing three successive flights. At horizons above one this shift can pair forecasts near two flight boundaries with observations from the following flight. The repository also uses the scalar component of the relative quaternion directly in its orientation-angle formula.

Within_flight_scoring reads each target from the corresponding raw flight and uses the shortest rotation angle. This keeps all 19,347 valid forecast windows at every horizon. The naive position score at 50 steps is 0.6797 m with repository scoring and 0.6756 m with within-flight scoring. Position is independent of quaternion angle convention. The cumulative column sums all 50 per-horizon mean errors. It has no time multiplier.

## Sources

Busetto et al., Nonlinear System Identification Nano-drone Benchmark, arXiv:2512.14450v1. Figures 8 and 9 and Table 6 are the targets for this comparison. https://arxiv.org/abs/2512.14450v1

Data, forecasts and reference implementation: https://github.com/idsia-robotics/nanodrone-sysid-benchmark/tree/2d921b57d166fe2debe08a5d39bd07297c5abc39

Reference scoring: https://github.com/idsia-robotics/nanodrone-sysid-benchmark/blob/2d921b57d166fe2debe08a5d39bd07297c5abc39/utils/metrics_utils.py
