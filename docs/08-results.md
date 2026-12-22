# 08. Test results (simulation)

Phase 1 (GPS-free takeoff and hover). The test plan is in [13-phase-1-test-plan.md](13-phase-1-test-plan.md).

All runs: ArduCopter SITL with GPS disabled and EKF3 on ExternalNav, position from `sim_vio_source.py`,
`vio_takeoff.py` with `hold` 20 s, PASS band target +/- 0.3 m, drift limit 0.5 m.
Date: 2026-12-17. Machine and versions: `01-environment-and-versions.md`.

> **To confirm (author):** the plan was to run these batches with `sim_vio_source.py ... -p noise_xyz:=0.02`
> (2 cm noise). Please confirm that the noise was on for the 1 m, 2 m and 5 m batches before quoting
> them as "with noise".

`z min` and `z max` are heights above the start during the 20 s hold. `z min` is the end of the climb
(the script calls the target "reached" within 0.3 m), so it is lower than the true hold height.

## Summary

| Target | Runs | Passed | Highest `z max` | Largest drift |
| --- | --- | --- | --- | --- |
| 1 m | 10 | 10 | 1.122 m | 0.036 m |
| 2 m (final batch) | 10 | 10 | 2.154 m | 0.041 m |
| 2 m (first batch) | 10 | 9 | 2.477 m (the failed run) | 0.042 m |
| 5 m | 5 | 5 | 5.062 m | 0.038 m |

Overshoot above the target at the end of the climb: about 0.05 to 0.15 m in normal runs.

## 1 m, 10 runs

| Run | Result | z min (m) | z max (m) | Max drift (m) |
| --- | --- | --- | --- | --- |
| 1 | PASS | 0.775 | 1.122 | 0.032 |
| 2 | PASS | 0.753 | 1.052 | 0.033 |
| 3 | PASS | 0.760 | 1.079 | 0.023 |
| 4 | PASS | 0.732 | 1.080 | 0.032 |
| 5 | PASS | 0.768 | 1.057 | 0.032 |
| 6 | PASS | 0.764 | 1.074 | 0.034 |
| 7 | PASS | 0.765 | 1.078 | 0.026 |
| 8 | PASS | 0.769 | 1.109 | 0.036 |
| 9 | PASS | 0.757 | 1.077 | 0.030 |
| 10 | PASS | 0.755 | 1.064 | 0.028 |

## 2 m, final batch, 10 runs

| Run | Result | z min (m) | z max (m) | Max drift (m) |
| --- | --- | --- | --- | --- |
| 1 | PASS | 1.767 | 2.093 | 0.031 |
| 2 | PASS | 1.737 | 2.125 | 0.034 |
| 3 | PASS | 1.767 | 2.101 | 0.032 |
| 4 | PASS | 1.761 | 2.122 | 0.041 |
| 5 | PASS | 1.789 | 2.154 | 0.025 |
| 6 | PASS | 1.791 | 2.088 | 0.033 |
| 7 | PASS | 1.765 | 2.104 | 0.030 |
| 8 | PASS | 1.754 | 2.139 | 0.036 |
| 9 | PASS | 1.767 | 2.085 | 0.030 |
| 10 | PASS | 1.748 | 2.082 | 0.024 |

## 2 m, first batch, 9 of 10

| Run | Result | z min (m) | z max (m) | Max drift (m) |
| --- | --- | --- | --- | --- |
| 1 | PASS | 1.764 | 2.067 | 0.033 |
| 2 | PASS | 1.759 | 2.136 | 0.022 |
| 3 | **FAIL** | 1.831 | **2.477** | 0.026 |
| 4 | PASS | 1.735 | 2.136 | 0.039 |
| 5 | PASS | 1.763 | 2.097 | 0.029 |
| 6 | PASS | 1.767 | 2.054 | 0.032 |
| 7 | PASS | 1.788 | 2.101 | 0.031 |
| 8 | PASS | 1.765 | 2.109 | 0.029 |
| 9 | PASS | 1.774 | 2.161 | 0.042 |
| 10 | PASS | 1.748 | 2.113 | 0.037 |

Run 3 failed because the drone overshot to 2.477 m (limit 2.3 m). Drift was fine. The safety limit
(`max_over` 0.7 m) did not trigger. It did not happen again in the next 10 runs and the cause is **not known**.
The CSV of that batch also had one extra line (16:40:23) from a stray run, probably a second copy of the
script still running. The runner's own count (9 of 10) is correct.

## 5 m, 5 runs

| Run | Result | z min (m) | z max (m) | Max drift (m) |
| --- | --- | --- | --- | --- |
| 1 | PASS | 4.763 | 5.056 | 0.032 |
| 2 | PASS | 4.753 | 5.046 | 0.038 |
| 3 | PASS | 4.742 | 5.047 | 0.033 |
| 4 | PASS | 4.757 | 5.062 | 0.029 |
| 5 | PASS | 4.753 | 5.033 | 0.031 |

## Earlier single runs (2026-12-17)

- First test, 1 m and 5 m, before the PASS/FAIL logic existed: both completed in the right order and landed back within about 3 cm of the start (x 0.019, y 0.022 m).
- Single 1 m run with PASS/FAIL: `z 0.77..1.06 m, max drift 0.04 m`.

## Re-test on 2026-12-21

The 1 m takeoff test was run again after a fresh start of the whole simulation. The author reported it worked
(numbers were not recorded).

## Test evidence (video and screenshot)

| File | What it shows | Date |
| --- | --- | --- |
| [Flight_test_1m.webm](https://drive.google.com/file/d/1EVaksCL8eHV9KTMGZmFSyB5YK_LLnuTl/view?usp=drive_link) (Google Drive, 16 MB) | Screen recording of a 1 m GPS-free takeoff test | 2026-12-22 |
| `results/screenshots/` | Screenshot of the test (to be added) | 2026-12-22 |

The video is a new run, not one of the 2026-12-17 batches above. The numbers for it were not recorded.
The Drive link is unlisted: only people with the link can open it.

## Not done yet

- The three safety stop tests (vision lost, drift limit, height limit): see `07-takeoff-test.md`.
- Any hardware test.
- Tests with VIO drift, jumps or dropouts (the simulated source only adds white noise).

## Raw data

The CSV files with every run are in the `results/` folder (the 2 m first batch includes the extra stray line).
