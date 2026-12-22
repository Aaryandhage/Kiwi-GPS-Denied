# 13. Phase 1: GPS-free takeoff and hover (simulation)

## Goal

Show that the drone can take off, hold position and land **with GPS off**, using only the vision position
(the simulated ZED VIO) in ArduPilot's EKF3. Done in simulation first. The same script is then used on hardware.

## What Phase 1 includes

| Part | Where |
| --- | --- |
| GPS off, EKF3 on external navigation | [04](04-gps-off-and-ekf-parameters.md) |
| Simulated VIO source, with and without noise | [05](05-vision-source-and-noise.md) |
| Stream rate fix | [06](06-stream-rate.md) |
| Takeoff and hover script, PASS/FAIL rule | [07](07-takeoff-test.md) |
| All results, video and screenshot | [08](08-results.md) |

## Test plan

Pass rule for every flight test: no abort, height within target +/- 0.3 m during a 20 s hold, sideways drift
below 0.5 m, landed and disarmed. Each test starts with a dry run, then a real run. Every run is logged to a CSV.

| # | Test | How | Pass criterion | Status |
| --- | --- | --- | --- | --- |
| 1 | Dry run (checks only, sends nothing) | `vio_takeoff.py` with default `dry_run` | `DRY RUN OK` | Done |
| 2 | First flight, 1 m and 5 m | one run each, before PASS/FAIL logic existed | right order of states, lands near the start | Done (2026-12-17) |
| 3 | Single run with PASS/FAIL, 1 m | `vio_takeoff.py ... dry_run:=false` | `RESULT: PASS` | Done (2026-12-17) |
| 4 | Repeatability, 1 m, 10 runs | `run_repeat.sh 1.0 10` | 10 of 10 PASS | Done: 10/10 |
| 5 | Repeatability, 2 m, 10 runs | `run_repeat.sh 2.0 10` | 10 of 10 PASS | Done: 9/10 first batch, 10/10 final batch |
| 6 | Repeatability, 5 m, 5 runs | `run_repeat.sh 5.0 5` | 5 of 5 PASS | Done: 5/5 |
| 7 | Fresh restart re-test, 1 m | restart everything, then test 3 | `RESULT: PASS` | Done (2026-12-21), video 2026-12-22 |
| 8 | Safety stop: sideways drift limit | `max_drift:=0.01` | ABORT, then LAND | **Open** |
| 9 | Safety stop: height limit | `max_over:=-0.2` | ABORT, then LAND | **Open** |
| 10 | Safety stop: vision lost | Ctrl+C on `sim_vio_source.py` during hold | `ABORT: vision pose is stale`, then LAND | **Open** |
| 11 | Script stopped: Ctrl+C during hold | Ctrl+C in the script terminal | LAND, drone lands and disarms | **Open** |
| 12 | Script stopped: terminal closed / `kill` | close the window, or `kill <pid>` | LAND | **Open** |
| 13 | Pilot takes over | `mode loiter` in MAVProxy during hold | Script stops, does not force LAND | **Open** |

Commands for every test are in [07](07-takeoff-test.md). Numbers per run are in [08](08-results.md).

## Phase 1 status

Core hover tests (1 to 7): **done in simulation**.
Safety stop tests (8 to 13): **open**. Fail-safe design: [14](14-failsafe.md). Run them and record them before the first hardware flight.

## Known limits

- The simulated VIO is Gazebo's true pose plus white noise. It has no real drift, jumps or dropouts.
- One failed run (2 m, first batch, height overshoot 2.477 m) has no known cause. It did not repeat.
- Not yet confirmed: noise was on for the 1 m and 5 m batches.

## Next: Phase 2 (hardware)

See [10](10-hardware-next.md): props off, Cube to Jetson link, ZED position into the Cube, outdoors with GPS
at 1 m, then indoors on the ZED only.
