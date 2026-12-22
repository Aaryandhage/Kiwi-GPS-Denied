# 07. The GPS-free takeoff test

## What the script does

`scripts/vio_takeoff.py` takes off, holds, and lands using only MAVROS and the vision position.
It never reads GPS. The same script is meant to run in simulation and on the Jetson.

States, in order:

| State | What happens |
| --- | --- |
| WAIT | Waits until MAVROS is connected, the pose is at least 10 Hz and fresh, z is below 1 m, and the drone is disarmed. All true for 3 s. |
| ORIGIN | Publishes the EKF origin (`/mavros/global_position/set_gp_origin`) for 1.5 s. Any valid latitude/longitude works indoors. |
| MODE | Switches to GUIDED. |
| ARM | Arms. If refused, it stops and prints that. |
| TAKEOFF | Sends the MAVROS takeoff command for `target` metres. Waits until height is within `tolerance` of the target. |
| HOLD | Streams a position setpoint at the hold point for `hold` seconds. |
| LAND | Switches to LAND, waits for disarm. |

## Safety

- **Dry run is the default.** It checks the readings and prints the plan. It sends nothing to the drone.
- It switches to LAND if the pose is stale for more than 0.5 s, if the drone is more than 0.7 m above the target, or if it drifts more than 1.5 m sideways (all adjustable).
- It switches to LAND if MAVROS loses the flight controller.
- **Ctrl+C, a closed terminal, lost SSH, `kill`, or any error in the script also switches to LAND** (retried until the mode is LAND). See [14-failsafe.md](14-failsafe.md).
- If the pilot changes the mode with the RC, the script stops commanding and does nothing more.
- Always keep the RC in hand on hardware.

## Pass or fail

After the hold the script prints one line and exits 0 (pass) or 1 (fail):

```
RESULT: PASS  target 1.0 m  z 0.77..1.06 m  max drift 0.04 m
```

PASS means: no abort, height stayed within `target +/- pass_alt` (default 0.3 m) and sideways drift stayed
below `pass_drift` (default 0.5 m) during the hold, and the drone landed and disarmed.
Heights are measured from the start. The lowest value in the hold is the end of the climb,
because the script declares "reached" within `tolerance` (0.3 m) of the target.

## Parameters

Set with `-p name:=value`.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `target` | 1.0 | Height above the start, metres. |
| `hold` | 20.0 | Hold time, seconds. |
| `dry_run` | true | Set `false` to really fly. |
| `tolerance` | 0.3 | "Reached" when within this of the target. |
| `max_over` | 0.7 | Abort if higher than target + this. |
| `max_drift` | 1.5 | Abort if sideways drift from the hold point is bigger. |
| `pose_timeout` | 0.5 | Abort if no pose for this many seconds. |
| `min_pose_rate` | 10.0 | Pose rate needed before arming, Hz. |
| `climb_speed_min` | 0.3 | Only used to size the takeoff timeout. |
| `origin_lat`, `origin_lon`, `origin_alt` | 28.6139, 77.2090, 216.0 | EKF origin. |
| `pass_alt` | 0.3 | PASS band around the target. |
| `pass_drift` | 0.5 | PASS limit for sideways drift. |
| `log_csv` | empty | File to append one result line to. |

## Commands

Use the folder that contains `vio_takeoff.py` (and `run_repeat.sh`). The simulation (steps 0 to 6 of
`03-start-the-simulation.md`) must be running.

Check nothing old is running:

```bash
pgrep -af "vio_takeoff|run_repeat"        # should print nothing
```

Dry run (sends nothing):

```bash
source /opt/ros/humble/setup.bash
python3 scripts/vio_takeoff.py --ros-args -p use_sim_time:=true -p target:=1.0
```

Expected: `readings good: ...` then `DRY RUN OK`.

Real flight in simulation, 1 m:

```bash
python3 scripts/vio_takeoff.py --ros-args -p use_sim_time:=true -p target:=1.0 -p dry_run:=false
```

Expected order: `ORIGIN`, `MODE`, `ARM`, `TAKEOFF`, `reached ... m, holding`, `HOLD`, `LAND`,
`landed and disarmed`, `RESULT: PASS ...`.

Repeat tests (10 runs, PASS/FAIL table, logs in `~/repeat_logs/`, CSV in `~/repeat_results.csv`):

```bash
bash scripts/run_repeat.sh 1.0 10
bash scripts/run_repeat.sh 2.0 10
bash scripts/run_repeat.sh 5.0 5
```

Stop at any time: Ctrl+C in the script terminal. The script switches to LAND by itself. Check the MAVProxy console shows LAND; if it does not, type `mode land` there.

## Safety stop tests (one run each, each should end with ABORT and a landing)

```bash
# sideways drift limit
python3 scripts/vio_takeoff.py --ros-args -p use_sim_time:=true -p target:=1.0 -p dry_run:=false -p max_drift:=0.01
# height limit
python3 scripts/vio_takeoff.py --ros-args -p use_sim_time:=true -p target:=1.0 -p dry_run:=false -p max_over:=-0.2
```

Vision lost: start a normal 1 m run, press Ctrl+C in the `sim_vio_source.py` terminal during the hold.
Expect `ABORT: vision pose is stale`. Restart `sim_vio_source.py` afterwards.

**Status: these three abort tests have not been recorded yet** (see `08-results.md`).

## Hardware

On the real drone: props off first, dry run, then outdoors with GPS at 1 m, then indoors on the ZED only.
Only change `target`, and raise it step by step (1, 2, 3, 5 m). Not tested on hardware yet.
