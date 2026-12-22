# 14. Fail-safes: what happens when something goes wrong

Rule: **if the script ends for any reason while the drone is flying, the drone lands.**

## Layer 1: the script (`vio_takeoff.py`)

| What happens | What the script does |
| --- | --- |
| Pose too old, too high, too much drift, MAVROS lost the flight controller | `ABORT`, switch to LAND |
| **Ctrl+C** | Switch to LAND, then exit with code 1 |
| **Terminal closed or SSH dropped** (SIGHUP) | Switch to LAND |
| `kill` / SIGTERM | Switch to LAND |
| Any error (exception) inside the script | Print the error, switch to LAND, exit code 2 |
| Pilot changes the mode with the RC | Script does nothing more (the pilot has control) |
| Dry run | Never sends anything |

The LAND request is **retried up to 8 times** until `/mavros/state` really shows mode LAND. If it cannot be
confirmed it prints `COULD NOT CONFIRM LAND. TAKE OVER WITH THE RC NOW.`

Why Ctrl+C needed a change: before, Ctrl+C just stopped the script. The drone then stayed in GUIDED and kept
hovering with nobody commanding it. Also, ROS 2 shuts itself down on Ctrl+C by default, so a LAND request could not
be sent afterwards. The script now keeps Python's own Ctrl+C handling (`SignalHandlerOptions.NO`).

"Internet goes": in simulation this does not matter. On hardware, the Jetson to Cube link is a serial cable, not
the internet. If your **laptop's SSH session** drops, the script gets SIGHUP and lands the drone. If you want the
script to keep flying when SSH drops, run it inside `tmux` (not recommended for first flights).

## Layer 2: what the script cannot do

If MAVROS crashes, the Jetson loses power or freezes, or the Jetson to Cube cable comes loose, no script can send
LAND. Only the flight controller's own failsafes and the pilot can help. Before the first hardware flight, check these in
Mission Planner / MAVProxy and write down the values (do not change them blindly):

| Parameter | What it does |
| --- | --- |
| `FS_EKF_ACTION`, `FS_EKF_THRESH` | What the Cube does when the EKF position estimate is bad (for example vision lost) |
| `FS_GCS_ENABLE`, `FS_GCS_TIMEOUT` | What the Cube does when the ground-station / companion heartbeat stops |
| `FS_THR_ENABLE` | What the Cube does when the RC signal is lost |
| `BATT_FS_LOW_ACT`, `BATT_FS_CRT_ACT` | Low and critical battery action |

To test in simulation later: stop `mavros` during a hold and see what the Cube does. This is not tested yet.

## Layer 3: the pilot

RC in hand for every flight, a mode switch set to LAND or STABILIZE, and a kill switch that works. Props off for all bench tests.

## Tests for this layer

| # | Test | Expected | Status |
| --- | --- | --- | --- |
| 11 | Ctrl+C in the script terminal during the hold | `switching to LAND`, `mode is LAND`, drone lands and disarms | **Open** |
| 12 | Close the script terminal window during the hold | Same | **Open** |
| 13 | `kill <pid>` of the script during the hold | Same | **Open** |
| 14 | Pilot changes mode in MAVProxy (`mode loiter`) during the hold | Script stops, does not force LAND | **Open** |

Commands: start a normal run
`python3 scripts/vio_takeoff.py --ros-args -p use_sim_time:=true -p target:=1.0 -p dry_run:=false`
and do the action once the output says `HOLD`. Watch the MAVProxy console for `LAND`.

The logic (LAND sent only when armed in GUIDED, retries, no action on dry run or after a pilot mode change) was unit
tested with stand-ins for ROS. The real run in simulation still has to be done and recorded.
