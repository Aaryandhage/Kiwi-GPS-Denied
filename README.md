# Kiwi-Gps-Denied

A drone that flies **without GPS**. A ZED 2i stereo camera gives the position (visual-inertial odometry, VIO),
ArduPilot's EKF3 uses it instead of GPS, and companion code on a Jetson does the rest.
Everything is tested in simulation first (Gazebo + ArduPilot SITL + MAVROS + ROS 2 Humble), then moved to the
real drone (Jetson Orin Nano Super + Cube Orange+ + ZED 2i).

## Status (2026-12-22)

**Phase 1: GPS-free takeoff and hover in simulation** — core tests done, 6 safety tests open. Plan and status: [docs/13](docs/13-phase-1-test-plan.md).

| Step | State |
| --- | --- |
| Simulation starts and connects (Gazebo, SITL, MAVROS, simulated ZED) | Done |
| GPS off, EKF3 on vision position | Done in simulation |
| GPS-free takeoff, hold, land: 1 m (10/10), 2 m (10/10), 5 m (5/5) | Done in simulation |
| Safety stop tests (vision lost, drift limit, height limit) | Not recorded yet |
| Hardware: Cube to Jetson, ZED position into the Cube, first flights | Not started |
| Obstacle map, planner, missions from a ground station | Later (code in `obstacle/`, simulation only, results not recorded yet) |

Results: [docs/08-results.md](docs/08-results.md).

## Quick start (simulation)

1. Check or install the software: [docs/01](docs/01-environment-and-versions.md), [docs/02](docs/02-install-reference.md).
2. Start the simulation, one terminal per step: [docs/03](docs/03-start-the-simulation.md).
3. One-time: turn GPS off and load the EKF settings: [docs/04](docs/04-gps-off-and-ekf-parameters.md).
4. Run the takeoff test: [docs/07](docs/07-takeoff-test.md).

```bash
# with the simulation running, from the repo folder:
python3 scripts/vio_takeoff.py --ros-args -p use_sim_time:=true -p target:=1.0                      # dry run
python3 scripts/vio_takeoff.py --ros-args -p use_sim_time:=true -p target:=1.0 -p dry_run:=false    # real run
bash scripts/run_repeat.sh 1.0 10                                                                    # 10 runs, PASS/FAIL table
```

## Docs

| File | What is in it |
| --- | --- |
| [01-environment-and-versions](docs/01-environment-and-versions.md) | Every version used, `.bashrc` lines, commands to check yours |
| [02-install-reference](docs/02-install-reference.md) | Install steps (reference, not re-run) |
| [03-start-the-simulation](docs/03-start-the-simulation.md) | Each terminal: command, what it does, how to check it |
| [04-gps-off-and-ekf-parameters](docs/04-gps-off-and-ekf-parameters.md) | How GPS is turned off, parameters before and after, how to undo |
| [05-vision-source-and-noise](docs/05-vision-source-and-noise.md) | The simulated VIO source, why noise, commands with and without noise |
| [06-stream-rate](docs/06-stream-rate.md) | Why `set streamrate 30` is needed |
| [07-takeoff-test](docs/07-takeoff-test.md) | The takeoff script, parameters, PASS rule, commands |
| [08-results](docs/08-results.md) | All test runs |
| [09-troubleshooting](docs/09-troubleshooting.md) | The problems we hit and the fixes |
| [10-hardware-next](docs/10-hardware-next.md) | What changes on the real drone (plan) |
| [11-sim-model-and-world](docs/11-sim-model-and-world.md) | The Gazebo model, world and ROS package, and how to install them |
| [12-obstacle-avoidance](docs/12-obstacle-avoidance.md) | Obstacle map, planner and follower (simulation) |
| [13-phase-1-test-plan](docs/13-phase-1-test-plan.md) | Phase 1 goal, the test plan and its status |
| [14-failsafe](docs/14-failsafe.md) | What happens on Ctrl+C, lost SSH, errors; flight controller failsafes to check |

## Files

| Path | What it is |
| --- | --- |
| `scripts/vio_takeoff.py` | GPS-free takeoff, hold, land (same script for simulation and hardware). PASS/FAIL result. |
| `scripts/run_repeat.sh` | Runs the takeoff script N times and prints a PASS/FAIL table. Keep it next to `vio_takeoff.py`. |
| `scripts/sim_vio_source.py` | Simulation only. Stands in for the ZED VIO. Optional noise. |
| `scripts/zed_camera_info_fix.py` | Fixes the Gazebo left camera info for the point cloud (optional terminal). |
| `scripts/dev_odometry.py` | Copies the simulator pose to `/odometry/filtered` for the planner (optional terminal). Not GPS-denied localisation. |
| `sim/` | Gazebo drone model, world, extra models, ROS description package. |
| `obstacle/` | Obstacle detector, voxel map, memory, planner, follower (simulation). |
| `nav/` | Goal navigation: `nav_mission.py` (mission node), `mppi_core.py` (MPPI), `depth_mapper.py` (live 2D map), `world_obstacles.py` (scoring only), `viz_markers.py` (RViz), `plot_runs.py` (graphs). Results in `docs/16`. |
| `params/vio_gps_denied.parm` | EKF3 external-navigation settings. |

## Not in this repo yet (TODO)

- `zed_description` ROS package (location not found yet).
- The RViz config (`local_planner.rviz`).
- The ZED vision bridge and the Jetson setup notes.

## Known limits

- In simulation the "VIO" is Gazebo's true pose plus white noise. It does not show real VIO drift, jumps or dropouts.
- Nothing has been flown on hardware.
- Tested on one laptop: Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, ArduCopter V4.8.0-dev.
