# 12. Obstacle map and planner (simulation)

Scripts in `obstacle/`. They run in simulation only so far. **Nothing here is connected to flight commands by default.** The planner only publishes a goal; `goal_follower.py` is a manual test bridge.

## Data flow

```
/zed/depth/image_raw ──► local_obstacle_detector_v2 ──► /local_planner/decision  (CLEAR / CAUTION / HOLD)
/zed/cloud ───────────► local_raytrace_grid_v2 ──► /local_planner/raytrace/{free,occupied,unknown,inflated}_voxels
                                                     │
                                  local_map_memory ◄─┘ occupied_voxels
                                        │ /local_planner/memory/occupied_voxels
                                        ▼
odometry ───────────────────────► gps_denied_v2 (planner) ──► /metkaeroz/local_goal
                                        │                      /gps_denied/state, /gps_denied/markers
                                        ▼
decision + goal + pose ────────► goal_follower ──► /mavros/setpoint_velocity/cmd_vel
decision + MPC command ────────► local_safety_controller_v2 ──► /local_planner/safe_cmd_vel (not wired to MAVROS)
```

## The scripts

| Script | Job |
| --- | --- |
| `local_obstacle_detector_v2.py` | Looks at the depth image. Closer than `stop_distance`: `HOLD`. Closer than `caution_distance`: `CAUTION`. Else `CLEAR`. |
| `local_raytrace_grid_v2.py` | Turns the point cloud into a 3D voxel grid by ray tracing: free, occupied, unknown, inflated. Vectorised (fast). `min_period` limits the rate. |
| `local_map_memory.py` | Remembers occupied voxels for `ttl` seconds so the planner does not forget what is outside the camera view. Static world only. |
| `gps_denied_v2.py` | The planner. States: `FORWARD`, `SHIFT_SIDE`, `PASS_OBSTACLE`, `RETURN_TRACK`, `HOLD`. Picks a detour side, passes, returns to the track, can retreat if blocked. Publishes the goal and RViz markers. |
| `goal_follower.py` | Test bridge. Flies to the goal with MAVROS velocity setpoints (GUIDED). Speed capped at 0.4 m/s. Stops on `HOLD`, stale data, timeout or Ctrl+C. |
| `local_safety_controller_v2.py` | Gate: forwards a velocity command only when the decision allows it. Keep it disconnected from MAVROS until tested. |
| `local_path_feasibility.py` | Checks if the path ahead is free in the voxel grid. Publishes `/local_planner/path_feasibility`. |
| `corridor_debug.py` | Read-only. Prints how many obstacle points are in each corridor so you can see why the planner chose a side. |

## Run order (after the simulation of doc 03 is up, with the GPS-free VIO source running)

Each in its own terminal, from `~/kiwi-gps-denied`:

```bash
source /opt/ros/humble/setup.bash
python3 obstacle/local_obstacle_detector_v2.py --ros-args -p use_sim_time:=true
python3 obstacle/local_raytrace_grid_v2.py     --ros-args -p use_sim_time:=true -p min_period:=0.2 -p ray_stride:=1
python3 obstacle/local_map_memory.py           --ros-args -p use_sim_time:=true
python3 obstacle/gps_denied_v2.py --ros-args -p use_sim_time:=true -p min_obstacle_points:=3 -p cloud_stride:=1 \
  -r /rtabmap/local_grid_obstacle:=/local_planner/memory/occupied_voxels
```

The planner's default odometry topic is `/odometry/filtered`. In simulation, `scripts/dev_odometry.py` provides it (doc 03, optional terminals).

Move the drone (hover first, GUIDED mode, props-free sim only):
```bash
python3 obstacle/goal_follower.py --ros-args -p use_sim_time:=true -p speed:=0.3 -p max_time:=40.0
```

## Important limits

- `dev_odometry.py` copies the simulator's true pose. So the planner has **not** been tested on real VIO drift.
- The map assumes a static world.
- `goal_follower.py` is for testing only. A real mission needs a proper controller and a tested safety layer.
- Detector, planner and follower parameter lists are long. Read the `declare_parameter` lines at the top of each script, or run `ros2 param list` on the node.

## To confirm (author)

- Exact commands you used for the last working obstacle run (which terminals, which obstacle in the world).
- Results of the obstacle tests (distances, pass/fail). None are recorded in this repo yet.
