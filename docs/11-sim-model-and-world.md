# 11. Simulation model and world

Everything Gazebo needs that is **not** part of the upstream `ardupilot_gazebo` repo lives in `sim/`.

## What is in `sim/`

| Path | What it is |
| --- | --- |
| `sim/worlds/iris_arducopter_obstacles.world` | The world: runway, the drone, a feature floor, landmarks, obstacles. |
| `sim/models/iris_with_zed2i/` | The drone: Iris with a simulated ZED 2i (left, right, depth) and a down-facing range sensor. |
| `sim/models/feature_floor/` | A textured floor so the camera has features to track. |
| `sim/models/icp_landmarks/` | Landmarks for the camera / ICP. |
| `sim/ros_packages/iris_with_zed2i_description/` | ROS 2 package: robot description (URDF) and the `display.launch.py` that publishes the camera TF. |

Not copied (they come with upstream `ardupilot_gazebo`): `model://runway`, `model://iris_with_standoffs`.

## Install into your Gazebo setup

The plugin repo is `ArduPilot/ardupilot_gazebo`, branch `fortress`, commit `5f1a885` (see doc 01).

```bash
cd ~/kiwi-gps-denied
cp -r sim/models/*  ~/gz_ws/src/ardupilot_gazebo/models/
cp    sim/worlds/*  ~/gz_ws/src/ardupilot_gazebo/worlds/
cp -r sim/ros_packages/iris_with_zed2i_description ~/gz_ws/src/
cd ~/gz_ws && colcon build --packages-select iris_with_zed2i_description
```

Check:
```bash
ls ~/gz_ws/src/ardupilot_gazebo/worlds/iris_arducopter_obstacles.world
ros2 pkg prefix iris_with_zed2i_description
```

Then start the simulation as in [doc 03](03-start-the-simulation.md).

## Topics the model publishes (through the bridge, doc 03)

| Gazebo topic | Meaning |
| --- | --- |
| `zed/left/image_raw`, `zed/right/image_raw` | Stereo images |
| `/zed/depth/image_raw` | Depth image (used by the obstacle detector) |
| `/downward_range/scan` | Down-facing range sensor |
| `/world/iris_arducopter_obstacles/pose/info` style pose topic | True pose, used by `sim_vio_source.py` as fake VIO |

## Notes

- Old hand-made backups of `model.sdf` (13 files) were removed from the repo. Git history keeps them if you ever need one.
- The model's ArduPilot plugin (`libArduPilotPlugin.so`) must be the **Fortress** build (doc 02). If Gazebo loads another one, see doc 09.
