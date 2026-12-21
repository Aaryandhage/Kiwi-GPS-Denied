# 05. The simulated VIO source and why we add noise

## What `sim_vio_source.py` does

With GPS off, ArduPilot needs a position from somewhere. On the real drone this comes from the ZED camera
(visual-inertial odometry, VIO) through MAVROS on `/mavros/vision_pose/pose`.

In simulation there is no real VIO, so `scripts/sim_vio_source.py` stands in for it:

1. It reads the drone's true pose from Gazebo (`/world/iris_arducopter_runway/pose/info`, the entity named `iris_with_zed2i`).
2. It shifts the first pose to (0, 0, 0).
3. It optionally adds Gaussian noise.
4. It publishes the result to `/mavros/vision_pose/pose`, the same topic the real ZED bridge uses.

So the takeoff script and the flight controller see the same kind of input in simulation and on hardware.
Only the source changes.

## Why add noise

Gazebo's pose is perfect. A test with a perfect position would pass easily and prove little.
The real ZED position is never perfect, so we add noise to make the test a bit harder.

Noise used: **0.02 m (2 cm)**, Gaussian, 1 sigma, added independently to x, y and z, on every published sample.

What this noise does **not** cover (so the simulation result is not proof for hardware):

- slow drift (the real VIO drifts, the spec expects about 0.5 to 2 % of distance),
- sudden jumps or resets,
- dropouts or lost tracking,
- delay,
- yaw noise.

## Commands

Without noise (default, noise is 0):

```bash
source /opt/ros/humble/setup.bash
python3 scripts/sim_vio_source.py --ros-args -p use_sim_time:=true
```

With 2 cm noise:

```bash
python3 scripts/sim_vio_source.py --ros-args -p use_sim_time:=true -p noise_xyz:=0.02
```

All parameters:

| Parameter | Default | Meaning |
| --- | --- | --- |
| `model` | `iris_with_zed2i` | Name of the Gazebo model to follow. |
| `noise_xyz` | 0.0 | Noise in metres (1 sigma) on x, y, z. |
| `rate` | 30.0 | Maximum output rate in Hz. |

Measured output rate: about 19 to 20 Hz on `/mavros/vision_pose/pose` (it is limited by how often Gazebo
publishes the pose). The takeoff script needs at least 10 Hz.

## Needed in the bridge

`sim_vio_source.py` only works if the bridge (Step 3 in `03-start-the-simulation.md`) includes this line:

```
'/world/iris_arducopter_runway/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'
```

## Hardware

On the Jetson this file is **not used**. The ZED VIO position goes to `/mavros/vision_pose/pose` through the
vision bridge instead. Everything else stays the same. Run all nodes with `use_sim_time` false there.
