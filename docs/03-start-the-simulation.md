# 03. Start the simulation, terminal by terminal

Open **one terminal per step** and leave it running. Start them in this order.
Every ROS terminal needs `source /opt/ros/humble/setup.bash` first.

**Required for the takeoff test:** Step 0 to Step 6.
**Optional (camera, point cloud, odometry):** Steps 7 to 11.

## Step 0: clean start (any terminal)

Kills leftovers that block ports.

```bash
pkill -f vio_takeoff; pkill -f run_repeat; pkill -f arducopter; pkill -f mavproxy; pkill -f mavros; pkill -f ign
```

## Step 1: Gazebo

The world with obstacles and the Iris drone with the simulated ZED 2i.

```bash
ign gazebo -v4 -r ~/gz_ws/src/ardupilot_gazebo/worlds/iris_arducopter_obstacles.world
```

Wait until the drone appears. Check that the ArduPilot plugin is loaded:

```bash
ss -lun | grep 9002
```

It must print a line. If it prints nothing, the plugin did not load: see `09-troubleshooting.md`, problem 1.

## Step 2: ArduPilot SITL

The simulated flight controller. It talks to Gazebo through the plugin (JSON interface, UDP port 9002).

```bash
cd ~/ardupilot/ArduCopter
../Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --map
```

Wait for `Received ... parameters`. Then, **in the MAVProxy console of this terminal**, type:

```
set streamrate 30
```

Without this the pose stays at about 3.5 Hz (see `06-stream-rate.md`).
The GPS-off and EKF settings are saved from the one-time setup in `04-gps-off-and-ekf-parameters.md`,
so you do not load them again.

## Step 3: ROS-Gazebo bridge

Copies the clock, camera, depth and the drone's true pose from Gazebo into ROS 2.

```bash
source /opt/ros/humble/setup.bash
ros2 run ros_gz_bridge parameter_bridge \
'/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
'/zed/left/image_raw@sensor_msgs/msg/Image[gz.msgs.Image' \
'/zed/left/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo' \
'/zed/depth/image_raw@sensor_msgs/msg/Image[gz.msgs.Image' \
'/world/iris_arducopter_runway/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'
```

Check: `ros2 topic echo /clock --once` prints numbers.

The last line is needed by `sim_vio_source.py`. The world is called `iris_arducopter_runway` inside the file
`iris_arducopter_obstacles.world`.

## Step 4: MAVROS

Connects ROS 2 to the flight controller. Start it **after** the bridge (the clock must exist first).

```bash
source /opt/ros/humble/setup.bash
ros2 launch mavros apm.launch fcu_url:=udp://:14550@
```

## Step 5: MAVROS settings (run once, after MAVROS shows connected)

```bash
source /opt/ros/humble/setup.bash
ros2 param set /mavros/mavros use_sim_time true
ros2 service call /mavros/set_stream_rate mavros_msgs/srv/StreamRate "{stream_id: 0, message_rate: 30, on_off: true}"
```

Check:

```bash
ros2 topic echo /mavros/state --once        # connected: true
```

## Step 6: simulated VIO source

Stands in for the ZED. It sends Gazebo's pose to `/mavros/vision_pose/pose`. With GPS off, this is what the
flight controller uses for position. See `05-vision-source-and-noise.md` for noise.

```bash
source /opt/ros/humble/setup.bash
python3 scripts/sim_vio_source.py --ros-args -p use_sim_time:=true -p noise_xyz:=0.02
```

Wait about a minute for the EKF to settle, then check:

```bash
timeout 5 ros2 topic hz /mavros/vision_pose/pose      # about 20 Hz
timeout 5 ros2 topic hz /mavros/local_position/pose   # about 25-30 Hz
```

## Optional terminals (camera, map side)

Not needed for takeoff. They build the point cloud and the odometry topic for the obstacle code.

Step 7, camera info fix (fixes the Gazebo camera info for the point cloud):

```bash
source /opt/ros/humble/setup.bash
python3 scripts/zed_camera_info_fix.py
```

Step 8, robot model and TF:

```bash
source /opt/ros/humble/setup.bash
source ~/mpc_ws/install/setup.bash
ros2 launch iris_with_zed2i_description display.launch.py
```

Step 9, left camera TF alias:

```bash
source /opt/ros/humble/setup.bash
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 zed_left_camera_frame_optical iris_with_zed2i/zed_left_camera_frame/zed_left_camera --ros-args -r __node:=zed_left_raw_tf_alias
```

Step 10, point cloud (builds `/zed/cloud` from the depth image):

```bash
source /opt/ros/humble/setup.bash
ros2 run rtabmap_util point_cloud_xyzrgb --ros-args -p use_sim_time:=true -p approx_sync:=true -p qos:=2 -p qos_camera_info:=2 -p decimation:=2 -p voxel_size:=0.10 -p filter_nans:=true -p min_depth:=0.0 -p max_depth:=25.0 -r rgb/image:=/zed/left/image_raw -r depth/image:=/zed/depth/image_raw -r rgb/camera_info:=/zed/left/camera_info_fixed -r cloud:=/zed/cloud
```

Step 11, odometry (copies the simulator pose to `/odometry/filtered` for the planner):

```bash
source /opt/ros/humble/setup.bash
python3 scripts/dev_odometry.py --ros-args -p use_sim_time:=true
```

Measured rates with everything running (2026-12-16): camera about 42 Hz, depth about 33 Hz,
`/zed/cloud` about 32 Hz, `/odometry/filtered` about 27 Hz.

## Startup order matters

Gazebo, then SITL, then the bridge (clock), then MAVROS, then the MAVROS settings, then the VIO source.
MAVROS started before the clock existed ran slowly in the author's tests.
