# 01. Environment and versions

Everything below is what the simulation was tested on. Last checked: 2026-12-21.
To check your own machine, run the commands in the last section and compare.

## Machine

| Item | Value |
| --- | --- |
| Laptop | ASUS TUF Gaming A14 (FA401UU) |
| CPU | AMD Ryzen 7 8845HS |
| GPU | NVIDIA GeForce RTX 4050 Laptop GPU, driver 595.112.07 |
| OS | Ubuntu 22.04.5 LTS (jammy) |
| Kernel | 6.8.0-149-generic |
| Python | 3.10.12 |
| ROS 2 | Humble |

## Simulation software

| Item | Version | Notes |
| --- | --- | --- |
| Gazebo | Ignition Fortress, `ign gazebo` 6.17.1 (`libignition-gazebo6` 6.17.1) | This is the one the simulation uses. |
| ArduPilot | `ArduPilot-4.6.0-beta1-6903-g7f5070b504`, commit `7f5070b504` (2026-05-21), branch `master` | `ArduCopter V4.8.0-dev` (from `ArduCopter/version.h`). |
| MAVProxy | 1.8.74 | |
| pymavlink | 2.4.49 | |
| ardupilot_gazebo (plugin) | branch `fortress`, commit `5f1a885` (2022-02-25), from `https://github.com/ArduPilot/ardupilot_gazebo` | Built in `~/gz_ws/src/ardupilot_gazebo/build`. |

## ROS 2 packages (apt)

| Package | Version |
| --- | --- |
| ros-humble-mavros | 2.14.0 |
| ros-humble-mavros-extras | 2.14.0 |
| ros-humble-mavros-msgs | 2.14.0 |
| ros-humble-ros-gz-bridge | 0.244.24 |
| ros-humble-ros-gz-sim | 0.244.24 |
| ros-humble-ros-gz-image | 0.244.24 |
| ros-humble-ros-gz-interfaces | 0.244.24 |
| ros-humble-rtabmap (and rtabmap-util, rtabmap-odom, rtabmap-ros, ...) | 0.22.1 |
| ros-humble-robot-localization | 3.5.4 |
| ros-humble-tf2-ros | 0.25.20 |
| ros-humble-image-transport | 3.1.13 |
| ros-humble-image-transport-plugins | 2.5.5 |

The GPS-free takeoff test itself only needs MAVROS, the ros-gz bridge, and the scripts in this repo.
RTAB-Map is only used for `point_cloud_xyzrgb` (the optional camera and map terminals).

## Python packages

| Package | Version |
| --- | --- |
| numpy | 1.21.5 |
| scipy | 1.8.0 |
| PyYAML | 5.4.1 |
| MAVProxy | 1.8.74 |
| pymavlink | 2.4.49 |

## Two Gazebo versions are installed on the author's laptop

| Gazebo | Command | Packages |
| --- | --- | --- |
| Fortress (used here) | `ign gazebo` | `ignition-fortress` 1.0.3, `libignition-gazebo6` 6.17.1 |


## `~/.bashrc` lines that matter

```bash
source /opt/ros/humble/setup.bash
source ~/gz_ws/install/setup.bash
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=$HOME/gz_ws/src/ardupilot_gazebo/build:$IGN_GAZEBO_SYSTEM_PLUGIN_PATH
export IGN_GAZEBO_RESOURCE_PATH=$HOME/gz_ws/src/ardupilot_gazebo/models:$HOME/gz_ws/src/ardupilot_gazebo/worlds:$IGN_GAZEBO_RESOURCE_PATH
alias start_gazebo_drone='LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb ign gazebo -v4 -r ~/gz_ws/src/ardupilot_gazebo/worlds/iris_arducopter_obstacles.world'
```

Only the `IGN_GAZEBO_*` variables above are needed. Do not set any `GZ_SIM_*` or `GZ_VERSION` variables.

## Commands to check your own versions

```bash
lsb_release -a; uname -r; python3 --version; echo $ROS_DISTRO
lscpu | grep "Model name"
nvidia-smi --query-gpu=name,driver_version --format=csv

dpkg -l | grep -E "ros-humble-(mavros|ros-gz|ros-ign|rtabmap|robot-localization|tf2-ros|image-transport)" | awk '{print $2" "$3}'

ign gazebo --versions
dpkg -l | grep -E "ignition-fortress|libignition-gazebo|gz-sim" | awk '{print $2" "$3}'

cd ~/ardupilot && git describe --tags --always && git log -1 --format="%h %ad %s" && git branch --show-current
grep -E "THISFIRMWARE|FIRMWARE_VERSION" ~/ardupilot/ArduCopter/version.h
pip3 show mavproxy pymavlink | grep -E "Name|Version"

cd ~/gz_ws/src/ardupilot_gazebo && git remote -v && git branch --show-current && git log -1 --format="%h %ad %s"
```
