# 02. Install steps (reference)

> **Read this first.** The author's laptop was set up earlier, step by step, and these exact commands were
> **not re-run** while writing this repo. They follow the upstream install guides for the versions in
> `01-environment-and-versions.md`. If one of them fails, compare with the upstream README of that project
> and open an issue here with what you found.

## 1. Ubuntu and ROS 2

- Ubuntu 22.04 (jammy).
- ROS 2 Humble desktop: <https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html>

## 2. ROS packages

```bash
sudo apt update
sudo apt install ros-humble-mavros ros-humble-mavros-extras ros-humble-mavros-msgs \
                 ros-humble-ros-gz ros-humble-rtabmap-ros ros-humble-robot-localization \
                 ros-humble-image-transport-plugins
sudo /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh
```

MAVROS needs the GeographicLib datasets once. Without them it will not start.

## 3. Gazebo Fortress

Install Ignition Fortress from the OSRF apt repository
(<https://gazebosim.org/docs/fortress/install_ubuntu/>). The command is `ign gazebo`.

## 4. ArduPilot SITL

```bash
cd ~
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot
git checkout 7f5070b504           # the commit used for the tests (optional, master also works)
git submodule update --init --recursive
Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile
```

MAVProxy comes with the prerequisites script (`pip3 install MAVProxy` if it is missing).

## 5. ArduPilot Gazebo plugin (Fortress branch)

```bash
mkdir -p ~/gz_ws/src && cd ~/gz_ws/src
git clone -b fortress https://github.com/ArduPilot/ardupilot_gazebo.git
cd ardupilot_gazebo
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo
make -j4
```

Then add the two `IGN_GAZEBO_*` lines from `01-environment-and-versions.md` to `~/.bashrc`.

Check that the plugin exports what Fortress needs:

```bash
nm -D ~/gz_ws/src/ardupilot_gazebo/build/libArduPilotPlugin.so | grep IgnitionPluginHook
```

You must see a line with `IgnitionPluginHook`. If not, you built the wrong branch (use `fortress`, not the Harmonic one).

## 6. Model and world

The simulation uses:

- the world `worlds/iris_arducopter_obstacles.world`, and
- the model `iris_with_zed2i` (Iris with a simulated ZED 2i stereo camera and a down-facing range sensor).

Both live in `~/gz_ws/src/ardupilot_gazebo/{models,worlds}`. **They are not in this repo yet** (TODO: add them
under `sim/`). The model must contain the `libArduPilotPlugin.so` block with `fdm_addr 127.0.0.1` and
`fdm_port_in 9002`.

## 7. This repo

```bash
cd ~
git clone https://github.com/Aaryandhage/kiwi-gps-denied.git
cp kiwi-gps-denied/params/vio_gps_denied.parm ~/
```

The scripts can run from the repo folder. `run_repeat.sh` must stay in the same folder as `vio_takeoff.py`.
