# 09. Problems we hit and how we fixed them

## 1. SITL stuck on "Waiting for heartbeat"

Symptom: MAVProxy shows `Waiting for heartbeat from tcp:127.0.0.1:5760` forever, "1 link down", and
`mode guided` does nothing.

Cause: ArduCopter in JSON mode does not start until Gazebo's ArduPilot plugin talks to it, and the plugin
never loaded. Checks that showed it:

```bash
ss -lun | grep 9002        # printed nothing: the plugin was not listening
```

Gazebo's startup log (`ign gazebo -v4 ... 2>&1 | tee ~/gz2.log`, then `grep -n -i "does not export\|\[Err\]" ~/gz2.log`) said:

```
Library [/home/aaryan/ardupilot_gazebo/build/libArduPilotPlugin.so] does not export any plugins.
The symbol [IgnitionPluginHook] is missing ...
[Err] Failed to load system plugin [libArduPilotPlugin.so]
```

Fortress (`ign`) also reads `GZ_SIM_SYSTEM_PLUGIN_PATH`. That variable, set in `~/.bashrc`, pointed to an old
**Harmonic** build in `~/ardupilot_gazebo`, so the wrong library was found first. The correct one is in
`~/gz_ws/src/ardupilot_gazebo/build` (it contains `IgnitionPluginHook`).

Fix:

```bash
sed -i '140,141s/^/# /' ~/.bashrc      # comment out the GZ_SIM_* lines (check the line numbers in your file)
unset GZ_SIM_SYSTEM_PLUGIN_PATH GZ_SIM_RESOURCE_PATH GZ_VERSION
mv ~/ardupilot_gazebo ~/ardupilot_gazebo_OLD      # optional
```

Open new terminals, start Gazebo again, and `ss -lun | grep 9002` must print a line. Then start SITL.

Check the good library:

```bash
nm -D ~/gz_ws/src/ardupilot_gazebo/build/libArduPilotPlugin.so | grep IgnitionPluginHook
```

## 2. `reboot` in the MAVProxy console stops SITL

Symptom: `EOF on TCP socket`, `Connection refused`.
Cause: `reboot` ends the `arducopter` process and `sim_vehicle.py` does not restart it.
Fix: close the SITL terminal and run the start command again. Parameters are kept.

## 3. `Failed to open file '/home/.../vio_gps_denied.parm'`

The file was not in that folder. Copy it first, and use the full path:

```bash
cp params/vio_gps_denied.parm ~/vio_gps_denied.parm
```

## 4. `param` or `version` "not found" in a normal terminal

`param show ...`, `param set ...`, `param load ...`, `version`, `set streamrate` are **MAVProxy** commands.
Type them in the SITL terminal, not in bash.

## 5. Pose at 3.5 Hz, takeoff script waits

Type `set streamrate 30` in the MAVProxy console. Details in `06-stream-rate.md`.

## 6. MAVROS slow or odd after it started before the clock

Start order: Gazebo, SITL, bridge (clock), MAVROS, then the MAVROS settings. If MAVROS is slow, stop it,
start it again, then run the two commands in Step 5 of `03-start-the-simulation.md`.

## 7. `/odometry/filtered` slow or missing

`dev_odometry.py` only repeats what MAVROS gives it. If `/mavros/local_position/odom` is slow, fix problem 5 first.
`tf2_echo odom_icp base_link` says the frame does not exist until `dev_odometry.py` has received one message.

## 8. `run_repeat.sh` says 0 of 10 passed

Old version: it ran `~/vio_takeoff.py`, which did not exist, and hid the error. Now it uses the
`vio_takeoff.py` in its own folder and prints the last lines of the log on failure. Keep both files together.

## 9. Two flights at once / extra line in the results CSV

Another copy of `vio_takeoff.py` or `run_repeat.sh` was still running. Before a batch:

```bash
pgrep -af "vio_takeoff|run_repeat"      # should print nothing
pkill -f vio_takeoff; pkill -f run_repeat
```

## 10. `ros2 topic hz` ends with `failed to initialize wait set`

Only the `timeout` command stopping it. Ignore.

## 11. Port 14550 already in use / MAVROS will not connect

An old MAVROS is still running: `pkill -f mavros`, then start it again.

## 12. One 2 m run overshot to 2.48 m

Seen once in 20 runs at 2 m, not repeated, cause unknown. The normal overshoot is about 0.05 to 0.15 m.
See `08-results.md`. Watch `z max` in future batches.

## 13. Two scripts on the author's laptop were the older, longer versions

`dev_odometry.py` (in `~/Downloads`) and `zed_camera_info_fix.py` (in `~`) had file dates of 4 Nov and 14 Oct
and were larger than the cleaned versions in this repo, so they appear to be the originals. Both versions work.
The cleaned versions are in `scripts/` (same file names, same run commands).
