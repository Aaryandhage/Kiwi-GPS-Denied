# 10. What changes on the real drone (plan, not tested)

> Everything here is a plan, apart from the ZED numbers on the Jetson. No flight has been done on hardware yet.

## What stays the same

- `vio_takeoff.py` and `run_repeat.sh`, with only `target` changed.
- The EKF3 and VISO parameters in `params/vio_gps_denied.parm`.
- MAVROS topics: `/mavros/vision_pose/pose` (input) and `/mavros/local_position/pose` (output).

## What changes

| Part | Simulation | Real drone |
| --- | --- | --- |
| Position source | `sim_vio_source.py` (Gazebo pose) | ZED 2i VIO through a vision bridge (ZED odometry to `/mavros/vision_pose/pose`) |
| Time | `use_sim_time true` | `use_sim_time false` on every node |
| Autopilot | ArduCopter SITL | Cube Orange+ |
| MAVROS link | `udp://:14550@` | `/dev/ttyACM0:115200` (USB, first test) or `/dev/ttyTHS1:921600` (TELEM2 to the Jetson UART) |
| Height | barometer | barometer for now, down-facing lidar later |
| Stream rate | `set streamrate 30` in MAVProxy | set through MAVROS or the Cube serial-port parameters |
| Computer | laptop | Jetson Orin Nano Super (JetPack 6.2.2, Ubuntu 22.04) |

## Facts measured on the Jetson (2026-11-26 to 2026-12-09)

- ZED SDK 5.6, ROS 2 wrapper, MAVROS 2.17.0 on the Jetson.
- ZED odometry about 30 Hz, depth about 29 Hz, point cloud about 8 to 10 Hz.
- Rest test of 85 s: 0.018 m net drift, 6 mm height range, no jumps.
- Power mode 25 W (MAXN Super), about 50 C, about 6 W under the ZED load.

## Wiring notes (from the plan)

- Cube TELEM2 to the Jetson UART header: Cube TX to pin 10 (RXD), Cube RX to pin 8 (TXD), GND to pin 6. Do not connect the Cube 5 V.
- Cube parameters: `SERIAL2_PROTOCOL 2` (MAVLink2), `SERIAL2_BAUD 921`.
- Add the user to the `dialout` group for the USB/serial port.

## Order of the first flights

1. Props off: ZED position into the Cube, move the drone by hand, check the Cube position follows.
2. Dry run of `vio_takeoff.py`.
3. Outdoors with GPS, 1 m, RC in hand.
4. Indoors on the ZED only: 1 m, then 2 m, then higher.

## Not in this repo yet

The ZED vision bridge (`zed_vision_bridge.py`) and the older `hover_test.py` live on the Jetson and still need to be added.
