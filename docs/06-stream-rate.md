# 06. Why we set the stream rate

## The problem

After starting (or restarting) SITL, `/mavros/local_position/pose` came at only **3.4 to 3.6 Hz**.
The takeoff script waits for at least 10 Hz before it arms, so it just waited.

Measured:

| Situation | `/mavros/local_position/pose` rate |
| --- | --- |
| After a SITL restart, before the fix | about 3.4 Hz |
| After `set streamrate 30` in the MAVProxy console | about 26 to 27 Hz |

`/mavros/imu/data` was also about 27 Hz after the fix.

## The fix

In the MAVProxy console (the SITL terminal):

```
set streamrate 30
```

Type it **after every SITL start or restart**.

## Why it works (most likely explanation)

MAVProxy asks the autopilot for telemetry at a low default rate (about 4 Hz). MAVROS connects through
MAVProxy (`--out 127.0.0.1:14550`), so it shares that stream setting. MAVROS can only publish a topic as often
as the autopilot sends the matching message. Raising the rate in MAVProxy raises it for MAVROS too.
This explanation fits what we measured, but we did not trace the MAVLink messages to prove it.

## The MAVROS service call

```bash
ros2 service call /mavros/set_stream_rate mavros_msgs/srv/StreamRate "{stream_id: 0, message_rate: 30, on_off: true}"
```

This is also in the startup steps. It worked on 2026-12-16 after restarting MAVROS. On 2026-12-17, after a SITL
restart, it did not raise the rate, and `set streamrate 30` in MAVProxy did. So: **use the MAVProxy command
for the simulation**, and keep the service call as a second step.

## Why the rate matters

- The takeoff script refuses to arm below 10 Hz of position.
- The EKF, the planner and the follower use the pose. A slow pose makes control and obstacle code unreliable.

## `use_sim_time`

```bash
ros2 param set /mavros/mavros use_sim_time true
```

Makes MAVROS use the simulation clock from `/clock`. Start MAVROS **after** the bridge, so the clock exists.
On hardware, `use_sim_time` stays false.

## Quick check

```bash
timeout 5 ros2 topic hz /mavros/local_position/pose     # should be 25 Hz or more
```

The message `failed to initialize wait set` at the end of `ros2 topic hz` is only the `timeout` stopping it.
