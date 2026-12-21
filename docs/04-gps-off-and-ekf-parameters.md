# 04. Turn GPS off and use vision in the EKF

## What we want

In simulation the flight controller normally gets GPS. To fly "GPS-denied", we:

1. switch off the simulated GPS, and
2. tell ArduPilot's EKF3 to take position, horizontal velocity, vertical velocity and heading from an
   external vision source (the ZED VIO on hardware, `sim_vio_source.py` in simulation).

Height still comes from the barometer (`EK3_SRC1_POSZ 1`) until the down-facing lidar is added.

## Parameters: before and after

Changed by `params/vio_gps_denied.parm` (MAVProxy printed `changed 5` of the 9 lines in the file;
the other lines were already at those values):

| Parameter | Before | After | Meaning |
| --- | --- | --- | --- |
| `VISO_TYPE` | 0 | **1** | Turns on the vision input (MAVLink). |
| `EK3_SRC1_POSXY` | 3 (GPS) | **6** | Horizontal position from ExternalNav. |
| `EK3_SRC1_VELXY` | 3 (GPS) | **6** | Horizontal velocity from ExternalNav. |
| `EK3_SRC1_VELZ` | 3 (GPS) | **6** | Vertical velocity from ExternalNav. |
| `EK3_SRC1_YAW` | 1 (compass) | **6** | Heading from ExternalNav. |

Already at the right value, set in the file anyway so it is explicit:

| Parameter | Value | Meaning |
| --- | --- | --- |
| `AHRS_EKF_TYPE` | 3 | Use EKF3. |
| `EK2_ENABLE` | 0 | EKF2 off. |
| `EK3_ENABLE` | 1 | EKF3 on. |
| `EK3_SRC1_POSZ` | 1 | Height from the barometer. |

Simulator parameter, set by hand (not in the file):

| Parameter | Before | After |
| --- | --- | --- |
| `SIM_GPS1_ENABLE` | 1 (default; the old value was not printed) | **0** (GPS 2 to 4 were also 0) |

Other values seen after the change (defaults, not changed by us):
`VISO_DELAY_MS 10`, `VISO_POS_M_NSE 0.2`, `VISO_VEL_M_NSE 0.1`, `VISO_YAW_M_NSE 0.2`,
`VISO_ORIENT 0 (Forward)`, `VISO_SCALE 1.0`, `VISO_QUAL_MIN 0`.

The file originally also had `WPNAV_SPEED_UP 100` (a gentler climb). This ArduCopter version
(V4.8.0-dev) printed `Unknown parameter WPNAV_SPEED_UP`, so it was removed from the repo file.
It did not affect any test.

## One-time setup commands

Type these in the **MAVProxy console** (the SITL terminal), not in a normal bash terminal.
(`param` is a MAVProxy command. In bash you get `Command 'param' not found`.)

```
param set SIM_GPS1_ENABLE 0
param load /home/<you>/vio_gps_denied.parm
param show SIM_GPS*
param show EK3_SRC1_*
```

Expected output of the last two:

```
SIM_GPS1_ENABLE  0.0   # Disable
EK3_SRC1_POSXY   6.0   # ExternalNav
EK3_SRC1_POSZ    1.0   # Baro
EK3_SRC1_VELXY   6.0   # ExternalNav
EK3_SRC1_VELZ    6.0   # ExternalNav
EK3_SRC1_YAW     6.0   # ExternalNav
```

If `SIM_GPS1_ENABLE` is unknown on your ArduPilot version, use `param set SIM_GPS_DISABLE 1` (older versions).

## Restart SITL after loading

Close the SITL terminal (Ctrl+C) and start it again (Step 2 in `03-start-the-simulation.md`).
The values are saved, so you do not load them again. The EKF settings only take effect after a restart.

**Do not use `reboot` in the MAVProxy console.** It stops `arducopter` and `sim_vehicle.py` does not start it again.
You will see `EOF on TCP socket` and `Connection refused`.

After every SITL restart, type `set streamrate 30` again in the MAVProxy console.

## Check the values at any time

```
param show EK3_SRC1_*
param show VISO*
param show SIM_GPS*
param show AHRS_EKF_TYPE
param show EK2_ENABLE
param show EK3_ENABLE
```

Values seen on 2026-12-21: `AHRS_EKF_TYPE 3`, `EK2_ENABLE 0`, `EK3_ENABLE 1`, `VISO_TYPE 1`, and the table above.

## Go back to GPS (undo)

```
param set SIM_GPS1_ENABLE 1
param set VISO_TYPE 0
param set EK3_SRC1_POSXY 3
param set EK3_SRC1_VELXY 3
param set EK3_SRC1_VELZ 3
param set EK3_SRC1_YAW 1
```

Then restart SITL.

## On the real Cube (not tested yet)

The same EK3 and VISO parameters are planned for the Cube Orange+. For a real GPS-free flight you also
need to disable the GPS driver or unplug the GPS. That part is **not tested** and not covered here.
