Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)

-----------------------

# ublox_f10n_node

**Contents:**

- [What is this package for?](#what-is-this-package-for)
- [Installation](#installation)
- [Launch parameters](#launch-parameters)
- [GPS L5 health override](#gps-l5-health-override)
- [Published topics](#published-topics)
- [Signal monitoring](#signal-monitoring)
- [Covariance handling](#covariance-handling)
- [Troubleshooting and tests](#troubleshooting-and-tests)

-------------

## What is this package for?

A robot needs to know where it is and how much it can trust that position.
This driver reads satellite measurements from a u-blox NEO-F10N and shares
the receiver's position estimate with ROS 2. For example, a robot near a
building may still get a position even when walls block some signals. The
driver also reports how uncertain that position is and which signals the
receiver used.

The driver uses the u-blox binary protocol (UBX) over a serial port.
It enables GPS L1/L5, Galileo E1/E5a and BeiDou B1C/B2a. **This package
enables the GPS L5 health override by default for evaluation.** See
[GPS L5 health override](#gps-l5-health-override) before launching.

## Installation

These instructions use ROS 2 Lyrical on Linux and a workspace at
`~/gps_ws`. Place this package in `~/gps_ws/src/ublox_f10n_node`.
It uses the `ublox_ubx_msgs` message definitions from the `lyrical`
branch of `slgrobotics/ublox_dgnss`. Only the message package is needed
from that repository.

If `~/gps_ws/src/ublox_dgnss` is missing, clone it once.

```bash
cd ~/gps_ws/src
git clone --branch lyrical https://github.com/slgrobotics/ublox_dgnss.git
```

In a shell with ROS 2, colcon and rosdep installed and rosdep initialized,
install the dependencies and build both packages.

```bash
source /opt/ros/lyrical/setup.bash
cd ~/gps_ws
rosdep install --from-paths src/ublox_f10n_node src/ublox_dgnss/ublox_ubx_msgs --ignore-src -r -y
colcon build --packages-up-to ublox_f10n_node
source install/setup.bash
```

Connect the receiver through a USB-to-UART adapter with both transmit and
receive lines connected. The driver must be able to send configuration
commands as well as read data. Check the port and its group permissions.

```bash
ls -l /dev/ttyUSB0 /dev/serial/by-id/
id -nG
```

If the port belongs to `dialout` and your account lacks access, run
`sudo usermod -aG dialout "$USER"`, then log out and back in.

## Launch parameters

Start the standalone node with the defaults. Source the workspace in each
new terminal, including terminals used for monitoring.

```bash
source ~/gps_ws/install/setup.bash
ros2 launch ublox_f10n_node f10n.launch.py
```

| Argument | Default | Meaning |
|---|---|---|
| `port` | `/dev/ttyUSB0` | Serial device. A stable path under `/dev/serial/by-id/` also works. |
| `baud` | `38400` | Host serial speed. Must match the existing receiver speed. |
| `rate_hz` | `5` | Navigation updates per second. Supported values are `1`, `2`, `4` and `5`. |
| `frame_id` | `gps` | Frame ID in message headers. The driver does not publish a TF transform. |
| `gps_l5_health_override` | `true` | Use GPS L1 health for the same satellite's L5 signal. |

For example, to use a second adapter and a different antenna frame, stop
the previous launch with Ctrl+C and run

```bash
ros2 launch ublox_f10n_node f10n.launch.py port:=/dev/ttyUSB1 frame_id:=gps_link rate_hz:=2
```

The node reads parameters at startup. It sends `CFG-VALSET` on connection
and reconnection, enables UART1 UBX output and disables UART1 NMEA output.
It writes to receiver RAM only. Stopping the node leaves those settings
active until the receiver is reset or reconfigured.

## GPS L5 health override

With the default `true`, the receiver uses GPS L1 health in place of the
broadcast GPS L5 health flag. The startup warning is intentional. This
evaluation setting can allow use of an L5 signal flagged unhealthy. It
does not guarantee that the receiver will use every tracked L5 signal.

To restore the receiver's own GPS L5 health checks, launch with

```bash
ros2 launch ublox_f10n_node f10n.launch.py gps_l5_health_override:=false
```

This explicitly clears the override in RAM, even after a previous run with
it enabled. See the [u-blox GPS L5 configuration application note](https://content.u-blox.com/sites/default/files/documents/GPS-L5-configuration_AppNote_UBX-21038688.pdf#page=5).

## Published topics

The node is named `ublox_f10n`. Rates below assume `rate_hz:=5`.
The first five topics follow `rate_hz`. Satellite and signal reports stay
at 1 Hz.

| Topic | ROS 2 type | Rate | Contents |
|---|---|---:|---|
| `/fix` | `sensor_msgs/msg/NavSatFix` | 5 Hz | Latitude and longitude in degrees, ellipsoid altitude in meters, fix status and position covariance |
| `/ubx_nav_pvt` | `ublox_ubx_msgs/msg/UBXNavPVT` | 5 Hz | Position, velocity, time, fix quality and accuracy estimates |
| `/ubx_nav_cov` | `ublox_ubx_msgs/msg/UBXNavCov` | 5 Hz | Position and velocity covariance in North-East-Down coordinates |
| `/ubx_nav_dop` | `ublox_ubx_msgs/msg/UBXNavDOP` | 5 Hz | Dilution of precision, scaled by 0.01 |
| `/ubx_nav_status` | `ublox_ubx_msgs/msg/UBXNavStatus` | 5 Hz | Navigation status and time to first fix |
| `/ubx_nav_sat` | `ublox_ubx_msgs/msg/UBXNavSat` | 1 Hz | Satellite identifiers, elevation, azimuth and usage flags |
| `/ubx_nav_sig` | `ublox_ubx_msgs/msg/UBXNavSig` | 1 Hz | Signal identifiers, strength, lock quality and measurement usage |
| `/ubx_nav_sig_summary` | `std_msgs/msg/String` | 1 Hz | Readable signal lists grouped by frequency band |

Headers use the node clock at message processing time. The `/fix` header
comes from NAV-PVT. Use `itow` (GPS time of week in milliseconds) to
match raw UBX reports from the same navigation epoch.

## Signal monitoring

Read the summary continuously or inspect a single raw report.

```bash
ros2 topic echo /ubx_nav_sig_summary --field data
ros2 topic echo /ubx_nav_sig --once
```

The console also prints a summary about every 15 seconds. Each entry
identifies the constellation, satellite and signal. For example,
`GPS-08/L5Q` is the L5 Q component from GPS satellite 08.

- **Tracked** means the signal has code lock and time synchronization
  (`quality_ind` from 4 through 7).
- **Range-used** means `sig_flags.pr_used` or `sig_flags.cr_used` is set.
  Doppler-only use does not count. Check `cno` for signal strength in dB-Hz.
- **L1** includes Galileo E1 and BeiDou B1C. **L5** includes Galileo E5a
  and BeiDou B2a. Counts refer to signals, so one satellite can appear twice.

To check dual-frequency ranging, look for the same satellite in both
`range-used` lists at the same `itow`. For example, `GPS-08/L1CA` and
`GPS-08/L5Q` together confirm GPS dual-frequency ranging for that satellite.
An L5 entry under `tracked` alone does not establish usage.

## Covariance handling

Covariance describes the uncertainty of the position estimate. Check
the publication rate, the source of the estimate and the full matrix.

```bash
ros2 topic hz /fix
ros2 topic echo /fix --once
ros2 topic echo /ubx_nav_cov --once
```

The driver pairs NAV-PVT and NAV-COV by exact `itow` in either arrival
order. It waits up to about 400 ms for missing covariance and publishes
fixes in order. A late covariance never replaces an already published fix.

| `/fix.position_covariance_type` | When it applies |
|---|---|
| `3` — `KNOWN` | Matching NAV-COV has `pos_cor_valid` set, finite position entries and positive diagonal values. |
| `1` — `APPROXIMATED` | A valid 3D position lacks usable matching covariance. The driver uses NAV-PVT accuracy estimates. |
| `0` — `UNKNOWN` | No valid fix, or a 2D fix without usable matching covariance. |

For known covariance, the driver converts the receiver's North-East-Down
matrix to ROS East-North-Up (ENU). The row-major `position_covariance`
array represents this symmetric matrix in m².

```text
[  EE   NE  -ED ]
[  NE   NN  -ND ]
[ -ED  -ND   DD ]
```

For the fallback, the driver converts `h_acc` and `v_acc` from millimeters
to meters. It divides the horizontal variance equally between East and
North. Cross-covariances are zero.

```text
East variance  = (h_acc / 1000)² / 2
North variance = (h_acc / 1000)² / 2
Up variance    = (v_acc / 1000)²
```

For example, 3 m horizontal and 5 m vertical accuracy give diagonal
values of 4.5, 4.5 and 25 m². Take the square root of each diagonal value
to get the corresponding standard deviation in meters. Valid NAV-COV
automatically takes priority again when it returns.

## Troubleshooting and tests

- **Port busy or silent.** Check `fuser -v /dev/ttyUSB0`, permissions,
  wiring and baud rate. Stop other readers before starting the driver.
  The node retries after three seconds on a serial error or NAV-PVT timeout.
- **Missing acknowledgement.** After three seconds without a CFG-VALSET
  acknowledgement, the driver requests the RAM settings with CFG-VALGET.
  Check for a later verification message. Receiving NAV-PVT alone does
  not confirm every requested setting.
- **Unexpected covariance type.** Compare `itow` on NAV-PVT and NAV-COV
  and check `pos_cor_valid`. Large values with type `3` reflect the
  receiver's own uncertainty, which can increase indoors.

Run the package tests from the built workspace without a connected receiver.

```bash
cd ~/gps_ws
source install/setup.bash
colcon test --packages-select ublox_f10n_node
colcon test-result --test-result-base build/ublox_f10n_node --verbose
```

For message layouts, signal identifiers and configuration keys, see the
[u-blox F10 SPG 6.00 interface description](https://content.u-blox.com/sites/default/files/documents/u-blox-F10-SPG-6.00_InterfaceDescription_UBX-23002975.pdf).

-----------------------

Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)
