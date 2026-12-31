# R5A ROS2 Car

A ROS2 Jazzy robot stack for the TBoard R5A (RK3588S). It drives a WHEELTEC
C30D chassis with an LDROBOT LD14P lidar and exposes a phone-browser remote over
the board's own Wi-Fi hotspot.

- **C30D chassis** — `c30d_driver` speaks the C30D serial protocol and publishes
  `/cmd_vel` consumption plus a dead-reckoned `/odom`.
- **LD14P lidar** — `ld14p_driver` parses the 47-byte frames and publishes
  `/scan` as a 360° `LaserScan`.
- **Obstacle avoidance** — `avoidance` is lidar-only: it subtracts the car body
  from each range to compute bumper-to-obstacle clearance, then slows, dodges or
  reverses before the chassis moves.
- **Web remote** — `web_bridge` runs an HTTP server on `0.0.0.0:12380` and
  bridges REST calls to ROS2 topics; `web_html.py` embeds the mobile UI.

No camera input is used for avoidance.

## Layout

```
r5a_car/            the ROS2 Python package (nodes)
launch/             ros2 launch file
resource/           ament resource index marker
setup.py            package metadata and console-script entry points
package.xml         package manifest
r5a-ros2.service    systemd unit (starts the whole stack)
57-r5a-serial.rules udev rule (fixed /dev/ttyC30D and /dev/ttyLD14P)
```

## Build

```bash
mkdir -p /root/r5a_car_ws/src/r5a_car
# copy this repository into src/r5a_car
cd /root/r5a_car_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select r5a_car
source /root/r5a_car_ws/install/setup.bash
```

## Run

```bash
ros2 launch r5a_car r5a_car.launch.py
```

Then join the board hotspot (`4.1`) and open `http://192.168.4.1:12380`.

See the [project documentation](https://github.com/TBoardDex/documentation) for
the full wiring, installation and troubleshooting guide.
