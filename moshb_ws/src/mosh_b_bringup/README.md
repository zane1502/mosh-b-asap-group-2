# mosh_b_bringup

Launch files and configuration that start the whole real MoSH-B: the robot description, motor control through the Nano (MBP bridge) and the lidar.

- `launch/real_robot.launch.py`: robot_state_publisher, ros2_control (`MoshB_Real_Wheels`), joint_state_broadcaster, diff_drive_controller (`/cmd_vel`, `/odom`) and the Oradar MS200 lidar (`/scan`).
- `config/mosh_b_real_controllers.yaml`: controller limits.
- `config/99-mosh-b.rules`: udev names. `/dev/mosh_b_arduino` is the Nano on the Pi UART; `/dev/mosh_b_lidar` is the MS200.

## Start

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash     # MS200 driver (oradar_lidar), built separately
source ~/moshb_ws/install/setup.bash
ros2 launch mosh_b_bringup real_robot.launch.py
```

| Argument | Default | Meaning |
|---|---|---|
| `device` | `auto` | Nano port. `auto` tries `/dev/mosh_b_arduino`, `/dev/serial0`, `/dev/ttyAMA0`, then USB, but never the lidar's adapter. |
| `lidar` | `true` | Start the MS200. |
| `lidar_port` | `auto` | Lidar port. `auto` tries `/dev/mosh_b_lidar`, then the MS200 adapter (`/dev/serial/by-id/*USB_Single_Serial*`), then any `/dev/ttyACM*` or `/dev/ttyUSB*` that isn't the Nano's. |

If the lidar can't start, the launch prints why (`Lidar: ...`) and the robot still drives.

## Lidar: Oradar MS200

- **Driver:** package `oradar_lidar`, from `design_studio_first_ros/src/MS200_ros`. It is built in `~/ros2_ws` on the Pi:
  ```bash
  cd ~/ros2_ws && MAKEFLAGS=-j1 colcon build --packages-select oradar_lidar --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF
  ```
  This takes about 9 minutes on the Pi 3.
- **Local fix:** `sdk/src/ord_lidar_driver.cpp` needs `return true;` at the end of `uart_data_find_init_info`. Without it, that `bool` function falls off the end, which is undefined behaviour at `-O3`.
- **USB adapter:** CH9102 (`1a86:55d4`). It appears as `/dev/ttyACM0`, not ttyUSB0.
- **Topic and frame:** the launch publishes `/scan` in `lidar_link`, the URDF's frame. It does not use the driver's own `MS200/scan`, `laser_frame` or its static transform.
- **Settings:** 230400 baud, 10 Hz, 0.8° steps, 0.05-20 m.
- **Measured on 3 Dec 2026:** 10.0 Hz, 451 points per scan, 97% valid.
- **Install the udev names** (sudo):
  ```bash
  sudo cp config/99-mosh-b.rules /etc/udev/rules.d/ && sudo udevadm control --reload && sudo udevadm trigger
  ```

## SLAM and Nav2 (on the laptop)

The Pi runs `real_robot.launch.py` (wheels, `/odom`, TF, `/scan`); the laptop runs the mapping and navigation. Both on the same network and `ROS_DOMAIN_ID`, and without `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. On the laptop, build `mosh_b_bringup` and `mosh_b_description` (needs `slam_toolbox` and `nav2_bringup`), then:

```bash
ros2 launch mosh_b_bringup slam_nav.launch.py              # SLAM + Nav2 + RViz: set goals with "Nav2 Goal"
ros2 launch mosh_b_bringup slam_nav.launch.py nav:=false   # mapping only: drive with teleop (stamped:=true)
ros2 run nav2_map_server map_saver_cli -f ~/maps/room     # save the map
```

- **Parameters:** the launch loads the installed Nav2 and slam_toolbox defaults, then puts `config/mosh_b_nav2.yaml` and `config/mosh_b_slam.yaml` on top. The merged files go to `~/.ros/`.
- **Footprint:** every visual of the robot spans x −0.187..+0.033 and y ±0.093 in `base_footprint`. Plus 1 cm, that gives `[[0.04, 0.10], [0.04, -0.10], [-0.20, -0.10], [-0.20, 0.10]]`, with inflation 0.30 m.
- **Speeds:** MPPI 0.12 m/s and 0.8 rad/s, inside the controller limits (0.14 m/s, 1.6 rad/s). Turns are kept gentle so the scans stay clean.
- **Newer Nav2 (Lyrical):** its `navigation_launch.py` no longer starts a lifecycle manager, so this launch starts one.
- **Stopping:** after Ctrl-C the lifecycle manager can keep running. Press Ctrl-C again, or `kill` its PID.
