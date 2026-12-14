# tango_controller

ROS 2 package for the Tango differential-drive robot used in ENG35 4545 Autonomous Robot Development at Suranaree University of Technology.

It covers the full chain from motors to missions:

- **Bring-up:** a serial bridge to the ESP32 motor board, the RPLIDAR, the laser transform, and an optional EKF.
- **Mapping** with slam_toolbox.
- **Navigation** with Nav2 on a saved map.
- **Example scripts:** go to a pose, follow waypoints, follow a path, and take goals over MQTT.

The package is written for ROS 2 Jazzy (Ubuntu 24.04).

## Package layout

```text
tango_controller/
├── config/
│   ├── bringup.yaml                    # serial ports, LiDAR model, laser pose, wheel geometry
│   ├── ekf.yaml                        # robot_localization: fuse wheel odometry and IMU
│   ├── mapper_params_online_async.yaml # slam_toolbox
│   └── nav2_params.yaml                # AMCL, planner, Regulated Pure Pursuit, costmaps
├── launch/
│   ├── tango_bringup.launch.py         # base + LiDAR + laser TF (+ EKF)
│   ├── mapping.launch.py               # slam_toolbox, online async
│   └── navigation.launch.py            # Nav2 bring-up with a saved map
├── maps/                               # map, rsp and home maps (.yaml + .pgm)
└── tango_controller/
    ├── tangobase_interface.py          # ESP32 serial bridge: /cmd_vel in, odometry and IMU out
    ├── p2p.py                          # go to one pose
    ├── waypoint.py                     # follow a list of waypoints
    ├── follow_path.py                  # follow a hand-made path
    ├── p2p_mqtt.py                     # take goals from an MQTT broker
    └── simple_mqtt.py                  # MQTT connection test
```

## Install

Install the ROS 2 dependencies:

```bash
sudo apt install ros-$ROS_DISTRO-navigation2 ros-$ROS_DISTRO-nav2-bringup \
  ros-$ROS_DISTRO-slam-toolbox ros-$ROS_DISTRO-robot-localization \
  ros-$ROS_DISTRO-nav2-simple-commander python3-serial python3-paho-mqtt
```

The LiDAR driver comes from source. Clone it into the same workspace, then clone and build this package:

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/Slamtec/sllidar_ros2.git
git clone https://github.com/phuwanat-vg/tango_controller.git
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

## Hardware setup

`config/bringup.yaml` holds the robot's settings:

| Setting | Default | Meaning |
|---|---|---|
| `bringup.use_ekf` | `true` | Fuse wheel odometry and IMU with robot_localization |
| `bringup.lidar.model` | `c1` | Picks `sllidar_<model>_launch.py` |
| `bringup.lidar.port` | `/dev/lidar` | LiDAR serial port |
| `bringup.laser_tf` | z 0.15 m, yaw π | Pose of `laser_frame` in `base_link` (the LiDAR faces backwards) |
| `tangobase.port` | `/dev/robot` | ESP32 motor board serial port |
| `tangobase.wheel_base` | 0.179 m | Distance between the wheels |
| `tangobase.wheel_radius` | 0.0325 m | Wheel radius |
| `tangobase.ppr` | 4000 | Encoder pulses per wheel turn |

`/dev/robot` and `/dev/lidar` are udev names. Without udev rules, pass the real port instead:

```bash
ros2 launch tango_controller tango_bringup.launch.py lidar_port:=/dev/ttyUSB0
```

For the base, change `tangobase.port` in `bringup.yaml`.

## Run

### 1. Bring up the robot

```bash
ros2 launch tango_controller tango_bringup.launch.py
```

This starts:

- `tangobase_interface`, the serial bridge to the motor board
- the LiDAR driver
- a static transform `base_link → laser_frame`
- the EKF, when it is enabled

| | With EKF (`use_ekf:=true`) | Without EKF (`use_ekf:=false`) |
|---|---|---|
| `/odom` comes from | EKF output | Wheel odometry |
| TF `odom → base_link` from | EKF | `tangobase_interface` |

### 2. Make a map

With the robot brought up, start SLAM and drive slowly around the area. Revisit places so loops close.

```bash
ros2 launch tango_controller mapping.launch.py
```

Save the map into the package's `maps/` folder, then rebuild so the new map is installed:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/tango_controller/maps/my_map
cd ~/ros2_ws && colcon build --symlink-install
```

### 3. Navigate

With the robot brought up and SLAM stopped, start Nav2. Point `map:=` at the map you want, or leave it out to use `maps/map.yaml`.

```bash
ros2 launch tango_controller navigation.launch.py map:=$HOME/ros2_ws/src/tango_controller/maps/my_map.yaml use_rviz:=true
```

In RViz:

1. Click **2D Pose Estimate** and drag where the robot really is.
2. Wait until the AMCL particles gather.
3. Click **Nav2 Goal** to send a goal.

### 4. Example scripts

Run these while Nav2 is running. Edit the coordinates in each file to suit your map. They are in the `map` frame, in metres and degrees.

```bash
ros2 run tango_controller p2p           # go to one pose
ros2 run tango_controller waypoint      # visit each waypoint in turn
ros2 run tango_controller follow_path   # follow a straight-line path through the listed points
```

Because the workspace is built with `--symlink-install`, changes to these scripts take effect without a rebuild. A new script needs an entry in `setup.py` and another `colcon build`.

## MQTT

`p2p_mqtt.py` connects to an MQTT broker over TLS on port 8883 (for example HiveMQ Cloud):

| Direction | Topic | Payload |
|---|---|---|
| In | `robot/goal` | `{"x": 2.0, "y": 1.0, "yaw": 90}`, with x and y in metres and yaw in degrees |
| Out | `robot/state` | `READY`, `NAVIGATING`, `SUCCEEDED` or `FAILED` (retained) |

A new goal replaces the one in progress.

The broker address, username and password in `p2p_mqtt.py` and `simple_mqtt.py` are placeholders (`xxx`). Put in your own before running, and do not commit real credentials.

```bash
ros2 run tango_controller p2p_mqtt
```

`ros2 run tango_controller simple_mqtt` only checks that the broker connection works.

## Base interface

`tangobase_interface` talks to the ESP32 at 115200 baud.

**Serial protocol**

| Direction | Line | Meaning |
|---|---|---|
| To the board | `VX:<m/s>,WY:<rad/s>` | Velocity command, from `/cmd_vel` |
| To the board | `PID:<kp>,<ki>,<kd>,<kff>` | Wheel PID gains, through `send_pid()` (not called by default) |
| From the board | `en:<left>,<right>` | Encoder ticks since the last line |
| From the board | `sp:<left>,<right>` | Wheel speeds |
| From the board | `im:` + 9 values | IMU data |
| From the board | `pid:` | Confirms the gains it set |

**ROS topics**

| Topic | Type | Direction |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Subscribed |
| `/odom/raw` | `nav_msgs/Odometry` | Published at 50 Hz |
| `/imu/data` | `sensor_msgs/Imu` | Published |
| `/wheel/encoder` | `std_msgs/String` | Published |
| `/wheel/vel` | `geometry_msgs/Twist` | Published |

When the node shuts down it sends a zero velocity, so the robot stops.
