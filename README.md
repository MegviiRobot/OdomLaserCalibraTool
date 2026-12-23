# laser_odom_calibration

This package estimates the extrinsic parameters between a LiDAR and odometry,
the odometry wheel parameters, and related uncertainty.

## Requirements

- Eigen3
- ROS 1 with `roscpp`, `rosbag`, `sensor_msgs`, `nav_msgs`, and `geometry_msgs`;
  or ROS 2 with `rclcpp`, `rosbag2_cpp`, and the corresponding message packages.
- ROS 2 bags must contain `sensor_msgs/msg/LaserScan` and
  `nav_msgs/msg/Odometry` topics. ROS 1 bags use the equivalent ROS 1 message
  types.

## Build

Build in a workspace sourced for the ROS version you want to use.

ROS 1:

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

ROS 2:

```bash
cd ~/ros2_ws
colcon build --packages-select laser_odom_calibration
colcon build --packages-select laser_odom_calibration --symlink-install
source install/setup.bash
```

## Run

For ROS 1, `bagname` is the bag file name without the `.bag` extension:

```bash
roslaunch laser_odom_calibration example.launch \
  file_path:=/path/to/bags bagname:=my_recording \
  laser_topic:=scan odom_topic:=odom
```

For ROS 2, `bagname` is the rosbag2 directory name (the directory containing
`metadata.yaml`); the directory can be passed as `file_path` plus `bagname`:

```bash
ros2 launch laser_odom_calibration example.launch.py \
  file_path:=/path/to/bags bagname:=my_recording \
  laser_topic:=scan odom_topic:=odom
```

Result files are written using the bag name as a filename prefix in `file_path`.
For odometry, the tool uses the linear and angular velocity in
`nav_msgs/Odometry` and derives the wheel velocities from them.

## Authors

- Zhijie Wang (paul dot wangzhijie at outlook dot com)
- Yijia He ([Chinese version](https://blog.csdn.net/heyijia0327/article/details/88571176))
- Xiao Liu ([homepage](http://www.liuxiao.org/))

## Reference

Censi, Andrea, Franchi, Antonio, Marchionni, Luca & Oriolo, Giuseppe (2013).
“Simultaneous calibration of odometry and sensor parameters for mobile
robots.” *IEEE Transactions on Robotics*, 29, 475-492.
