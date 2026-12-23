#include <iostream>
#ifdef LASER_ODOM_CALIBRATION_ROS2
#include <rclcpp/rclcpp.hpp>
#else
#include <ros/ros.h>
#endif

int main(int argc, char **argv)
{
#ifdef LASER_ODOM_CALIBRATION_ROS2
  rclcpp::init(argc, argv);
  rclcpp::shutdown();
#else
  ros::init(argc, argv, "laser_odom_calib");
#endif

  return 0;
}
