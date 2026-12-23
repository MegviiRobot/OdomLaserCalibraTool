#include <io.h>
#include <utils.h>

#ifdef LASER_ODOM_CALIBRATION_ROS2
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#else
#include <nav_msgs/Odometry.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/LaserScan.h>
#endif

#include <stdexcept>

namespace
{

#ifdef LASER_ODOM_CALIBRATION_ROS2
typedef sensor_msgs::msg::LaserScan LaserScan;
typedef nav_msgs::msg::Odometry Odometry;

std::string normalizedTopicName(const std::string &topic_name)
{
  if (topic_name.empty() || topic_name[0] == '/') {
    return topic_name;
  }
  return "/" + topic_name;
}

template<typename Header>
double timestampFromHeader(const Header &header)
{
  return static_cast<double>(header.stamp.sec) +
         static_cast<double>(header.stamp.nanosec) * 1e-9;
}
#else
typedef sensor_msgs::LaserScan LaserScan;
typedef nav_msgs::Odometry Odometry;

template<typename Header>
double timestampFromHeader(const Header &header)
{
  return header.stamp.toSec();
}
#endif

void appendLaserScan(const LaserScan &scan, std::vector<messageIO::laserScanData> &laser_data)
{
  messageIO::laserScanData item;
  item.ranges = scan.ranges;
  item.scan_time = scan.scan_time;
  item.time_increment = scan.time_increment;
  item.timestamp = timestampFromHeader(scan.header);
  item.angle_increment = scan.angle_increment;
  item.max_angle = scan.angle_max;
  item.min_angle = scan.angle_min;
  item.max_range = scan.range_max;
  item.min_range = scan.range_min;
  laser_data.push_back(item);
}

void appendOdometry(const Odometry &odom, std::vector<messageIO::odometerData> &odom_data)
{
  messageIO::odometerData item;
  item.timestamp = timestampFromHeader(odom.header);
  const double left_radius = 0.085;
  const double right_radius = 0.085;
  const double wheel_base = 0.3741;
  static bool printed_robot_params = false;
  if (!printed_robot_params) {
    std::cout << "left_radius: " << left_radius << std::endl;
    std::cout << "right_radius: " << right_radius << std::endl;
    std::cout << "wheel_base: " << wheel_base << std::endl;
    printed_robot_params = true;
  }
  const double velocity = odom.twist.twist.linear.x;
  const double angular_velocity = odom.twist.twist.angular.z;
  item.v_l = (velocity / left_radius) - ((angular_velocity * wheel_base) / (2 * left_radius));
  item.v_r = (velocity / right_radius) + ((angular_velocity * wheel_base) / (2 * right_radius));
  odom_data.push_back(item);
}

}  // namespace

messageIO::messageIO()
{
}

void messageIO::readDataFromBag(const std::string &bag_name, const std::string &laser_topic_name,
                                const std::string &odom_topic_name,
                                std::vector<odometerData> &odom_data,
                                std::vector<laserScanData> &laser_data)
{
  std::cout << colouredString("Opening bag...", YELLOW, REGULAR) << std::endl;

#ifdef LASER_ODOM_CALIBRATION_ROS2
  rosbag2_cpp::Reader bag;
  bag.open(bag_name);
  rosbag2_storage::StorageFilter filter;
  const std::string normalized_laser_topic = normalizedTopicName(laser_topic_name);
  const std::string normalized_odom_topic = normalizedTopicName(odom_topic_name);
  if (!normalized_laser_topic.empty()) {
    filter.topics.push_back(normalized_laser_topic);
  }
  if (!normalized_odom_topic.empty()) {
    filter.topics.push_back(normalized_odom_topic);
  }
  bag.set_filter(filter);

  std::cout << colouredString("DONE!", GREEN, REGULAR) << std::endl;
  std::cout << colouredString("Querying topics in bag...", YELLOW, REGULAR) << std::endl;

  while (bag.has_next()) {
    const std::shared_ptr<rosbag2_storage::SerializedBagMessage> message = bag.read_next();
    rclcpp::SerializedMessage serialized_message(*message->serialized_data);

    const std::string topic_name = normalizedTopicName(message->topic_name);
    if (topic_name == normalized_laser_topic) {
      LaserScan scan;
      rclcpp::Serialization<LaserScan> serializer;
      serializer.deserialize_message(&serialized_message, &scan);
      appendLaserScan(scan, laser_data);
    } else if (topic_name == normalized_odom_topic) {
      Odometry odom;
      rclcpp::Serialization<Odometry> serializer;
      serializer.deserialize_message(&serialized_message, &odom);
      appendOdometry(odom, odom_data);
    }
  }
#else
  rosbag::Bag bag;
  try {
    bag.open(bag_name, rosbag::bagmode::Read);
  } catch (const std::exception &error) {
    throw std::runtime_error("Unable to open ROS1 bag '" + bag_name + "': " + error.what());
  }

  std::cout << colouredString("DONE!", GREEN, REGULAR) << std::endl;
  std::cout << colouredString("Querying topics in bag...", YELLOW, REGULAR) << std::endl;

  std::vector<std::string> topics;
  topics.push_back(laser_topic_name);
  topics.push_back(odom_topic_name);
  rosbag::View view(bag, rosbag::TopicQuery(topics));

  for (const rosbag::MessageInstance &message : view) {
    const sensor_msgs::LaserScanConstPtr scan = message.instantiate<sensor_msgs::LaserScan>();
    if (scan) {
      appendLaserScan(*scan, laser_data);
    }

    const nav_msgs::OdometryConstPtr odom = message.instantiate<nav_msgs::Odometry>();
    if (odom) {
      appendOdometry(*odom, odom_data);
    }
  }
  bag.close();
#endif

  std::cout << colouredString("Data reading finished!", GREEN, REGULAR) << std::endl;
}
