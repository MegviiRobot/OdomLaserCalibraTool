from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('file_path', default_value='/home/tx/'),
        DeclareLaunchArgument('bagname', default_value='rosbag2_2026_11_03-11_36_46'),
        DeclareLaunchArgument('laser_topic', default_value='scan1'),
        DeclareLaunchArgument('odom_topic', default_value='odom'),
        Node(
            package='laser_odom_calibration',
            executable='io_test',
            name='calib',
            output='screen',
            parameters=[{
                'file_path': LaunchConfiguration('file_path'),
                'bagname': LaunchConfiguration('bagname'),
                'laser_topic': LaunchConfiguration('laser_topic'),
                'odom_topic': LaunchConfiguration('odom_topic'),
            }],
        ),
    ])
