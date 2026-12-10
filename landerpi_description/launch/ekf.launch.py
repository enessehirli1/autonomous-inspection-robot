"""
EKF launch file for landerpi simulation.

Starts robot_localization's ekf_filter_node, which fuses:
  - /odom_raw (planar_move plugin twist)
  - /imu/data (IMU plugin)

Outputs:
  - /odometry/filtered (filtered odometry topic)
  - odom -> base_footprint TF (planar_move's TF was disabled in URDF)

Usage:
    ros2 launch landerpi_description ekf.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('landerpi_description')
    ekf_config_path = os.path.join(pkg_share, 'config', 'simulation_ekf.yaml')

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config_path],
    )

    return LaunchDescription([ekf_node])
