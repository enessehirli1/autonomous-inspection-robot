"""
Nav2 launch file for landerpi simulation.

Starts the full Nav2 stack:
  - map_server (loads pre-saved map)
  - amcl (localization on the map)
  - controller_server (DWB local planner)
  - planner_server (NavFn global planner)
  - smoother_server, behavior_server
  - bt_navigator (Behavior Tree orchestrator)
  - waypoint_follower
  - velocity_smoother
  - lifecycle_manager (orchestrates startup of the above)

Prerequisites:
  - Gazebo running (with prototype_world.world)
  - EKF running (provides odom -> base_footprint TF)
  - Map file present at ~/landerpi_ws/maps/factory_world_with_ekf.yaml

Usage:
    ros2 launch landerpi_description nav2.launch.py
    ros2 launch landerpi_description nav2.launch.py map:=/path/to/other.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('landerpi_description')
    nav2_params_path = os.path.join(pkg_share, 'config', 'simulation_nav2.yaml')

    default_map_path = os.path.expanduser(
        '~/landerpi_ws/maps/factory_world_with_ekf.yaml'
    )

    map_arg = DeclareLaunchArgument(
        'map',
        default_value=default_map_path,
        description='Path to the map .yaml file'
    )
    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=nav2_params_path,
        description='Path to the Nav2 parameters .yaml file'
    )

    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')

    # ---------------- Lifecycle managed nodes ----------------
    lifecycle_nodes = [
        'map_server',
        'amcl',
        'controller_server',
        'planner_server',
        'smoother_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
    ]

    common_params = [params_file, {'use_sim_time': True}]

    nodes = [
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': True, 'yaml_filename': map_yaml}],
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=common_params,
        ),
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=common_params,
            remappings=[('cmd_vel', '/controller/cmd_vel')],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=common_params,
        ),
        Node(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            output='screen',
            parameters=common_params,
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=common_params,
            # Spin and other behaviors must publish to /controller/cmd_vel
            # because the Gazebo planar_move plugin subscribes only to that topic
            # (URDF remapping: cmd_vel:=controller/cmd_vel).
            # Mutual exclusion with DWB is ensured by Sequence in BT (not parallel).
            remappings=[('cmd_vel', '/controller/cmd_vel')],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=common_params,
        ),
        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            output='screen',
            parameters=common_params,
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[
                {'use_sim_time': True},
                {'autostart': True},
                {'node_names': lifecycle_nodes},
                {'bond_timeout': 0.0},
                {'attempt_respawn_reconnection': True},
            ],
        ),
    ]

    return LaunchDescription([map_arg, params_arg] + nodes)
