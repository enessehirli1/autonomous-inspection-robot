#!/usr/bin/env python3
"""
LanderPi Gazebo Simülasyon Launch Dosyası

Bu launch dosyası şunları başlatır:
  1. Gazebo Classic 11 (empty_world.world ile)
  2. robot_state_publisher (URDF'ten TF yayımlar)
  3. spawn_entity.py (robotu dünyaya koyar)

Tez: Otonom Endüstriyel Denetim Robotu
    Aydın Adnan Menderes Üniversitesi, Bilgisayar Mühendisliği
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    SetEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Paket yolları
    pkg_landerpi_description = get_package_share_directory('landerpi_description')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    # AWS warehouse modelleri — model:// URI çözümü için GAZEBO_MODEL_PATH'a eklenecek
    aws_models_path = os.path.join(pkg_landerpi_description, 'models')
    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    combined_model_path = aws_models_path + ':' + existing_model_path if existing_model_path else aws_models_path

    # Dosya yolları
    default_world_path = os.path.join(
        pkg_landerpi_description, 'worlds', 'empty_world.world'
    )
    urdf_xacro_path = os.path.join(
        pkg_landerpi_description, 'urdf', 'landerpi.xacro'
    )

    # Launch argümanları
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=default_world_path,
        description='Gazebo world file path'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock'
    )

    spawn_x_arg = DeclareLaunchArgument('spawn_x', default_value='0.0')
    spawn_y_arg = DeclareLaunchArgument('spawn_y', default_value='0.0')
    spawn_z_arg = DeclareLaunchArgument('spawn_z', default_value='0.1')
    spawn_yaw_arg = DeclareLaunchArgument('spawn_yaw', default_value='0.0')

    # URDF'i xacro ile derle
    robot_description = {
        'robot_description': ParameterValue(
            Command(['xacro ', urdf_xacro_path]),
            value_type=str,
        ),
        'use_sim_time': LaunchConfiguration('use_sim_time'),
    }

    # 1. Gazebo server + client başlat
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'verbose': 'true',
        }.items(),
    )

    # 2. robot_state_publisher — URDF'i TF olarak yayımlar
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
    )

    # 3. Robotu Gazebo'ya spawn et
    spawn_entity_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_entity',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'landerpi',
            '-x', LaunchConfiguration('spawn_x'),
            '-y', LaunchConfiguration('spawn_y'),
            '-z', LaunchConfiguration('spawn_z'),
            '-Y', LaunchConfiguration('spawn_yaw'),
        ],
    )

    return LaunchDescription([
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', combined_model_path),
        world_arg,
        use_sim_time_arg,
        spawn_x_arg,
        spawn_y_arg,
        spawn_z_arg,
        spawn_yaw_arg,
        gazebo_launch,
        robot_state_publisher_node,
        spawn_entity_node,
    ])
