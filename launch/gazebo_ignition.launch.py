#!/usr/bin/env python3
# ============================================================
# solucion_robot — gazebo_ignition.launch.py
# MODO 3: Simulación completa en Ignition Gazebo Fortress
# Levanta: Ignition + mundo, spawn del robot,
#          robot_state_publisher, ros_gz_bridge, scan_to_range,
#          drawing_controller, RViz (opcional).
# ============================================================
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            ExecuteProcess)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('solucion_robot')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(pkg, 'urdf', 'solucion_robot.urdf.xacro')
    world_file = os.path.join(pkg, 'worlds', 'drawing_world.sdf')
    bridge_cfg = os.path.join(pkg, 'config', 'ign_bridge.yaml')
    default_wp = os.path.join(pkg, 'config', 'waypoints.json')

    robot_desc = ParameterValue(Command(['xacro ', xacro_file, ' use_gazebo:=true']), value_type=str)
    waypoints = LaunchConfiguration('waypoints')

    return LaunchDescription([
        DeclareLaunchArgument('waypoints', default_value=default_wp),

        # --- 1) Lanza Ignition Gazebo con el mundo ---
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': f'-r {world_file}'}.items()),

        # --- 2) robot_state_publisher ---
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_desc,
                         'use_sim_time': True}],
            output='screen'),

        # --- 3) Spawn del robot en Ignition desde /robot_description ---
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-topic', 'robot_description',
                       '-name', 'solucion_robot',
                       '-z', '0.05'],
            output='screen'),

        # --- 4) Bridge ROS 2 <-> Ignition ---
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['--ros-args', '-p', f'config_file:={bridge_cfg}'],
            output='screen'),

        # --- 5) Sharp: LaserScan -> Range ---
        Node(
            package='solucion_robot',
            executable='scan_to_range.py',
            parameters=[{'use_sim_time': True}],
            output='screen'),

        # --- 6) Cerebro del dibujo ---
        Node(
            package='solucion_robot',
            executable='drawing_controller.py',
            parameters=[{'waypoints_file': waypoints,
                         'use_gazebo_pen': True,
                         'use_sim_time': True}],
            output='screen'),
    ])
