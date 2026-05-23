#!/usr/bin/env python3
# ============================================================
# solucion_robot — display_rviz.launch.py
# MODO 2: RViz (visualización + odometría cinemática)
# Levanta: robot_state_publisher, rviz_simulator (cinemático),
#          drawing_controller, RViz2.
# ============================================================
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = get_package_share_directory('solucion_robot')
    xacro_file = os.path.join(pkg, 'urdf', 'solucion_robot.urdf.xacro')
    rviz_cfg = os.path.join(pkg, 'rviz', 'drawing.rviz')
    default_wp = os.path.join(pkg, 'config', 'waypoints.json')

    robot_desc = ParameterValue(Command(['xacro ', xacro_file, ' use_gazebo:=false']), value_type=str)

    waypoints = LaunchConfiguration('waypoints')

    return LaunchDescription([
        DeclareLaunchArgument('waypoints', default_value=default_wp,
                              description='Ruta al waypoints.json'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_desc}],
            output='screen'),

        # Simulador cinemático (genera odom + tf + joint_states)
        Node(
            package='solucion_robot',
            executable='rviz_simulator.py',
            output='screen'),

        # Cerebro del dibujo
        Node(
            package='solucion_robot',
            executable='drawing_controller.py',
            parameters=[{'waypoints_file': waypoints,
                         'use_gazebo_pen': False}],
            output='screen'),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_cfg],
            output='screen'),
    ])
