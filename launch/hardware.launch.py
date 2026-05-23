#!/usr/bin/env python3
# ============================================================
# solucion_robot — hardware.launch.py
# MODO 1: Hardware real (ESP32 + micro-ROS)
# Levanta: micro_ros_agent, robot_state_publisher,
#          odom_fusion (ticks+IMU -> odom), drawing_controller,
#          RViz (opcional para ver el dibujo).
#
# Requisito: el ESP32 debe estar flasheado con el firmware y
# conectado por USB (serial) o WiFi. Ajusta el device abajo.
# ============================================================
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('solucion_robot')
    xacro_file = os.path.join(pkg, 'urdf', 'solucion_robot.urdf.xacro')
    rviz_cfg = os.path.join(pkg, 'rviz', 'drawing.rviz')
    default_wp = os.path.join(pkg, 'config', 'waypoints.json')

    robot_desc = ParameterValue(Command(['xacro ', xacro_file, ' use_gazebo:=false']), value_type=str)
    waypoints = LaunchConfiguration('waypoints')
    serial_dev = LaunchConfiguration('serial_device')

    return LaunchDescription([
        DeclareLaunchArgument('waypoints', default_value=default_wp),
        DeclareLaunchArgument('serial_device', default_value='/dev/ttyUSB0',
                              description='Puerto serie del ESP32'),

        # --- micro-ROS Agent (transporte serial) ---
        Node(
            package='micro_ros_agent',
            executable='micro_ros_agent',
            arguments=['serial', '--dev', serial_dev, '-b', '115200'],
            output='screen'),

        # --- robot_state_publisher ---
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_desc}],
            output='screen'),

        # --- Odometría: ticks + IMU del ESP32 ---
        Node(
            package='solucion_robot',
            executable='odom_fusion.py',
            parameters=[{'wheel_separation': 0.0992,
                         'wheel_radius': 0.0325,
                         'ticks_per_rev': 1440.0,
                         'use_imu_yaw': True}],
            output='screen'),

        # --- Cerebro del dibujo (controla servo vía /pen_state) ---
        Node(
            package='solucion_robot',
            executable='drawing_controller.py',
            parameters=[{'waypoints_file': waypoints,
                         'use_gazebo_pen': False}],
            output='screen'),

        # --- RViz para ver la traza dibujada ---
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_cfg],
            output='screen'),
    ])
