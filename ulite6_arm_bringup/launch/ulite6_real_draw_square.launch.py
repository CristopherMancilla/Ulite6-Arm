#!/usr/bin/env python3
"""Traza el cuadrado y el triangulo (mismo nodo draw_test.py de la
simulacion) con el UFactory Lite 6 REAL.

ATENCION: EL BRAZO SE MUEVE AL LANZAR ESTE ARCHIVO. Despeja el area de
trabajo, coloca el lienzo/hoja frente al robot y ten a mano el paro de
emergencia.

A diferencia de Gazebo (donde la base esta sobre una mesa del mundo),
aqui todo se expresa respecto a la base real del robot: la base esta en
el origen (base_xyz = [0,0,0], base_yaw = 0) y el lienzo se ubica con
canvas_x / canvas_y / canvas_z (metros, frame de la base).

Uso:
    ros2 launch ulite6_arm_bringup ulite6_real_draw_square.launch.py
    ros2 launch ulite6_arm_bringup ulite6_real_draw_square.launch.py \
        robot_ip:=192.168.1.163 canvas_x:=0.25 canvas_y:=0.0 canvas_z:=0.0 \
        cartesian_speed:=0.02
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    robot_ip = LaunchConfiguration('robot_ip')
    add_gripper = LaunchConfiguration('add_gripper')
    show_rviz = LaunchConfiguration('show_rviz')

    canvas_x = float(LaunchConfiguration('canvas_x').perform(context))
    canvas_y = float(LaunchConfiguration('canvas_y').perform(context))
    canvas_z = float(LaunchConfiguration('canvas_z').perform(context))
    draw_offset = float(LaunchConfiguration('draw_offset').perform(context))
    hover_offset = float(LaunchConfiguration('hover_offset').perform(context))
    cartesian_speed = float(LaunchConfiguration('cartesian_speed').perform(context))

    real_robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ulite6_arm_bringup'),
            'launch', 'ulite6_real_robot.launch.py')),
        launch_arguments={
            'robot_ip': robot_ip,
            'add_gripper': add_gripper,
            'show_rviz': show_rviz,
        }.items(),
    )

    # mismo nodo de dibujo que en Gazebo, pero con la geometria referida a
    # la base real del robot (sin mesa ni mundo)
    draw_node = Node(
        package='ulite6_arm_gazebo',
        executable='draw_test.py',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': False,
            'base_xyz': [0.0, 0.0, 0.0],
            'base_yaw': 0.0,
            'canvas_center_xy': [canvas_x, canvas_y],
            'canvas_surface_z': canvas_z,
            'draw_offset': draw_offset,
            'hover_offset': hover_offset,
            'cartesian_speed': cartesian_speed,
        }],
    )

    return [real_robot_launch, draw_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.163'),
        DeclareLaunchArgument('add_gripper', default_value='true'),
        DeclareLaunchArgument('show_rviz', default_value='true'),
        DeclareLaunchArgument('canvas_x', default_value='0.25',
                              description='Centro del lienzo en X (m, frame base)'),
        DeclareLaunchArgument('canvas_y', default_value='0.0',
                              description='Centro del lienzo en Y (m, frame base)'),
        DeclareLaunchArgument('canvas_z', default_value='0.0',
                              description='Altura de la superficie del lienzo (m, frame base)'),
        DeclareLaunchArgument('draw_offset', default_value='0.02',
                              description='Altura del TCP sobre el lienzo al trazar (m)'),
        DeclareLaunchArgument('hover_offset', default_value='0.06',
                              description='Altura de aproximacion (m)'),
        DeclareLaunchArgument('cartesian_speed', default_value='0.02',
                              description='Velocidad cartesiana del trazo (m/s)'),
        OpaqueFunction(function=launch_setup),
    ])
