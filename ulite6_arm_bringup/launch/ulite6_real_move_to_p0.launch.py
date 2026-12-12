#!/usr/bin/env python3
"""Posiciona el UFactory Lite 6 REAL en p0 (angulos articulares enseñados),
sin trazar nada -- util para llevar el brazo a la posicion inicial antes de
enseñar nuevos puntos o de arrancar otra rutina.

ATENCION: EL BRAZO SE MUEVE AL LANZAR ESTE ARCHIVO. Despeja el area de
trabajo y ten a mano el paro de emergencia.

Uso:
    ros2 launch ulite6_arm_bringup ulite6_real_move_to_p0.launch.py
    ros2 launch ulite6_arm_bringup ulite6_real_move_to_p0.launch.py \
        robot_ip:=192.168.1.163 transition_time:=5.0
"""

import ast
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

    p0_joints_deg = LaunchConfiguration('p0_joints_deg').perform(context)
    transition_time = float(LaunchConfiguration('transition_time').perform(context))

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

    move_node = Node(
        package='ulite6_arm_bringup',
        executable='ulite6_move_to_p0.py',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': False,
            'p0_joints_deg': [float(v) for v in ast.literal_eval(p0_joints_deg)],
            'transition_time': transition_time,
        }],
    )

    return [real_robot_launch, move_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.163'),
        DeclareLaunchArgument('add_gripper', default_value='true'),
        DeclareLaunchArgument('show_rviz', default_value='true'),
        DeclareLaunchArgument('p0_joints_deg', default_value='[0, 0, 5, 0, -85, 0]',
                              description='Angulos articulares de p0 (grados), joint1..joint6'),
        DeclareLaunchArgument('transition_time', default_value='5.0',
                              description='Duracion del movimiento actual -> p0 (s)'),
        OpaqueFunction(function=launch_setup),
    ])
