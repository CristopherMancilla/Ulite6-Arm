#!/usr/bin/env python3
"""Recorre el perimetro del cuadrado de trabajo (p1..p4) en el UFactory
Lite 6 REAL, para verificar fisicamente sus 4 esquinas enseñadas antes de
correr un trabajo de dibujo.

ATENCION: EL BRAZO SE MUEVE AL LANZAR ESTE ARCHIVO. Despeja el area de
trabajo y ten a mano el paro de emergencia.

Los vertices por defecto estan en ulite6_verify_work_square.py (formato
UFactory: mm y grados respecto a la base). Para re-enseñarlos, actualiza
esos parametros o el archivo.

Uso:
    ros2 launch ulite6_arm_bringup ulite6_real_verify_work_square.launch.py
    ros2 launch ulite6_arm_bringup ulite6_real_verify_work_square.launch.py \
        robot_ip:=192.168.1.163 cartesian_speed:=0.02 work_square_z_mm:=85.0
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

    cartesian_speed = float(LaunchConfiguration('cartesian_speed').perform(context))
    transition_time = float(LaunchConfiguration('transition_time').perform(context))
    work_square_z_mm = float(LaunchConfiguration('work_square_z_mm').perform(context))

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

    verify_node = Node(
        package='ulite6_arm_bringup',
        executable='ulite6_verify_work_square.py',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': False,
            'cartesian_speed': cartesian_speed,
            'transition_time': transition_time,
            'work_square_z_mm': work_square_z_mm,
        }],
    )

    return [real_robot_launch, verify_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.163'),
        DeclareLaunchArgument('add_gripper', default_value='true'),
        DeclareLaunchArgument('show_rviz', default_value='true'),
        DeclareLaunchArgument('cartesian_speed', default_value='0.02',
                              description='Velocidad cartesiana a lo largo del perimetro (m/s)'),
        DeclareLaunchArgument('transition_time', default_value='5.0',
                              description='Duracion del movimiento actual -> p1 (s)'),
        DeclareLaunchArgument('work_square_z_mm', default_value='85.0',
                              description='Altura Z (mm) aplicada a las 4 esquinas p1..p4'),
        OpaqueFunction(function=launch_setup),
    ])
