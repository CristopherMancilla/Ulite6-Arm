#!/usr/bin/env python3
"""Ejecuta sobre el UFactory Lite 6 REAL un trabajo de dibujo generado por
el backend web (robot_service_web_page/backend/jobs/job_<id>.json), sobre
el lienzo real delimitado por los 4 vertices enseñados en el robot
(canvas_p_min_min .. canvas_p_max_min, mm y grados, ver
scripts/ulite6_run_trajectory.py).

ATENCION: EL BRAZO SE MUEVE AL LANZAR ESTE ARCHIVO. Despeja el area de
trabajo y ten a mano el paro de emergencia.

Uso:
    ros2 launch ulite6_arm_bringup ulite6_real_run_trajectory.launch.py \
        trajectory_file:=/home/cristopher-mancilla/robot_service_web_page/backend/jobs/job_1786589112.json
    ros2 launch ulite6_arm_bringup ulite6_real_run_trajectory.launch.py \
        trajectory_file:=/ruta/al/job.json robot_ip:=192.168.1.163 cartesian_speed:=0.015
    ros2 launch ulite6_arm_bringup ulite6_real_run_trajectory.launch.py \
        trajectory_file:=/ruta/al/job.json canvas_z_mm:=83.5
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

    trajectory_file = LaunchConfiguration('trajectory_file')
    canvas_z_mm = float(LaunchConfiguration('canvas_z_mm').perform(context))
    draw_offset = float(LaunchConfiguration('draw_offset').perform(context))
    hover_offset = float(LaunchConfiguration('hover_offset').perform(context))
    cartesian_speed = float(LaunchConfiguration('cartesian_speed').perform(context))
    travel_speed = float(LaunchConfiguration('travel_speed').perform(context))
    transition_time = float(LaunchConfiguration('transition_time').perform(context))
    settle_pause = float(LaunchConfiguration('settle_pause').perform(context))
    max_step = float(LaunchConfiguration('max_step').perform(context))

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

    run_node = Node(
        package='ulite6_arm_bringup',
        executable='ulite6_run_trajectory.py',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': False,
            'trajectory_file': trajectory_file,
            'canvas_z_mm': canvas_z_mm,
            'draw_offset': draw_offset,
            'hover_offset': hover_offset,
            'cartesian_speed': cartesian_speed,
            'travel_speed': travel_speed,
            'transition_time': transition_time,
            'settle_pause': settle_pause,
            'max_step': max_step,
        }],
    )

    return [real_robot_launch, run_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.163'),
        DeclareLaunchArgument('add_gripper', default_value='true'),
        DeclareLaunchArgument('show_rviz', default_value='true'),
        DeclareLaunchArgument('trajectory_file', default_value='',
                              description='Ruta absoluta al job_<id>.json generado por el backend'),
        DeclareLaunchArgument('canvas_z_mm', default_value='83.0',
                              description='Altura Z (mm) de contacto del efector final sobre el lienzo, aplicada a las 4 esquinas enseñadas'),
        DeclareLaunchArgument('draw_offset', default_value='0.0',
                              description='Altura del TCP sobre el lienzo al trazar (m); el lienzo enseñado ya es la altura de contacto'),
        DeclareLaunchArgument('hover_offset', default_value='0.06',
                              description='Altura de aproximacion sobre el lienzo (m)'),
        DeclareLaunchArgument('cartesian_speed', default_value='0.02',
                              description='Velocidad cartesiana del trazo (m/s)'),
        DeclareLaunchArgument('travel_speed', default_value='0.05',
                              description='Velocidad en vacio entre contornos (m/s)'),
        DeclareLaunchArgument('transition_time', default_value='4.0',
                              description='Duracion de los movimientos hacia/desde la posicion actual (s)'),
        DeclareLaunchArgument('settle_pause', default_value='0.2',
                              description='Pausa al bajar/subir el TCP en cada contorno (s)'),
        DeclareLaunchArgument('max_step', default_value='0.01',
                              description='Subdivision maxima del trazo (m)'),
        OpaqueFunction(function=launch_setup),
    ])
