#!/usr/bin/env python3
"""Ejecuta en SIMULACION (Gazebo) un trabajo de dibujo generado por el
backend web (robot_service_web_page/backend/jobs/job_<cliente>_<id>.json),
para verificar el trazo (forma, orientacion, alcanzabilidad) antes de
correrlo sobre el robot real con ulite6_real_run_trajectory.launch.py.

Reutiliza el mismo nodo `ulite6_run_trajectory.py` que el robot real: el
nodo solo depende de robot_description, /joint_states y del action server
`/ulite6_traj_controller/follow_joint_trajectory`, sin importar si estos los
sirve el driver del robot fisico o el `ros2_control` de Gazebo. Aqui se
levanta la simulacion sobre la mesa (`ulite6_table_gazebo.launch.py`, la
misma que usa `draw_test.py`) en vez del driver real.

Uso:
    ros2 launch ulite6_arm_bringup ulite6_sim_run_trajectory.launch.py \
        trajectory_file:=/home/cristopher-mancilla/robot_service_web_page/backend/jobs/job_juan_perez_1786589112.json
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    trajectory_file = LaunchConfiguration('trajectory_file')
    canvas_z_mm = LaunchConfiguration('canvas_z_mm')
    canvas_margin_mm = LaunchConfiguration('canvas_margin_mm')
    draw_offset = LaunchConfiguration('draw_offset')
    hover_offset = LaunchConfiguration('hover_offset')
    cartesian_speed = LaunchConfiguration('cartesian_speed')
    travel_speed = LaunchConfiguration('travel_speed')
    transition_time = LaunchConfiguration('transition_time')
    settle_pause = LaunchConfiguration('settle_pause')
    max_step = LaunchConfiguration('max_step')

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ulite6_arm_gazebo'), 'launch', 'ulite6_table_gazebo.launch.py'])),
        launch_arguments={
            'add_gripper': 'true',
        }.items(),
    )

    # el nodo espera por si mismo a robot_description, joint_states y al
    # action server del controlador antes de planificar (mismo patron que
    # draw_test.py / ulite6_run_trajectory.py sobre el robot real)
    run_node = Node(
        package='ulite6_arm_bringup',
        executable='ulite6_run_trajectory.py',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': True,
            'trajectory_file': trajectory_file,
            'canvas_z_mm': canvas_z_mm,
            'canvas_margin_mm': canvas_margin_mm,
            'draw_offset': draw_offset,
            'hover_offset': hover_offset,
            'cartesian_speed': cartesian_speed,
            'travel_speed': travel_speed,
            'transition_time': transition_time,
            'settle_pause': settle_pause,
            'max_step': max_step,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('trajectory_file', default_value='',
                              description='Ruta absoluta al job_<cliente>_<id>.json generado por el backend'),
        DeclareLaunchArgument('canvas_z_mm', default_value='83.0',
                              description='Altura Z (mm) de contacto del efector final sobre el lienzo, aplicada a las 4 esquinas enseñadas'),
        DeclareLaunchArgument('canvas_margin_mm', default_value='20.0',
                              description='Cuanto puede el trazo sobrepasar el cuadrilatero enseñado (mm, por lado); minimo 20.0'),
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
        gazebo_launch,
        run_node,
    ])
