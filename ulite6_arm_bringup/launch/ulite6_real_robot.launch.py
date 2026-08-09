#!/usr/bin/env python3
"""Levanta el UFactory Lite 6 REAL: robot_state_publisher + driver
(xArm Python SDK) y opcionalmente RViz.

ATENCION: este launch se conecta al robot fisico. El brazo NO se mueve al
lanzar, pero cualquier trayectoria enviada a
/ulite6_traj_controller/follow_joint_trajectory movera el hardware.

Uso:
    ros2 launch ulite6_arm_bringup ulite6_real_robot.launch.py
    ros2 launch ulite6_arm_bringup ulite6_real_robot.launch.py robot_ip:=192.168.1.163 show_rviz:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    robot_ip = LaunchConfiguration('robot_ip', default='192.168.1.163')
    add_gripper = LaunchConfiguration('add_gripper', default=True)
    show_rviz = LaunchConfiguration('show_rviz', default=True)

    bringup_share = get_package_share_directory('ulite6_arm_bringup')
    description_share = get_package_share_directory('ulite6_arm_description')

    # robot_state_publisher con el mismo URDF que la simulacion
    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            description_share, 'launch', 'robot_description.launch.py')),
        launch_arguments={
            'add_gripper': add_gripper,
            'robot_ip': robot_ip,
        }.items(),
    )

    driver_node = Node(
        package='ulite6_arm_bringup',
        executable='ulite6_real_driver.py',
        output='screen',
        emulate_tty=True,
        parameters=[
            os.path.join(bringup_share, 'config', 'ulite6_real_driver.yaml'),
            {
                'robot_ip': robot_ip,
                'add_gripper': add_gripper,
            },
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', os.path.join(description_share, 'rviz', 'display.rviz')],
        condition=IfCondition(show_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.163',
                              description='IP del controlador del Lite 6'),
        DeclareLaunchArgument('add_gripper', default_value='true',
                              description='Incluir el gripper Lite en URDF y driver'),
        DeclareLaunchArgument('show_rviz', default_value='true',
                              description='Abrir RViz con el modelo del robot'),
        robot_description_launch,
        driver_node,
        rviz_node,
    ])
