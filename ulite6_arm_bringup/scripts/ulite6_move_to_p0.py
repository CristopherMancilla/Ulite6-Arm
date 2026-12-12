#!/usr/bin/env python3
"""Posiciona el UFactory Lite 6 REAL en p0 (posicion inicial/home enseñada),
dada directamente en angulos articulares -- sin necesidad de IK.

ATENCION: EL BRAZO SE MUEVE AL LANZAR ESTE ARCHIVO. Despeja el area de
trabajo y ten a mano el paro de emergencia.

Uso (con el driver del robot real ya lanzado o via el launch):
    ros2 launch ulite6_arm_bringup ulite6_real_move_to_p0.launch.py
    ros2 launch ulite6_arm_bringup ulite6_real_move_to_p0.launch.py \
        p0_joints_deg:="[0, 0, 5, 0, -85, 0]" transition_time:=5.0
"""

import math

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']

# p0 enseñada en el robot -- misma que HOME_JOINTS_DEG_DEFAULT en
# ulite6_run_trajectory.py / P0_DEFAULT en draw_canvas_square.py
P0_JOINTS_DEG_DEFAULT = [0.0, 0.0, 5.0, 0.0, -85.0, 0.0]


class MoveToP0(Node):

    def __init__(self):
        super().__init__('ulite6_move_to_p0')

        self.declare_parameter('p0_joints_deg', P0_JOINTS_DEG_DEFAULT)
        self.declare_parameter('transition_time', 5.0)  # s: actual -> p0

        self.joint_state = None
        self.create_subscription(JointState, 'joint_states', self._on_joints, 10)

        self._client = ActionClient(
            self, FollowJointTrajectory, '/ulite6_traj_controller/follow_joint_trajectory')

        self._timer = self.create_timer(1.0, self._try_start)
        self._started = False

    def _on_joints(self, msg):
        self.joint_state = msg

    def _try_start(self):
        if self._started:
            return
        if self.joint_state is None:
            self.get_logger().info('Esperando joint_states...')
            return
        if not self._client.server_is_ready():
            self.get_logger().info('Esperando al controlador de trayectorias...')
            return
        self._started = True
        self._timer.cancel()
        self._plan_and_send()

    # ------------------------------------------------------------------
    def _plan_and_send(self):
        p0_deg = self.get_parameter('p0_joints_deg').value
        assert len(p0_deg) == len(ARM_JOINTS), \
            'p0_joints_deg debe tener {} valores'.format(len(ARM_JOINTS))
        p0 = [math.radians(d) for d in p0_deg]
        trans_t = self.get_parameter('transition_time').value

        traj = JointTrajectory()
        traj.joint_names = ARM_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = p0
        pt.velocities = [0.0] * len(ARM_JOINTS)
        pt.time_from_start = Duration(seconds=trans_t).to_msg()
        traj.points.append(pt)

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        self.get_logger().info(
            'Enviando trayectoria a p0 {} (duracion {:.1f} s)'.format(p0_deg, trans_t))
        future = self._client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error('El controlador rechazo la trayectoria')
            return
        self.get_logger().info('Trayectoria aceptada, moviendo el brazo a p0...')
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future):
        code = future.result().result.error_code
        if code == FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().info('Brazo posicionado en p0 (Ctrl+C para salir)')
        else:
            self.get_logger().error('La trayectoria termino con error {}: {}'.format(
                code, future.result().result.error_string))


def main():
    rclpy.init()
    node = MoveToP0()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
