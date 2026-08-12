#!/usr/bin/env python3
"""Driver ROS 2 para el UFactory Lite 6 real usando el xArm Python SDK.

Expone la misma interfaz que la simulacion en Gazebo para que los nodos
existentes (por ejemplo draw_test.py) funcionen sin cambios:

  * publica /joint_states con las posiciones reales del brazo,
  * action server FollowJointTrajectory en
      /ulite6_traj_controller/follow_joint_trajectory
    que ejecuta la trayectoria en modo servo (mode 1) a `servo_rate` Hz,
    interpolando con splines cubicas de Hermite (posiciones + velocidades),
  * action server FollowJointTrajectory en
      /ulite6_gripper_traj_controller/follow_joint_trajectory
    que mapea la posicion final de finger_joint1 a abrir/cerrar el
    gripper Lite (el hardware real solo soporta abrir/cerrar).

Si el primer punto de la trayectoria tiene time_from_start > 0 se antepone
un punto virtual con la posicion actual (igual que hace el
joint_trajectory_controller), de modo que el brazo llega suavemente al
primer waypoint. Si el primer punto esta en t=0 y lejos de la posicion
actual, se hace primero un movimiento planificado (mode 0) hasta ese punto.

Uso:
    ros2 launch ulite6_arm_bringup ulite6_real_robot.launch.py robot_ip:=192.168.1.163
"""

import math
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from xarm.wrapper import XArmAPI


ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
GRIPPER_JOINTS = ['finger_joint1', 'finger_joint2']
GRIPPER_CLOSED_POS = 0.0089  # carrera de finger_joint1 en el URDF [m]


def _hermite(p0, v0, p1, v1, h, s):
    """Interpolacion cubica de Hermite en s = [0, 1] sobre un tramo de
    duracion h (la misma spline que usa el joint_trajectory_controller
    cuando el punto trae posiciones y velocidades)."""
    s2 = s * s
    s3 = s2 * s
    h00 = 2.0 * s3 - 3.0 * s2 + 1.0
    h10 = s3 - 2.0 * s2 + s
    h01 = -2.0 * s3 + 3.0 * s2
    h11 = s3 - s2
    return h00 * p0 + h10 * h * v0 + h01 * p1 + h11 * h * v1


class TrajectoryInterpolator:
    """Evalua una JointTrajectory (ya reordenada a ARM_JOINTS) en un
    tiempo t cualquiera."""

    def __init__(self, times, positions, velocities):
        self.times = times
        self.positions = positions
        self.velocities = velocities
        self.duration = times[-1]

    def sample(self, t):
        if t <= self.times[0]:
            return list(self.positions[0])
        if t >= self.duration:
            return list(self.positions[-1])
        # busqueda lineal desde el ultimo indice usado seria mas rapida,
        # pero con <1000 puntos a 100 Hz la biseccion simple basta
        lo, hi = 0, len(self.times) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if self.times[mid] <= t:
                lo = mid
            else:
                hi = mid
        h = self.times[hi] - self.times[lo]
        if h <= 1e-9:
            return list(self.positions[hi])
        s = (t - self.times[lo]) / h
        return [
            _hermite(self.positions[lo][i], self.velocities[lo][i],
                     self.positions[hi][i], self.velocities[hi][i], h, s)
            for i in range(len(ARM_JOINTS))
        ]


class ULite6RealDriver(Node):

    def __init__(self):
        super().__init__('ulite6_real_driver')

        self.declare_parameter('robot_ip', '192.168.1.163')
        self.declare_parameter('add_gripper', True)
        self.declare_parameter('joint_state_rate', 50.0)      # Hz
        self.declare_parameter('servo_rate', 100.0)           # Hz (modo servo)
        # velocidad del movimiento planificado inicial hacia el primer punto
        self.declare_parameter('initial_move_speed', 0.35)    # rad/s
        # si el primer punto (en t=0) esta mas lejos que esto, pre-mover
        self.declare_parameter('start_tolerance', 0.05)       # rad
        # salto maximo permitido entre dos comandos servo consecutivos;
        # si la trayectoria pide mas, se aborta por seguridad
        self.declare_parameter('max_joint_step', 0.05)        # rad por tick
        self.declare_parameter('gripper_close_threshold', GRIPPER_CLOSED_POS / 2.0)
        self.declare_parameter('gripper_action_time', 1.5)    # s

        ip = self.get_parameter('robot_ip').value
        self.add_gripper = bool(self.get_parameter('add_gripper').value)

        self.get_logger().info('Conectando con el Lite 6 en {} ...'.format(ip))
        self.arm = XArmAPI(ip, is_radian=True, do_not_open=True)
        self._connect_and_setup()

        self._busy_lock = threading.Lock()
        self._gripper_pos = 0.0  # estimado (el gripper Lite no reporta estado)

        cb_group = ReentrantCallbackGroup()

        self._joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        rate = self.get_parameter('joint_state_rate').value
        self.create_timer(1.0 / rate, self._publish_joint_states,
                          callback_group=cb_group)

        self._traj_server = ActionServer(
            self, FollowJointTrajectory,
            '/ulite6_traj_controller/follow_joint_trajectory',
            execute_callback=self._execute_trajectory,
            goal_callback=self._goal_cb,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=cb_group)

        if self.add_gripper:
            self._gripper_server = ActionServer(
                self, FollowJointTrajectory,
                '/ulite6_gripper_traj_controller/follow_joint_trajectory',
                execute_callback=self._execute_gripper,
                goal_callback=lambda _: GoalResponse.ACCEPT,
                cancel_callback=lambda _: CancelResponse.ACCEPT,
                callback_group=cb_group)

        self.get_logger().info('Driver listo: /joint_states + FollowJointTrajectory')

    # ------------------------------------------------------------------
    # conexion / estado del hardware
    def _connect_and_setup(self):
        while rclpy.ok() and not self.arm.connected:
            code = self.arm.connect()
            if self.arm.connected:
                break
            self.get_logger().warn(
                'No se pudo conectar ({}); reintento en 2 s...'.format(code))
            time.sleep(2.0)
        if not self.arm.connected:
            raise RuntimeError('Sin conexion con el robot')

        try:
            code, ew = self.arm.get_err_warn_code()
            if code == 0 and (ew[0] or ew[1]):
                self.get_logger().warn(
                    'El controlador tenia error C{} / aviso W{}; se limpia. '
                    '(consulta el significado en el manual de UFactory)'.format(ew[0], ew[1]))
        except Exception:
            pass
        self.arm.clean_warn()
        self.arm.clean_error()
        self.arm.motion_enable(enable=True)
        self.arm.set_mode(0)
        self.arm.set_state(0)
        time.sleep(0.2)
        self.get_logger().info(
            'Conectado. estado={} error={}'.format(self.arm.state, self.arm.error_code))

    def _hardware_ok(self):
        # estado 4 = parada por error, 5 = stop (requiere set_state(0))
        return (self.arm.connected and self.arm.error_code == 0
                and self.arm.state not in (4, 5))

    def _controller_error_detail(self):
        """Codigo de error real del controlador para los mensajes de aborto."""
        try:
            code, ew = self.arm.get_err_warn_code()
            if code == 0 and ew[0]:
                return ' [error del controlador C{}]'.format(ew[0])
        except Exception:
            pass
        return ''

    def _recover_position_mode(self):
        """Vuelve al modo posicion tras ejecutar (o abortar) en modo servo."""
        try:
            self.arm.set_mode(0)
            self.arm.set_state(0)
        except Exception as exc:
            self.get_logger().error('Fallo al restaurar mode 0: {}'.format(exc))

    def _current_angles(self):
        code, angles = self.arm.get_servo_angle(is_radian=True)
        if code != 0:
            raise RuntimeError('get_servo_angle fallo con codigo {}'.format(code))
        return list(angles[:len(ARM_JOINTS)])

    # ------------------------------------------------------------------
    # joint_states
    def _publish_joint_states(self):
        if not self.arm.connected:
            return
        angles = self.arm.angles  # actualizado por el stream de reporte
        if not angles or len(angles) < len(ARM_JOINTS):
            return
        names = list(ARM_JOINTS)
        positions = [float(a) for a in angles[:len(ARM_JOINTS)]]
        try:
            speeds = self.arm.realtime_joint_speeds
            velocities = [float(v) for v in speeds[:len(ARM_JOINTS)]]
        except Exception:
            velocities = []
        if self.add_gripper:
            names += GRIPPER_JOINTS
            positions += [self._gripper_pos, self._gripper_pos]
            if velocities:
                velocities += [0.0, 0.0]
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = names
        msg.position = positions
        msg.velocity = velocities
        self._joint_pub.publish(msg)

    # ------------------------------------------------------------------
    # brazo: FollowJointTrajectory
    def _goal_cb(self, _goal_request):
        if self._busy_lock.locked():
            self.get_logger().warn('Trayectoria rechazada: ya hay una en ejecucion')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _reorder(self, goal):
        """Devuelve (times, positions, velocities) en el orden de ARM_JOINTS."""
        names = list(goal.trajectory.joint_names)
        if sorted(names) != sorted(ARM_JOINTS):
            return None
        idx = [names.index(j) for j in ARM_JOINTS]
        times, positions, velocities = [], [], []
        for pt in goal.trajectory.points:
            t = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            times.append(t)
            positions.append([pt.positions[i] for i in idx])
            if len(pt.velocities) == len(names):
                velocities.append([pt.velocities[i] for i in idx])
            else:
                velocities.append(None)
        # velocidades faltantes: diferencias finitas (cero en los extremos)
        n = len(times)
        for k in range(n):
            if velocities[k] is None:
                if k == 0 or k == n - 1:
                    velocities[k] = [0.0] * len(ARM_JOINTS)
                else:
                    dt = times[k + 1] - times[k - 1]
                    velocities[k] = [
                        (positions[k + 1][i] - positions[k - 1][i]) / dt
                        for i in range(len(ARM_JOINTS))]
        return times, positions, velocities

    def _execute_trajectory(self, goal_handle):
        result = FollowJointTrajectory.Result()
        with self._busy_lock:
            try:
                return self._run_trajectory(goal_handle, result)
            except Exception as exc:
                self.get_logger().error('Error ejecutando trayectoria: {}'.format(exc))
                self._recover_position_mode()
                goal_handle.abort()
                result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                result.error_string = str(exc)
                return result

    def _run_trajectory(self, goal_handle, result):
        goal = goal_handle.request
        reordered = self._reorder(goal)
        if reordered is None or not goal.trajectory.points:
            goal_handle.abort()
            result.error_code = FollowJointTrajectory.Result.INVALID_JOINTS
            result.error_string = 'joints esperados: {}'.format(ARM_JOINTS)
            return result
        times, positions, velocities = reordered

        if not self._hardware_ok():
            self.arm.clean_warn()
            self.arm.clean_error()
            self.arm.motion_enable(enable=True)
            self.arm.set_mode(0)
            self.arm.set_state(0)
            time.sleep(0.2)
            if not self._hardware_ok():
                goal_handle.abort()
                result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                result.error_string = 'robot en error {} / estado {}'.format(
                    self.arm.error_code, self.arm.state)
                return result

        current = self._current_angles()
        first_dist = max(abs(current[i] - positions[0][i])
                         for i in range(len(ARM_JOINTS)))
        if times[0] <= 1e-6:
            # primer punto en t=0: si esta lejos, pre-mover planificado
            if first_dist > self.get_parameter('start_tolerance').value:
                speed = self.get_parameter('initial_move_speed').value
                self.get_logger().info(
                    'Pre-movimiento planificado al primer punto ({:.3f} rad)'.format(first_dist))
                code = self.arm.set_servo_angle(
                    angle=positions[0], speed=speed, is_radian=True, wait=True)
                if code != 0:
                    raise RuntimeError('set_servo_angle fallo con codigo {}'.format(code))
        else:
            # igual que el JTC: interpolar desde la posicion actual
            times = [0.0] + times
            positions = [current] + positions
            velocities = [[0.0] * len(ARM_JOINTS)] + velocities

        interp = TrajectoryInterpolator(times, positions, velocities)
        servo_rate = self.get_parameter('servo_rate').value
        max_step = self.get_parameter('max_joint_step').value
        period = 1.0 / servo_rate

        self.get_logger().info(
            'Ejecutando trayectoria: {} puntos, {:.1f} s, modo servo a {:.0f} Hz'.format(
                len(goal.trajectory.points), interp.duration, servo_rate))

        self.arm.set_mode(1)
        self.arm.set_state(0)
        time.sleep(0.1)

        feedback = FollowJointTrajectory.Feedback()
        feedback.joint_names = list(ARM_JOINTS)
        last_cmd = self._current_angles()
        t0 = time.monotonic()
        next_fb = 0.0
        aborted_reason = None
        while True:
            t = time.monotonic() - t0
            if goal_handle.is_cancel_requested:
                aborted_reason = 'cancelada por el cliente'
                break
            if not self._hardware_ok():
                aborted_reason = 'error del robot: codigo {} estado {}{}'.format(
                    self.arm.error_code, self.arm.state, self._controller_error_detail())
                break
            q = interp.sample(min(t, interp.duration))
            step = max(abs(q[i] - last_cmd[i]) for i in range(len(ARM_JOINTS)))
            if step > max_step:
                aborted_reason = ('salto de {:.3f} rad en un tick (> max_joint_step); '
                                  'trayectoria demasiado rapida'.format(step))
                break
            code = self.arm.set_servo_angle_j(angles=q, is_radian=True)
            if code != 0:
                aborted_reason = 'set_servo_angle_j fallo con codigo {}{}'.format(
                    code, self._controller_error_detail())
                break
            last_cmd = q
            if t >= next_fb:
                next_fb = t + 0.2
                feedback.desired.positions = list(q)
                actual = self.arm.angles
                feedback.actual.positions = [float(a) for a in actual[:len(ARM_JOINTS)]]
                goal_handle.publish_feedback(feedback)
            if t >= interp.duration:
                break
            # mantener la cadencia del modo servo
            sleep_t = (t0 + (math.floor(t / period) + 1) * period) - time.monotonic()
            if sleep_t > 0:
                time.sleep(sleep_t)

        self._recover_position_mode()

        if aborted_reason is not None:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info('Trayectoria cancelada; brazo detenido')
            else:
                goal_handle.abort()
                self.get_logger().error('Trayectoria abortada: {}'.format(aborted_reason))
            result.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
            result.error_string = aborted_reason or ''
            return result

        goal_handle.succeed()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        self.get_logger().info('Trayectoria completada')
        return result

    # ------------------------------------------------------------------
    # gripper Lite: solo abre/cierra
    def _execute_gripper(self, goal_handle):
        result = FollowJointTrajectory.Result()
        goal = goal_handle.request
        names = list(goal.trajectory.joint_names)
        if 'finger_joint1' not in names or not goal.trajectory.points:
            goal_handle.abort()
            result.error_code = FollowJointTrajectory.Result.INVALID_JOINTS
            result.error_string = 'se esperaba finger_joint1'
            return result
        target = goal.trajectory.points[-1].positions[names.index('finger_joint1')]
        close = target >= self.get_parameter('gripper_close_threshold').value
        self.get_logger().info('Gripper: {}'.format('cerrar' if close else 'abrir'))
        if close:
            self.arm.close_lite6_gripper()
        else:
            self.arm.open_lite6_gripper()
        time.sleep(self.get_parameter('gripper_action_time').value)
        # detener el actuador para que no quede energizado
        self.arm.stop_lite6_gripper()
        self._gripper_pos = GRIPPER_CLOSED_POS if close else 0.0
        goal_handle.succeed()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        return result

    # ------------------------------------------------------------------
    def shutdown(self):
        try:
            if self.arm.connected:
                self._recover_position_mode()
                self.arm.disconnect()
        except Exception:
            pass


def main():
    rclpy.init()
    node = ULite6RealDriver()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()


if __name__ == '__main__':
    main()
