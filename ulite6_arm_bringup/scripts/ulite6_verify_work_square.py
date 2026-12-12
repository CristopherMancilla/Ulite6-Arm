#!/usr/bin/env python3
"""Recorre el perimetro del cuadrado de trabajo (lienzo) en el UFactory
Lite 6 REAL, para verificar fisicamente sus 4 esquinas enseñadas antes de
correr un trabajo de dibujo.

Secuencia: posicion actual -> p1 -> p2 -> p3 -> p4 -> p1 (cierra el
cuadrado), con parada breve en cada esquina, interpolando posicion y
orientacion en linea recta a lo largo de cada lado (cada vertice conserva
su altura y orientacion enseñadas).

Las poses p1..p4 son parametros en el formato de UFactory Studio:
[x, y, z, roll, pitch, yaw] en milimetros y grados, respecto a la base del
robot.

Calcula la cinematica inversa con PyKDL sobre el robot_description
(cadena link_base -> tip_link) y envia una unica trayectoria
FollowJointTrajectory (splines cubicas) al ulite6_traj_controller, igual
que draw_canvas_square.py / ulite6_run_trajectory.py.

ATENCION: EL BRAZO SE MUEVE AL LANZAR ESTE ARCHIVO. Despeja el area de
trabajo y ten a mano el paro de emergencia.

Uso (con el driver del robot real ya lanzado o via el launch):
    ros2 launch ulite6_arm_bringup ulite6_real_verify_work_square.launch.py
"""

import math

import PyKDL as kdl
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from urdf_parser_py import urdf as urdf_parser


ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']

# esquinas del cuadrado de trabajo enseñadas en el robot (mm y grados,
# frame base; mismo lienzo que CANVAS_*_DEFAULT en ulite6_run_trajectory.py
# / P1_DEFAULT..P4_DEFAULT en draw_canvas_square.py). La altura Z por
# defecto (WORK_SQUARE_Z_MM_DEFAULT) es un poco mayor a la altura de
# contacto real del lienzo (83 mm) para verificar el cuadrado sin marcar el
# papel; se puede ajustar con el parametro 'work_square_z_mm', que
# sobreescribe la Z de las 4 esquinas.
WORK_SQUARE_Z_MM_DEFAULT = 85.0
P1_DEFAULT = [282.5, 146.2, WORK_SQUARE_Z_MM_DEFAULT, -104.8, -87.7, -73.2]
P2_DEFAULT = [282.5, -128.1, WORK_SQUARE_Z_MM_DEFAULT, -104.8, -87.7, -73.2]
P3_DEFAULT = [516.7, -128.1, WORK_SQUARE_Z_MM_DEFAULT, -104.8, -87.7, -73.2]
P4_DEFAULT = [516.7, 146.2, WORK_SQUARE_Z_MM_DEFAULT, -104.8, -87.7, -73.2]


def _urdf_origin_to_kdl_frame(origin):
    xyz = origin.xyz if origin is not None and origin.xyz is not None else [0.0, 0.0, 0.0]
    rpy = origin.rpy if origin is not None and origin.rpy is not None else [0.0, 0.0, 0.0]
    return kdl.Frame(kdl.Rotation.RPY(*rpy), kdl.Vector(*xyz))


def build_kdl_chain(robot, base_link, tip_link):
    """Cadena KDL base->tip a partir del URDF (misma conversion que
    kdl_parser)."""
    path = []
    link = tip_link
    while link != base_link:
        if link not in robot.parent_map:
            raise ValueError('No hay camino de {} a {}'.format(tip_link, base_link))
        joint_name, parent = robot.parent_map[link]
        path.append((robot.joint_map[joint_name], link))
        link = parent
    path.reverse()

    chain = kdl.Chain()
    for joint, child_link in path:
        frame = _urdf_origin_to_kdl_frame(joint.origin)
        if joint.type in ('revolute', 'continuous'):
            axis = kdl.Vector(*joint.axis)
            kdl_joint = kdl.Joint(joint.name, frame.p, frame.M * axis, kdl.Joint.RotAxis)
        elif joint.type == 'prismatic':
            axis = kdl.Vector(*joint.axis)
            kdl_joint = kdl.Joint(joint.name, frame.p, frame.M * axis, kdl.Joint.TransAxis)
        else:
            kdl_joint = kdl.Joint(joint.name, kdl.Joint.Fixed)
        chain.addSegment(kdl.Segment(child_link, kdl_joint, frame))
    return chain


def joint_limits(robot, joint_names):
    lower, upper = [], []
    for name in joint_names:
        jnt = robot.joint_map[name]
        if jnt.type == 'continuous' or jnt.limit is None:
            lower.append(-2.0 * math.pi)
            upper.append(2.0 * math.pi)
        else:
            lower.append(jnt.limit.lower)
            upper.append(jnt.limit.upper)
    return lower, upper


def pose_mm_deg_to_frame(pose):
    """[x, y, z, roll, pitch, yaw] en mm/grados -> kdl.Frame en m/rad."""
    x, y, z, roll, pitch, yaw = pose
    return kdl.Frame(
        kdl.Rotation.RPY(math.radians(roll), math.radians(pitch), math.radians(yaw)),
        kdl.Vector(x / 1000.0, y / 1000.0, z / 1000.0))


def interpolate_segment(f0, f1, max_step=0.02):
    """Frames intermedios de f0 a f1 (excluye f0, incluye f1): posicion
    lineal y orientacion por eje-angulo, con pasos de ~max_step metros."""
    dist = (f1.p - f0.p).Norm()
    steps = max(1, int(math.ceil(dist / max_step)))
    rel = f0.M.Inverse() * f1.M
    angle, axis = rel.GetRotAngle()
    frames = []
    for k in range(1, steps + 1):
        t = k / steps
        p = f0.p + (f1.p - f0.p) * t
        m = f0.M * kdl.Rotation.Rot(axis, angle * t) if abs(angle) > 1e-9 else f1.M
        frames.append(kdl.Frame(m, p))
    return frames


class WorkSquareVerifier(Node):

    def __init__(self):
        super().__init__('ulite6_verify_work_square')

        self.declare_parameter('p1', P1_DEFAULT)
        self.declare_parameter('p2', P2_DEFAULT)
        self.declare_parameter('p3', P3_DEFAULT)
        self.declare_parameter('p4', P4_DEFAULT)
        # altura Z (mm) aplicada a las 4 esquinas, sobreescribiendo la Z de
        # p1..p4 -- para ajustar la altura de verificacion sin tener que
        # repetirla en cada punto
        self.declare_parameter('work_square_z_mm', WORK_SQUARE_Z_MM_DEFAULT)
        self.declare_parameter('cartesian_speed', 0.02)   # m/s a lo largo del perimetro
        self.declare_parameter('transition_time', 5.0)    # s: actual -> p1
        self.declare_parameter('corner_pause', 0.3)        # s de parada en esquinas
        self.declare_parameter('tip_link', 'link_tcp')

        self.urdf_xml = None
        self.joint_state = None

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'robot_description', self._on_urdf, qos)
        self.create_subscription(JointState, 'joint_states', self._on_joints, 10)

        self._client = ActionClient(
            self, FollowJointTrajectory, '/ulite6_traj_controller/follow_joint_trajectory')

        self._timer = self.create_timer(1.0, self._try_start)
        self._started = False

    def _on_urdf(self, msg):
        self.urdf_xml = msg.data

    def _on_joints(self, msg):
        self.joint_state = msg

    def _try_start(self):
        if self._started:
            return
        if self.urdf_xml is None:
            self.get_logger().info('Esperando robot_description...')
            return
        if self.joint_state is None:
            self.get_logger().info('Esperando joint_states...')
            return
        if not self._client.server_is_ready():
            self.get_logger().info('Esperando al controlador de trayectorias...')
            return
        self._started = True
        self._timer.cancel()
        try:
            self._plan_and_send()
        except Exception as exc:
            self.get_logger().error('Fallo al planificar: {}'.format(exc))
            raise

    # ------------------------------------------------------------------
    def _plan_and_send(self):
        robot = urdf_parser.Robot.from_xml_string(self.urdf_xml)
        tip = self.get_parameter('tip_link').value
        if tip not in robot.link_map:
            self.get_logger().warn('{} no existe, uso link_eef'.format(tip))
            tip = 'link_eef'
        chain = build_kdl_chain(robot, 'link_base', tip)
        n = chain.getNrOfJoints()
        assert n == 6, 'la cadena deberia tener 6 joints moviles, tiene {}'.format(n)

        lower, upper = joint_limits(robot, ARM_JOINTS)
        fk = kdl.ChainFkSolverPos_recursive(chain)
        ik = kdl.ChainIkSolverPos_LMA(chain, eps=1e-6, maxiter=1000)

        z_mm = self.get_parameter('work_square_z_mm').value
        corners = []
        for name in ('p1', 'p2', 'p3', 'p4'):
            pose = list(self.get_parameter(name).value)
            pose[2] = z_mm
            corners.append(pose_mm_deg_to_frame(pose))
        corners.append(corners[0])  # cerrar el cuadrado en p1

        # secuencia de frames con sus banderas de parada: p1 -> lados
        # interpolados (parada en cada esquina) -> p1
        frames = [corners[0]]
        stops = {0}
        for a, b in zip(corners[:-1], corners[1:]):
            seg = interpolate_segment(a, b)
            frames.extend(seg)
            stops.add(len(frames) - 1)  # esquina (o cierre en p1)

        # IK secuencial con la solucion anterior como semilla
        name_to_pos = dict(zip(self.joint_state.name, self.joint_state.position))
        current = [name_to_pos.get(jn, 0.0) for jn in ARM_JOINTS]
        nominal_seeds = [
            current,
            [0.0, 0.6, 1.2, 0.0, 0.6, 0.0],
            [0.0, 0.3, 0.8, 0.0, 1.0, 0.0],
            [math.pi / 4, 0.6, 1.2, 0.0, 0.6, 0.0],
            [-math.pi / 4, 0.6, 1.2, 0.0, 0.6, 0.0],
        ]

        def solve(frame, seeds):
            for s in seeds:
                q_seed = kdl.JntArray(n)
                for i in range(n):
                    q_seed[i] = s[i]
                q_out = kdl.JntArray(n)
                if ik.CartToJnt(q_seed, frame, q_out) < 0:
                    continue
                if not all(lower[i] - 1e-6 <= q_out[i] <= upper[i] + 1e-6 for i in range(n)):
                    continue
                f_chk = kdl.Frame()
                fk.JntToCart(q_out, f_chk)
                if (f_chk.p - frame.p).Norm() > 1e-4:
                    continue
                rel = f_chk.M.Inverse() * frame.M
                if abs(kdl.Rotation.GetRotAngle(rel)[0]) > 1e-3:
                    continue
                return [q_out[i] for i in range(n)]
            return None

        solutions = []
        q_prev = None
        for idx, frame in enumerate(frames):
            seeds = ([q_prev] if q_prev is not None else []) + nominal_seeds
            q = solve(frame, seeds)
            if q is None:
                raise RuntimeError('IK sin solucion en waypoint {} ({:.3f}, {:.3f}, {:.3f})'.format(
                    idx, frame.p.x(), frame.p.y(), frame.p.z()))
            solutions.append(q)
            q_prev = q

        # tiempos: transicion larga hacia p1; el perimetro a velocidad
        # cartesiana constante con pausa breve en cada esquina
        speed = self.get_parameter('cartesian_speed').value
        trans_t = self.get_parameter('transition_time').value
        pause = self.get_parameter('corner_pause').value

        times = [trans_t]   # posicion actual -> p1 (el driver interpola)
        t = trans_t
        for k in range(1, len(frames)):
            dist = (frames[k].p - frames[k - 1].p).Norm()
            t += max(dist / speed, 0.15)
            if k in stops:
                t += pause  # asentarse en la esquina
            times.append(t)

        # velocidades por diferencias centradas, cero en las paradas
        num = len(solutions)
        velocities = []
        for k in range(num):
            if k == 0 or k == num - 1 or k in stops:
                velocities.append([0.0] * len(ARM_JOINTS))
            else:
                dt = times[k + 1] - times[k - 1]
                velocities.append([
                    (solutions[k + 1][i] - solutions[k - 1][i]) / dt
                    for i in range(len(ARM_JOINTS))])

        traj = JointTrajectory()
        traj.joint_names = ARM_JOINTS
        for q, v, tt in zip(solutions, velocities, times):
            pt = JointTrajectoryPoint()
            pt.positions = list(q)
            pt.velocities = list(v)
            pt.time_from_start = Duration(seconds=tt).to_msg()
            traj.points.append(pt)

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        self.get_logger().info(
            'Enviando trayectoria: {} puntos, duracion {:.1f} s '
            '(p1 -> p2 -> p3 -> p4 -> p1)'.format(len(traj.points), times[-1]))
        future = self._client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error('El controlador rechazo la trayectoria')
            return
        self.get_logger().info('Trayectoria aceptada, recorriendo el perimetro del cuadrado de trabajo...')
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future):
        code = future.result().result.error_code
        if code == FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().info('Perimetro verificado; el brazo quedo en p1 (Ctrl+C para salir)')
        else:
            self.get_logger().error('La trayectoria termino con error {}: {}'.format(
                code, future.result().result.error_string))


def main():
    rclpy.init()
    node = WorkSquareVerifier()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
