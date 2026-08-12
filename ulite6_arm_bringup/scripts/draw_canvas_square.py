#!/usr/bin/env python3
"""Traza el cuadrado del lienzo REAL usando los vertices enseñados
(taught points) en el robot.

Secuencia:
  1. ir a la posicion inicial p0,
  2. trazar el cuadrado p1 -> p2 -> p3 -> p4 -> p1 (lineas rectas,
     interpolando posicion y orientacion, con parada breve en cada
     esquina),
  3. regresar a p0 al finalizar.

Las poses p0..p4 son parametros en el formato de UFactory Studio:
[x, y, z, roll, pitch, yaw] en milimetros y grados, respecto a la base
del robot. Cada vertice conserva su altura y orientacion enseñadas (el
lienzo real no es perfectamente plano ni horizontal), y a lo largo de
cada lado se interpola linealmente la posicion y por eje-angulo la
orientacion.

Calcula la cinematica inversa con PyKDL sobre el robot_description
(cadena link_base -> tip_link) y envia una unica trayectoria
FollowJointTrajectory con posiciones y velocidades (splines cubicas) al
ulite6_traj_controller, exactamente igual que draw_test.py de la
simulacion.

Uso (con el driver del robot real ya lanzado o via el launch):
    ros2 launch ulite6_arm_bringup ulite6_real_draw_canvas.launch.py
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

# vertices del lienzo enseñados en el robot (mm y grados, frame base)
P0_DEFAULT = [250.2, 0.5, 223.8, -179.9, -90, 0]      # posicion inicial con la herramienta
#P1_DEFAULT = [99.6, 131.4, 20.6, 174.5, 3.2, -4.7]
P1_DEFAULT = [283, 146.2, 78.5, -104.8, -87.7, -73.2]
#P2_DEFAULT = [363.4, 139.0, 32.1, -170.4, -9.7, 5.8]
P2_DEFAULT = [283, -128.1, 78.5, -104.8, -87.7, -73.2]
#P3_DEFAULT = [376.1, -125.8, 22.0, 176.3, -11.7, -4.0]
P3_DEFAULT = [516.7, -128.1, 78.5, -104.8, -87.7, -73.2]
#P4_DEFAULT = [106.6, -133.2, 19.3, 178.5, 1.1, -51.9]
P4_DEFAULT = [516.7, 146.2, 78.5, -104.8, -87.7, -73.2]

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


class CanvasSquareDrawer(Node):

    def __init__(self):
        super().__init__('ulite6_draw_canvas_square')

        self.declare_parameter('p0', P0_DEFAULT)
        self.declare_parameter('p1', P1_DEFAULT)
        self.declare_parameter('p2', P2_DEFAULT)
        self.declare_parameter('p3', P3_DEFAULT)
        self.declare_parameter('p4', P4_DEFAULT)
        self.declare_parameter('cartesian_speed', 0.02)   # m/s durante el trazo
        self.declare_parameter('transition_time', 5.0)    # s: actual->p0 y p0<->p1
        self.declare_parameter('corner_pause', 0.3)       # s de parada en esquinas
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

        f_p0 = pose_mm_deg_to_frame(self.get_parameter('p0').value)
        corners = [pose_mm_deg_to_frame(self.get_parameter(name).value)
                   for name in ('p1', 'p2', 'p3', 'p4')]
        corners.append(corners[0])  # cerrar el cuadrado en p1

        # secuencia de frames con sus banderas de parada:
        #   p0 -> p1 -> lados interpolados (parada en esquinas) -> p1 -> p0
        frames = [f_p0]
        stops = {0}
        frames.append(corners[0])
        stops.add(len(frames) - 1)
        for a, b in zip(corners[:-1], corners[1:]):
            seg = interpolate_segment(a, b)
            frames.extend(seg)
            stops.add(len(frames) - 1)  # esquina (o cierre en p1)
        frames.append(f_p0)
        stops.add(len(frames) - 1)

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

        # tiempos: transiciones largas hacia/desde p0 y p1; el trazo a
        # velocidad cartesiana constante con pausa breve en cada esquina
        speed = self.get_parameter('cartesian_speed').value
        trans_t = self.get_parameter('transition_time').value
        pause = self.get_parameter('corner_pause').value

        times = []
        t = trans_t          # posicion actual -> p0 (el driver interpola)
        times.append(t)
        t += trans_t         # p0 -> p1 (bajada al primer vertice)
        times.append(t)
        for k in range(2, len(frames)):
            dist = (frames[k].p - frames[k - 1].p).Norm()
            if k == len(frames) - 1:      # regreso p1 -> p0
                t += trans_t
            else:
                t += max(dist / speed, 0.15)
                if k in stops:
                    t += pause            # asentarse en la esquina
            times.append(t)
        # asentamiento final en p0
        frames.append(f_p0)
        solutions.append(solutions[-1])
        stops.add(len(frames) - 1)
        t += 2.0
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
            '(p0 -> cuadrado p1..p4 -> p0)'.format(len(traj.points), times[-1]))
        future = self._client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error('El controlador rechazo la trayectoria')
            return
        self.get_logger().info('Trayectoria aceptada, trazando el cuadrado del lienzo...')
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future):
        code = future.result().result.error_code
        if code == FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().info('Cuadrado completado; el brazo quedo en p0 (Ctrl+C para salir)')
        else:
            self.get_logger().error('La trayectoria termino con error {}: {}'.format(
                code, future.result().result.error_string))


def main():
    rclpy.init()
    node = CanvasSquareDrawer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
