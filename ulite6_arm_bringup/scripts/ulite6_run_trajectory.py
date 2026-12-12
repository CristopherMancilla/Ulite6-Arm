#!/usr/bin/env python3
"""Ejecuta sobre el UFactory Lite 6 REAL la trayectoria de dibujo generada
por el backend web (robot_service_web_page): lee un archivo JSON con
contornos 2D (x, y en cm, dentro del area de trabajo declarada en
backend/services/image_service.py -- X_MIN/X_MAX/Y_MIN/Y_MAX) y los
proyecta sobre el lienzo REAL enseñado en el robot, delimitado por 4
vertices (formato UFactory Studio, mm y grados respecto a la base):

    canvas_p_min_min -> (x=X_MIN, y=Y_MIN) del area de trabajo del backend
    canvas_p_min_max -> (x=X_MIN, y=Y_MAX)
    canvas_p_max_max -> (x=X_MAX, y=Y_MAX)
    canvas_p_max_min -> (x=X_MAX, y=Y_MIN)

Cada punto (x_cm, y_cm) del JSON se normaliza dentro de
[X_MIN,X_MAX]x[Y_MIN,Y_MAX] y se interpola bilinealmente entre esos 4
vertices (posicion; la orientacion de la herramienta se toma fija del
vertice canvas_p_min_min). Si el lienzo enseñado NO es un rectangulo
alineado con los ejes, esto sigue funcionando (interpolacion bilineal de
un cuadrilatero general), pero si los 4 vertices no corresponden a las
esquinas que se asumieron aqui (min/min, min/max, max/max, max/min), el
dibujo saldra reflejado o rotado -- verifica el primer trazo con cuidado y
reasigna los parametros `canvas_p_*` si hace falta.

Formato esperado del archivo (el mismo que guarda el backend en
jobs/job_<id>.json tras POST /procesar):
    {
        "workspace": {"x_min": 10, "x_max": 35, "y_min": -15, "y_max": 20},
        "pedido": {"nombre_cliente": "...", "wallet_cliente": "...", "hash_pago": "..."},
        "contornos": [
            [{"x": 12.34, "y": -3.21}, {"x": 12.5, "y": -3.0}, ...],
            ...
        ]
    }
Los parametros workspace_x_min_cm..workspace_y_max_cm deben coincidir con
X_MIN/X_MAX/Y_MIN/Y_MAX de image_service.py (por defecto ya coinciden).

Por cada contorno: aproximacion sobre el primer punto, descenso, trazo
recto punto a punto (subdividido cada max_step metros) y ascenso. El
siguiente contorno se aborda directamente desde el ascenso anterior (viaje
en vacio a hover_offset, a travel_speed). Al inicio y al final se
transiciona desde/hacia la posicion del brazo al arrancar el nodo.

Calcula la cinematica inversa con PyKDL sobre el robot_description y envia
una unica trayectoria FollowJointTrajectory (splines cubicas) al
ulite6_traj_controller, igual que draw_test.py / draw_canvas_square.py.

ATENCION: EL BRAZO SE MUEVE AL RECIBIR LA TRAYECTORIA. Despeja el area de
trabajo y ten a mano el paro de emergencia.

Uso (con el driver del robot real ya lanzado o via el launch):
    ros2 launch ulite6_arm_bringup ulite6_real_run_trajectory.launch.py \
        trajectory_file:=/home/cristopher-mancilla/robot_service_web_page/backend/jobs/job_1786589112.json
"""

import json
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

# vertices del lienzo real enseñados en el robot (mm y grados, frame base;
# mismo lienzo que P1_DEFAULT..P4_DEFAULT en draw_canvas_square.py)
CANVAS_CONTACT_Z_MM = 83.0  # altura de contacto del efector final sobre el lienzo
CANVAS_MIN_MIN_DEFAULT = [282.5, -128.1, CANVAS_CONTACT_Z_MM, -104.8, -87.7, -73.2]
CANVAS_MIN_MAX_DEFAULT = [282.5, 146.2, CANVAS_CONTACT_Z_MM, -104.8, -87.7, -73.2]
CANVAS_MAX_MAX_DEFAULT = [516.7, 146.2, CANVAS_CONTACT_Z_MM, -104.8, -87.7, -73.2]
CANVAS_MAX_MIN_DEFAULT = [516.7, -128.1, CANVAS_CONTACT_Z_MM, -104.8, -87.7, -73.2]

# posicion inicial ("home") enseñada en el robot -- misma que P0_DEFAULT en
# draw_canvas_square.py. home_joints ya son los angulos articulares de esa
# pose (grados), asi que no hace falta resolver IK para ella; home_pose es
# solo la pose cartesiana equivalente (mm y grados), usada como chequeo de
# consistencia (FK(home_joints) debe coincidir con esta pose).
HOME_JOINTS_DEG_DEFAULT = [0.0, 0.0, 5.0, 0.0, -85.0, 0.0]
HOME_POSE_MM_DEG_DEFAULT = [250.2, 0.5, 223.8, -179.9, -90.0, 0.0]

# diferencia maxima permitida (mm, por lado) entre el area de trabajo del
# backend y el lienzo real enseñado -- ver 'canvas_margin_mm' mas abajo.
# Nunca puede ser menor a este valor.
CANVAS_MARGIN_MM_MIN = 20.0


def _urdf_origin_to_kdl_frame(origin):
    xyz = origin.xyz if origin is not None and origin.xyz is not None else [0.0, 0.0, 0.0]
    rpy = origin.rpy if origin is not None and origin.rpy is not None else [0.0, 0.0, 0.0]
    return kdl.Frame(kdl.Rotation.RPY(*rpy), kdl.Vector(*xyz))


def build_kdl_chain(robot, base_link, tip_link):
    """Construye la cadena KDL base->tip a partir del modelo URDF (misma
    conversion que kdl_parser)."""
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


def load_contours(path):
    """Lee el JSON de trabajo generado por el backend y devuelve la lista
    de contornos en cm ([[(x_cm, y_cm), ...], ...]) y el dict 'pedido'."""
    with open(path, 'r', encoding='utf-8') as archivo:
        data = json.load(archivo)

    contours = []
    for contour in data.get('contornos', []):
        points = [(p['x'], p['y']) for p in contour]
        if points:
            contours.append(points)
    return contours, data.get('pedido', {})


class TrajectoryRunner(Node):

    def __init__(self):
        super().__init__('ulite6_run_trajectory')

        self.declare_parameter('trajectory_file', '')

        # area de trabajo del backend (cm) -- debe coincidir con
        # X_MIN/X_MAX/Y_MIN/Y_MAX de image_service.py
        self.declare_parameter('workspace_x_min_cm', 10.0)
        self.declare_parameter('workspace_x_max_cm', 35.0)
        self.declare_parameter('workspace_y_min_cm', -15.0)
        self.declare_parameter('workspace_y_max_cm', 20.0)

        # 4 vertices del lienzo real enseñados en el robot (mm y grados,
        # formato UFactory Studio [x,y,z,roll,pitch,yaw], frame base)
        self.declare_parameter('canvas_p_min_min', CANVAS_MIN_MIN_DEFAULT)
        self.declare_parameter('canvas_p_min_max', CANVAS_MIN_MAX_DEFAULT)
        self.declare_parameter('canvas_p_max_max', CANVAS_MAX_MAX_DEFAULT)
        self.declare_parameter('canvas_p_max_min', CANVAS_MAX_MIN_DEFAULT)
        # altura Z (mm) de contacto del efector final sobre el lienzo,
        # sobreescribe la Z de las 4 esquinas de arriba -- para ajustar la
        # altura de trazado sin tener que repetirla en cada punto
        self.declare_parameter('canvas_z_mm', CANVAS_CONTACT_Z_MM)

        # diferencia maxima (mm, por lado) entre el area de trabajo del
        # backend y el trazo real: cuanto puede el trazo sobrepasar el
        # cuadrilatero enseñado para aprovechar mejor el lienzo fisico (que
        # suele ser mas grande que el cuadrado exacto enseñado). El trazo
        # sigue escalado uniformemente (sin deformar): se agranda hasta que
        # el eje mas restrictivo llega exactamente a este margen; el otro
        # eje puede quedar con margen menor (nunca mayor a este limite).
        # No puede ser menor a CANVAS_MARGIN_MM_MIN (se recorta si lo es).
        self.declare_parameter('canvas_margin_mm', CANVAS_MARGIN_MM_MIN)

        # posicion inicial/final ("home") -- ver comentario junto a las
        # constantes HOME_*_DEFAULT arriba
        self.declare_parameter('home_joints_deg', HOME_JOINTS_DEG_DEFAULT)
        self.declare_parameter('home_pose_mm_deg', HOME_POSE_MM_DEG_DEFAULT)

        self.declare_parameter('draw_offset', 0.0)      # altura del TCP al trazar sobre el lienzo (m)
        self.declare_parameter('hover_offset', 0.06)    # altura de aproximacion (m)
        self.declare_parameter('cartesian_speed', 0.02)   # m/s al trazar
        self.declare_parameter('travel_speed', 0.05)      # m/s en vacio entre contornos
        self.declare_parameter('transition_time', 4.0)    # s: actual->inicio y fin->actual
        self.declare_parameter('settle_pause', 0.2)       # s de parada al bajar/subir
        self.declare_parameter('max_step', 0.01)          # m: subdivision maxima del trazo
        self.declare_parameter('tip_link', 'link_tcp')

        self.urdf_xml = None
        self.joint_state = None
        self._canvas_margin_mm = None

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'robot_description', self._on_urdf, qos)
        self.create_subscription(JointState, 'joint_states', self._on_joints, 10)

        self._client = ActionClient(
            self, FollowJointTrajectory, '/ulite6_traj_controller/follow_joint_trajectory')

        self._timer = self.create_timer(1.0, self._try_start)
        self._started = False
        self._tool_rotation = None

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
        except Exception as exc:  # errores de IK, JSON invalido, etc.
            self.get_logger().error('Fallo al planificar: {}'.format(exc))
            raise

    # ------------------------------------------------------------------
    def _canvas_corners_m(self):
        """Las 4 esquinas del lienzo (parametros mm/grados) en metros,
        indexadas por (u, v) con u,v en {0, 1}. La Z se sobreescribe con
        'canvas_z_mm' (altura de contacto sobre el lienzo)."""
        corners = {
            (0, 0): self.get_parameter('canvas_p_min_min').value,
            (0, 1): self.get_parameter('canvas_p_min_max').value,
            (1, 1): self.get_parameter('canvas_p_max_max').value,
            (1, 0): self.get_parameter('canvas_p_max_min').value,
        }
        z_m = self.get_parameter('canvas_z_mm').value / 1000.0
        return {k: (p[0] / 1000.0, p[1] / 1000.0, z_m) for k, p in corners.items()}

    def _canvas_point_in_base(self, x_cm, y_cm, z_offset, corners):
        """(x_cm, y_cm) del backend -> punto 3D en la base del robot,
        interpolando bilinealmente el cuadrilatero enseñado.

        Usa una escala uniforme (misma en X e Y) para no deformar el
        dibujo: ajusta el area de trabajo del backend dentro del lienzo
        real centrando el margen que sobre en el eje mas holgado -- mismo
        criterio que procesar_imagen() en el backend (escala =
        min(escala_x, escala_y)). Normalizar u y v de forma independiente
        (como antes) estira cada eje para llenar el lienzo por separado, lo
        que deforma el trazo si el area de trabajo y el lienzo enseñado no
        tienen la misma relacion de aspecto.

        El parametro 'canvas_margin_mm' agranda el trazo permitiendole
        sobrepasar el cuadrilatero enseñado hasta ese margen por lado (u y
        v pueden salir levemente de [0, 1]; la interpolacion bilineal
        extrapola con naturalidad a lo largo de los lados del lienzo). El
        eje mas restrictivo llega exactamente a ese margen; el otro nunca
        lo supera.
        """
        x_min = self.get_parameter('workspace_x_min_cm').value
        x_max = self.get_parameter('workspace_x_max_cm').value
        y_min = self.get_parameter('workspace_y_min_cm').value
        y_max = self.get_parameter('workspace_y_max_cm').value
        ws_width_cm = x_max - x_min
        ws_height_cm = y_max - y_min
        margin_cm = self._canvas_margin_mm / 10.0

        x00, y00, z00 = corners[(0, 0)]
        x01, y01, z01 = corners[(0, 1)]
        x11, y11, z11 = corners[(1, 1)]
        x10, y10, z10 = corners[(1, 0)]

        # longitud (cm) de los lados u y v del lienzo enseñado, promediando
        # los dos lados opuestos por si el cuadrilatero no es perfectamente
        # rectangular
        canvas_width_cm = 100.0 * 0.5 * (
            math.hypot(x10 - x00, y10 - y00) + math.hypot(x11 - x01, y11 - y01))
        canvas_height_cm = 100.0 * 0.5 * (
            math.hypot(x01 - x00, y01 - y00) + math.hypot(x11 - x10, y11 - y10))

        scale = min((canvas_width_cm + 2 * margin_cm) / ws_width_cm,
                    (canvas_height_cm + 2 * margin_cm) / ws_height_cm)
        u = 0.5 + (x_cm - (x_min + x_max) / 2.0) * scale / canvas_width_cm
        v = 0.5 + (y_cm - (y_min + y_max) / 2.0) * scale / canvas_height_cm

        x = (1 - u) * (1 - v) * x00 + u * (1 - v) * x10 + (1 - u) * v * x01 + u * v * x11
        y = (1 - u) * (1 - v) * y00 + u * (1 - v) * y10 + (1 - u) * v * y01 + u * v * y11
        z = (1 - u) * (1 - v) * z00 + u * (1 - v) * z10 + (1 - u) * v * z01 + u * v * z11
        return kdl.Vector(x, y, z + z_offset)

    def _contour_frames(self, points, draw_offset, hover_offset, max_step, corners):
        """Frames de un contorno: aproximacion, descenso, trazo recto
        subdividido punto a punto y ascenso. Devuelve tambien los indices
        (locales) donde la velocidad debe ser cero: descenso y ascenso."""
        def point(x_cm, y_cm, z_offset):
            return kdl.Frame(self._tool_rotation, self._canvas_point_in_base(x_cm, y_cm, z_offset, corners))

        x0, y0 = points[0]
        frames = [point(x0, y0, hover_offset), point(x0, y0, draw_offset)]
        stops = {0, 1}
        for (ax, ay), (bx, by) in zip(points[:-1], points[1:]):
            dist_cm = math.hypot(bx - ax, by - ay) / 100.0
            steps = max(1, int(math.ceil(dist_cm / max_step)))
            for k in range(1, steps + 1):
                t = k / steps
                frames.append(point(ax + (bx - ax) * t, ay + (by - ay) * t, draw_offset))
        stops.add(len(frames) - 1)  # ultimo punto trazado: parada breve
        stops.add(len(frames))      # ascenso
        xn, yn = points[-1]
        frames.append(point(xn, yn, hover_offset))
        return frames, stops

    def _plan_and_send(self):
        path = self.get_parameter('trajectory_file').value
        if not path:
            raise RuntimeError(
                "Parametro 'trajectory_file' vacio: indica la ruta del JSON de trabajo.")

        contours, order = load_contours(path)
        if not contours:
            self.get_logger().warn('El archivo {} no tiene contornos, nada que trazar.'.format(path))
            return

        client_name = order.get('nombre_cliente', '(sin nombre)')
        total_points = sum(len(c) for c in contours)
        self.get_logger().info(
            'Trabajo de {}: {} contornos, {} puntos ({})'.format(
                client_name, len(contours), total_points, path))

        margin_mm = self.get_parameter('canvas_margin_mm').value
        if margin_mm < CANVAS_MARGIN_MM_MIN:
            self.get_logger().warn(
                'canvas_margin_mm={:.1f} es menor al minimo permitido '
                '({:.1f} mm); se usa el minimo.'.format(margin_mm, CANVAS_MARGIN_MM_MIN))
            margin_mm = CANVAS_MARGIN_MM_MIN
        self._canvas_margin_mm = margin_mm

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

        # orientacion fija de la herramienta: la del vertice min/min del
        # lienzo (los 4 vertices se enseñaron con la misma orientacion)
        rmm = self.get_parameter('canvas_p_min_min').value
        self._tool_rotation = kdl.Rotation.RPY(
            math.radians(rmm[3]), math.radians(rmm[4]), math.radians(rmm[5]))
        corners = self._canvas_corners_m()

        # posicion home: ya viene en angulos articulares, no requiere IK;
        # se verifica contra la pose cartesiana enseñada solo como chequeo
        home_deg = self.get_parameter('home_joints_deg').value
        home = [math.radians(d) for d in home_deg]
        home_q = kdl.JntArray(n)
        for i in range(n):
            home_q[i] = home[i]
        home_fk = kdl.Frame()
        fk.JntToCart(home_q, home_fk)
        home_pose = self.get_parameter('home_pose_mm_deg').value
        home_pose_m = kdl.Vector(*(c / 1000.0 for c in home_pose[:3]))
        if (home_fk.p - home_pose_m).Norm() > 5e-3:
            self.get_logger().warn(
                'FK(home_joints_deg) ({:.3f}, {:.3f}, {:.3f}) no coincide con '
                'home_pose_mm_deg ({:.3f}, {:.3f}, {:.3f}); revisa la calibracion.'.format(
                    home_fk.p.x(), home_fk.p.y(), home_fk.p.z(),
                    home_pose_m.x(), home_pose_m.y(), home_pose_m.z()))

        draw_offset = self.get_parameter('draw_offset').value
        hover_offset = self.get_parameter('hover_offset').value
        max_step = self.get_parameter('max_step').value

        # concatenar los frames de todos los contornos, marcando en
        # travel_after el indice donde empieza cada contorno nuevo (el
        # tramo hasta ahi es un viaje en vacio, no un trazo)
        frames = []
        stops = set()
        travel_after = set()
        for i, points in enumerate(contours):
            base_idx = len(frames)
            if i > 0:
                travel_after.add(base_idx)
            c_frames, c_stops = self._contour_frames(
                points, draw_offset, hover_offset, max_step, corners)
            frames.extend(c_frames)
            stops.update(base_idx + k for k in c_stops)

        # IK secuencial: la solucion anterior como semilla, y semillas
        # nominales de respaldo si falla o viola limites
        name_to_pos = dict(zip(self.joint_state.name, self.joint_state.position))
        current = [name_to_pos.get(jn, 0.0) for jn in ARM_JOINTS]
        nominal_seeds = [
            current,
            home,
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

        # tiempos: transicion grande actual->home->primer punto, trazo a
        # cartesian_speed con pausa breve en descensos/ascensos, viajes
        # entre contornos a travel_speed, y transicion final de vuelta a
        # home (mismo patron actual->p0->p1...->p0 que draw_canvas_square.py,
        # pero sin resolver IK para home: ya tenemos sus angulos articulares)
        draw_speed = self.get_parameter('cartesian_speed').value
        travel_speed = self.get_parameter('travel_speed').value
        trans_t = self.get_parameter('transition_time').value
        pause = self.get_parameter('settle_pause').value

        final_solutions = [home, solutions[0]]
        times = [trans_t, trans_t + trans_t]  # actual->home, home->primer punto
        for k in range(1, len(frames)):
            dist = (frames[k].p - frames[k - 1].p).Norm()
            speed = travel_speed if k in travel_after else draw_speed
            floor = 0.4 if k in travel_after else 0.15
            times.append(times[-1] + max(dist / speed, floor))
            if k in stops:
                times[-1] += pause
            final_solutions.append(solutions[k])

        # regreso final a home (ya conocemos sus angulos articulares)
        final_solutions.append(home)
        times.append(times[-1] + trans_t)

        # velocidades por diferencias centradas, cero en extremos y paradas
        # (los indices de 'stops' se corren +1 porque home ocupa el indice 0)
        num = len(final_solutions)
        stop_idx = {0, num - 1} | {k + 1 for k in stops}
        velocities = []
        for k in range(num):
            if k == 0 or k == num - 1 or k in stop_idx:
                velocities.append([0.0] * len(ARM_JOINTS))
            else:
                dt = times[k + 1] - times[k - 1]
                velocities.append([
                    (final_solutions[k + 1][i] - final_solutions[k - 1][i]) / dt
                    for i in range(len(ARM_JOINTS))])

        traj = JointTrajectory()
        traj.joint_names = ARM_JOINTS
        for q, v, t in zip(final_solutions, velocities, times):
            pt = JointTrajectoryPoint()
            pt.positions = list(q)
            pt.velocities = list(v)
            pt.time_from_start = Duration(seconds=t).to_msg()
            traj.points.append(pt)

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        self.get_logger().info(
            'Enviando trayectoria: {} puntos, duracion {:.1f} s'.format(
                len(traj.points), times[-1]))
        future = self._client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error('El controlador rechazo la trayectoria')
            return
        self.get_logger().info('Trayectoria aceptada, ejecutando el trabajo...')
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future):
        code = future.result().result.error_code
        if code == FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().info(
                'Trabajo completado; el brazo volvio a su posicion inicial (Ctrl+C para salir)')
        else:
            self.get_logger().error('La trayectoria termino con error {}: {}'.format(
                code, future.result().result.error_string))


def main():
    rclpy.init()
    node = TrajectoryRunner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
