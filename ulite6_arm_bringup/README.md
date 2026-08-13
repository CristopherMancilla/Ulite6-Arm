# ulite6_arm_bringup — robot Lite 6 real

Driver y launch files para mover el **UFactory Lite 6 fisico**
(IP por defecto: `192.168.1.163`) con la misma interfaz que la simulacion
en Gazebo, de modo que los nodos existentes (`draw_test.py`) funcionan sin
cambios.

## Arquitectura

```
draw_test.py ──FollowJointTrajectory──▶ /ulite6_traj_controller/follow_joint_trajectory
                                              │
                                     ulite6_real_driver.py
                                     (xArm Python SDK, modo servo a 100 Hz)
                                              │ TCP/IP
                                        Lite 6 (192.168.1.163)
                                              │
robot_state_publisher ◀──/joint_states────────┘
```

El driver:

* publica `/joint_states` (50 Hz) con las posiciones reales del brazo;
* expone `/ulite6_traj_controller/follow_joint_trajectory`
  (`control_msgs/FollowJointTrajectory`): interpola la trayectoria con
  splines cubicas de Hermite y la transmite en **modo servo (mode 1)** a
  100 Hz, igual que el `xarm_controller` oficial;
* expone `/ulite6_gripper_traj_controller/follow_joint_trajectory`: el
  gripper Lite real solo abre/cierra, asi que la posicion final de
  `finger_joint1` se interpreta como abrir (< 4.45 mm) o cerrar (≥ 4.45 mm);
* seguridad: aborta si el robot entra en error, si el cliente cancela o si
  la trayectoria pide saltos articulares mayores a `max_joint_step` por tick.

## Requisitos

```bash
pip install --user --break-system-packages xarm-python-sdk
```

En el robot (interfaz web UFactory Studio, `http://192.168.1.163:18333`):
el brazo debe estar habilitado y sin errores. Verifica la conectividad con
`ping 192.168.1.163`.

## Compilar

```bash
cd ~/ros2_ws
colcon build --packages-select ulite6_arm_bringup
source install/setup.bash
```

## Uso

Levantar el robot real (NO se mueve al lanzar; abre RViz con el modelo):

```bash
ros2 launch ulite6_arm_bringup ulite6_real_robot.launch.py
# otra IP / sin RViz / sin gripper:
ros2 launch ulite6_arm_bringup ulite6_real_robot.launch.py robot_ip:=192.168.1.163 show_rviz:=false add_gripper:=false
```

Trazar el **cuadrado del lienzo con los vertices enseñados en el robot**
(p1..p4, empezando y terminando en la posicion inicial p0; **EL BRAZO SE
MUEVE**: despeja el area y ten a mano el paro de emergencia):

```bash
ros2 launch ulite6_arm_bringup ulite6_real_draw_canvas.launch.py
# mas lento / otra IP:
ros2 launch ulite6_arm_bringup ulite6_real_draw_canvas.launch.py cartesian_speed:=0.015 robot_ip:=192.168.1.163
```

Los vertices por defecto (formato UFactory Studio, mm y grados respecto a
la base) estan en
[scripts/draw_canvas_square.py](scripts/draw_canvas_square.py)
(`P0_DEFAULT` .. `P4_DEFAULT`); si re-enseñas el lienzo, actualizalos ahi o
pasalos como parametros `p0`..`p4` del nodo. La secuencia es:
posicion actual → p0 → p1 → p2 → p3 → p4 → p1 (cierra el cuadrado) → p0,
con parada breve en cada esquina e interpolando posicion y orientacion a
lo largo de cada lado (cada vertice conserva su altura enseñada).

Trazar el cuadrado y el triangulo parametricos (version original de la
simulacion) sobre un lienzo frente al robot:

```bash
ros2 launch ulite6_arm_bringup ulite6_real_draw_square.launch.py \
    canvas_x:=0.25 canvas_y:=0.0 canvas_z:=0.0 cartesian_speed:=0.02
```

* `canvas_x`, `canvas_y`, `canvas_z`: centro y altura de la superficie del
  lienzo en metros, **respecto a la base del robot** (a diferencia de la
  simulacion, donde se usan coordenadas del mundo de Gazebo).
* `draw_offset` / `hover_offset`: altura del TCP al trazar / aproximar.
* `cartesian_speed`: velocidad del trazo (m/s); por defecto 0.02 en el
  robot real (mas lento que en simulacion).

Los parametros del driver (tasas, tolerancias, umbral del gripper) estan en
[config/ulite6_real_driver.yaml](config/ulite6_real_driver.yaml).

Ejecutar un **trabajo real generado por la pagina web**
(`robot_service_web_page/backend`): el cliente sube/toma una foto, paga en
RBT, y el backend guarda las coordenadas del retrato en
`backend/jobs/job_<cliente>_<id>.json` (ver
`backend/services/image_service.py`). Este nodo lee ese JSON y traza cada
contorno sobre el lienzo, delimitado por los 4 vertices enseñados en el
robot.

**Recomendado: verifica primero el trazo en SIMULACION** (Gazebo, sin
riesgo fisico) antes de correrlo sobre el robot real. Es el mismo nodo
(`ulite6_run_trajectory.py`) — no depende de si el action server
`/ulite6_traj_controller/follow_joint_trajectory` lo sirve el driver real o
`ros2_control` en Gazebo — asi que valida exactamente la misma
planificacion (IK, forma del trazo, si algun punto queda fuera de alcance)
sin mover el hardware:

```bash
ros2 launch ulite6_arm_bringup ulite6_sim_run_trajectory.launch.py \
    trajectory_file:=/home/cristopher-mancilla/robot_service_web_page/backend/jobs/job_juan_perez_1786589112.json
```

Levanta la simulacion sobre la mesa
([`ulite6_table_gazebo.launch.py`](../ulite6_arm_gazebo/launch/ulite6_table_gazebo.launch.py)
del paquete `ulite6_arm_gazebo`, la misma que usa `draw_test.py`) y ejecuta
la trayectoria ahi; acepta los mismos parametros `canvas_p_*`,
`home_joints_deg`/`home_pose_mm_deg`, `draw_offset`, `hover_offset`,
`cartesian_speed`, `travel_speed`, `transition_time`, `settle_pause` y
`max_step` descritos abajo. Cierra Gazebo (Ctrl+C) al terminar de revisar
el trazo.

Una vez verificado en simulacion, ejecuta sobre el **robot real**
(**EL BRAZO SE MUEVE**: despeja el area y ten a mano el paro de
emergencia):

```bash
ros2 launch ulite6_arm_bringup ulite6_real_run_trajectory.launch.py \
    trajectory_file:=/home/cristopher-mancilla/robot_service_web_page/backend/jobs/job_juan_perez_1786589112.json
```

* Los 4 vertices del lienzo (`canvas_p_min_min`, `canvas_p_min_max`,
  `canvas_p_max_max`, `canvas_p_max_min`; formato UFactory Studio, mm y
  grados respecto a la base) estan hardcodeados por defecto en
  [scripts/ulite6_run_trajectory.py](scripts/ulite6_run_trajectory.py)
  (`CANVAS_*_DEFAULT`), enseñados junto con `P1_DEFAULT..P4_DEFAULT` de
  `draw_canvas_square.py`. Cada punto (x,y) en cm del JSON se normaliza
  dentro del area de trabajo del backend (`workspace_x_min_cm..
  workspace_y_max_cm`, que deben coincidir con `X_MIN/X_MAX/Y_MIN/Y_MAX`
  de `image_service.py`) y se interpola bilinealmente entre esos 4
  vertices. Si el primer trazo sale reflejado o rotado respecto al
  lienzo fisico, reasigna que vertice va en cada esquina (pasando los
  parametros `canvas_p_*` en el launch o editando los defaults).
* El brazo siempre pasa por una posicion inicial/final ("home") conocida
  antes y despues del trabajo: actual → home → primer contorno → ... →
  ultimo contorno → home (igual que actual → p0 → p1...p4 → p0 en
  `draw_canvas_square.py`). `home_joints_deg` (grados, por defecto
  `[0, 0, 5, 0, -85, 0]`) ya son los angulos articulares de esa pose, asi
  que no requiere IK; `home_pose_mm_deg` (mm/grados, por defecto la
  misma pose que `P0_DEFAULT`) es solo la pose cartesiana equivalente,
  usada como chequeo: el nodo compara `FK(home_joints_deg)` contra ella y
  avisa si difieren mas de 5 mm.
* `draw_offset`: altura del TCP sobre el lienzo al trazar (m); por
  defecto 0.0 porque los 4 vertices ya son la altura de contacto
  enseñada. `hover_offset`: altura de aproximacion/viaje en vacio (m).
* `cartesian_speed`: velocidad al trazar (m/s); `travel_speed`: velocidad
  en los desplazamientos en vacio entre contornos (m/s, mas rapido).
* `transition_time`: duracion de los movimientos grandes al inicio
  (posicion actual → primer contorno) y al final (ultimo contorno →
  posicion actual).

El nodo (`scripts/ulite6_run_trajectory.py`) reutiliza la misma tuberia de
IK con PyKDL y `FollowJointTrajectory` que `draw_test.py` /
`draw_canvas_square.py`; no requiere MoveIt ni el SDK de xArm
directamente.

## Prueba rapida sin trayectoria

```bash
ros2 launch ulite6_arm_bringup ulite6_real_robot.launch.py
ros2 topic echo /joint_states --once     # posiciones reales del brazo
```

Mueve el brazo a mano (modo manual desde UFactory Studio) y observa el
modelo seguirlo en RViz.
