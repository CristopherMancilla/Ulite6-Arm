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

## Prueba rapida sin trayectoria

```bash
ros2 launch ulite6_arm_bringup ulite6_real_robot.launch.py
ros2 topic echo /joint_states --once     # posiciones reales del brazo
```

Mueve el brazo a mano (modo manual desde UFactory Studio) y observa el
modelo seguirlo en RViz.
