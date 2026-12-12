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

Posicionar el brazo en **p0** (posicion inicial/home enseñada, dada
directamente en angulos articulares, sin IK; **EL BRAZO SE MUEVE**: despeja
el area y ten a mano el paro de emergencia):

```bash
ros2 launch ulite6_arm_bringup ulite6_real_move_to_p0.launch.py
# otros angulos / velocidad de transicion:
ros2 launch ulite6_arm_bringup ulite6_real_move_to_p0.launch.py \
    p0_joints_deg:="[0, 0, 5, 0, -85, 0]" transition_time:=5.0
```

Util para llevar el brazo a una posicion inicial conocida antes de enseñar
nuevos puntos o de lanzar otra rutina. Los angulos por defecto
(`[0, 0, 5, 0, -85, 0]`, en
[scripts/ulite6_move_to_p0.py](scripts/ulite6_move_to_p0.py)) son los mismos
que `HOME_JOINTS_DEG_DEFAULT` en `ulite6_run_trajectory.py` / `P0_DEFAULT`
en `draw_canvas_square.py`.

Verificar el **cuadrado de trabajo** (los 4 limites del lienzo donde se
dibujara) recorriendo su perimetro p1 → p2 → p3 → p4 → p1, con parada breve
en cada esquina (**EL BRAZO SE MUEVE**: despeja el area y ten a mano el
paro de emergencia):

```bash
ros2 launch ulite6_arm_bringup ulite6_real_verify_work_square.launch.py
# mas lento / otra IP / otra altura:
ros2 launch ulite6_arm_bringup ulite6_real_verify_work_square.launch.py cartesian_speed:=0.015 robot_ip:=192.168.1.163 work_square_z_mm:=85.0
```

Util para confirmar fisicamente las 4 esquinas enseñadas antes de correr un
trabajo real. Los vertices por defecto (formato UFactory Studio, mm y
grados respecto a la base) estan en
[scripts/ulite6_verify_work_square.py](scripts/ulite6_verify_work_square.py)
(`P1_DEFAULT`..`P4_DEFAULT`); si re-enseñas el lienzo, actualizalos ahi o
pasalos como parametros `p1`..`p4` del nodo. A diferencia de
`draw_canvas_square.py`, no pasa por una posicion `p0` al inicio/final:
arranca desde la posicion actual del brazo y queda detenido en p1.

El parametro `work_square_z_mm` (default `85.0`, en
`WORK_SQUARE_Z_MM_DEFAULT`) sobreescribe la altura Z de las 4 esquinas al
momento de verificar, sin necesidad de tocar `p1`..`p4`: por defecto es un
poco mayor a la altura de contacto real del lienzo (83 mm, ver
`CANVAS_CONTACT_Z_MM` en `ulite6_run_trajectory.py` /
`draw_canvas_square.py`), para recorrer el perimetro sin marcar el papel.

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

### Lazo PID externo sobre el robot real

**Por que hace falta un controlador en un script externo, en vez de usar
el propio del UFactory Lite 6:** el firmware del brazo trae su propio
servo de posicion por articulacion, pero UFactory no expone sus ganancias
para ajustarlas -- ni por el SDK de Python (revisado directamente: la
unica opcion relacionada es `set_force_control_pid`, que es para control
de fuerza con un sensor F/T que este Lite 6 no tiene, no para el lazo de
posicion articular) ni por ningun parametro de ROS2. `ulite6_real_driver.py`
solo puede hacer streaming de posiciones en **lazo abierto**
(`set_servo_angle_j` a `servo_rate` Hz): manda el setpoint deseado y
confia en que el servo interno (una caja negra fija de fabrica) lo siga,
sin corregir ningun error en tiempo real desde ROS. Para tener un lazo de
control propio y ajustable -- necesario para reducir overshoot/oscilacion
en el trazo real -- la unica opcion es agregar la correccion en Python,
por fuera del firmware, en `_run_trajectory`: por articulacion, usando el
error entre la posicion real (`self.arm.angles`) y la deseada (de la
spline):

```
pid_kp, pid_ki, pid_kd, pid_i_clamp   # arrays de 6 (joint1..joint6), en config/ulite6_real_driver.yaml
```

**Ganancia final sintonizada** (ver
[`../PID_TUNING.md`](../PID_TUNING.md) para el procedimiento completo,
con graficas por articulacion):

```yaml
pid_kp: [1.35, 1.35, 1.35, 1.35, 1.35, 0.0]   # joint6 sin sintonizar (no se usa en la practica)
pid_ki: [22.43, 22.43, 22.43, 22.43, 22.43, 0.0]
pid_kd: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_i_clamp: [0.005, 0.005, 0.005, 0.005, 0.005, 0.0]
feedback_filter_window: 5
```

Se midio `Ku≈3.0` (ganancia ultima -- la que produce oscilacion sostenida)
de forma consistente en `joint1`-`joint5`, con periodo `Tu≈0.08-0.09s`.
Con eso, `kp=1.35, ki=22.43` (fila PI de Ziegler-Nichols: `Kp=0.45·Ku`,
`Ti=Tu/1.2`, `ki=Kp/Ti`) da la mejor respuesta real: overshoot bajo
(`~5%`) y sin error de estado estacionario. **`kd` se probo en tres
combinaciones distintas y siempre empeoro la respuesta** (amplifica el
ruido de la retroalimentacion en vez de amortiguar), asi que se descarta
por completo para este robot -- por eso la ganancia final es PI, no PID
completo. `feedback_filter_window` (promedio movil sobre `self.arm.angles`)
tambien fue necesario: sin el, una sola muestra de retroalimentacion
ruidosa podia disparar el limite de seguridad `max_joint_step` incluso con
ganancias bien elegidas.

#### Como funciona `feedback_filter_window`

En vez de usar la lectura cruda de `self.arm.angles` en cada tick para
calcular el error del PID, el driver mantiene un historial de las
ultimas `N` muestras por articulacion y usa su promedio:

```python
feedback_history[i].append(raw_actual[i])       # agrega la muestra nueva
if len(feedback_history[i]) > filter_window:
    feedback_history[i].pop(0)                  # descarta la mas vieja
actual[i] = sum(feedback_history[i]) / len(feedback_history[i])
```

Con `filter_window=1` (default original) no filtra nada. Con `=5` (el
valor final), cada tick usa el promedio de las ultimas 5 lecturas
(~50 ms a 100 Hz) en vez del valor instantaneo.

**Para que sirve:** al subir `pid_kp` durante la sintonizacion, la
trayectoria abortaba por `max_joint_step` casi de inmediato -- pero en
los datos crudos casi siempre era **una sola muestra con ruido/glitch
puntual**, no una tendencia real hacia la inestabilidad. Como el PID
multiplica ese error por `kp` (o peor, por `kd`, que amplifica saltos
puntuales ×100), una sola lectura ruidosa podia disparar un comando
grande en un tick y activar la proteccion de seguridad, aunque la
ganancia en si fuera razonable. El promedio movil diluye ese pico
puntual entre varias muestras -- ya no alcanza para generar un salto de
golpe -- mientras que una oscilacion **real** (que persiste durante
varios ticks seguidos) sigue reflejandose en el promedio casi sin
cambios: el filtro no la enmascara, solo mata el ruido de una muestra
aislada.

**El costo:** agrega un pequeño retardo de fase a la retroalimentacion
(~`N/2` ticks, con `N=5` son ~25 ms) -- el PID "ve" la posicion con un
poco de demora. Para `kp`/`ki` no fue un problema, pero es parte de por
que `kd` (mas sensible a la fase) empeoraba en vez de ayudar. Con
`filter_window=3` ya andaba bien en pruebas de una sola articulacion,
pero en el primer trabajo real con los 5 joints corriendo 57 s
simultaneos igual aparecio un abort por la misma causa (mas joints y mas
tiempo aumentan la chance de toparse con esa muestra rara) -- subirlo a
`5` lo resolvio, confirmado corriendo `ulite6_verify_work_square.py`
completo sin abortar.

#### Los "100 Hz" son de nuestro streaming, no del servomotor

Es facil confundir tres cosas distintas:

1. **`servo_rate=100 Hz`**: la frecuencia a la que **nosotros mandamos**
   comandos (`set_servo_angle_j`) desde `ulite6_real_driver.py`. Es
   enteramente nuestro, un parametro de software.
2. **El lazo de control real de cada servomotor** (adentro del
   controlador del brazo): la "caja negra" que UFactory no expone. Corre
   a su propia frecuencia interna (tipicamente mucho mas alta, cientos
   de Hz a varios kHz en motores industriales) -- no tenemos ninguna
   visibilidad ni control sobre eso, y es exactamente lo que no podemos
   sintonizar directamente (por eso el PID externo).
3. **La retroalimentacion** (`self.arm.angles`): un stream de reporte
   separado del controlador, gobernado por `report_type` (ver el fix de
   `report_type='real'` en [`../PID_TUNING.md`](../PID_TUNING.md)), no
   por `servo_rate`.

`100 Hz` es solo la cadencia de nuestro propio streaming de comandos --
no una propiedad fisica del servomotor ni de su lazo de control interno.

`joint6` quedo sin sintonizar (`kp=0.0`, streaming en lazo abierto sin
corregir) porque no participa en los trabajos de dibujo actuales.

El limite de seguridad `max_joint_step` (salto maximo por tick) se sigue
aplicando sobre el comando ya corregido, asi que una ganancia demasiado
alta aborta la trayectoria en vez de mover el brazo de forma brusca -- aun
asi, si vas a resintonizar, empeza con ganancias bajas y el area de
trabajo despejada. El procedimiento detallado (herramientas de
diagnostico, cada intento probado, graficas de cada articulacion) esta en
[`../PID_TUNING.md`](../PID_TUNING.md).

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
# otra altura de contacto:
ros2 launch ulite6_arm_bringup ulite6_real_run_trajectory.launch.py \
    trajectory_file:=/ruta/al/job.json canvas_z_mm:=83.5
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
* `canvas_z_mm` (default `83.0`, en `CANVAS_CONTACT_Z_MM`): altura Z (mm)
  de contacto del efector final sobre el lienzo, aplicada a las 4 esquinas
  enseñadas -- sobreescribe la Z de `canvas_p_min_min..canvas_p_max_min`
  sin tener que editar cada vertice. Ajustala si el trazo queda muy
  profundo/superficial contra el papel.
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
