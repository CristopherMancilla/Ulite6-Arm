# Sintonización del lazo PID externo (robot real)

Este documento describe el procedimiento para sintonizar, con el método de
Ziegler-Nichols, el lazo PID externo agregado a
[`ulite6_arm_bringup/scripts/ulite6_real_driver.py`](ulite6_arm_bringup/scripts/ulite6_real_driver.py)
para el **UFactory Lite 6 real**.

## Por qué existe este lazo

El firmware del Lite 6 controla el seguimiento de cada articulación con un
servo interno cuyas ganancias UFactory no expone (ni por SDK ni por ROS2).
`ulite6_real_driver.py` envía posiciones en modo servo (`set_servo_angle_j`,
100 Hz) en lazo abierto: manda el setpoint deseado y confía en el control
interno del brazo para seguirlo, sin corregir el error en tiempo real desde
ROS.

Para tener un lazo de control ajustable de verdad sobre el robot físico, se
agregó una corrección PID en Python dentro de `_run_trajectory`, por
articulación (`joint1`..`joint6`):

```
error      = q_deseado - posicion_real     # self.arm.angles
integral   = clamp(integral + error*periodo, -i_clamp, i_clamp)
derivada   = (error - error_anterior) / periodo
q_comando  = q_deseado + kp*error + ki*integral + kd*derivada
```

Este es el **único** punto del sistema donde se puede sintonizar un PID
sobre hardware real (el servo interno del firmware no es accesible).

## Parámetros

En [`ulite6_arm_bringup/config/ulite6_real_driver.yaml`](ulite6_arm_bringup/config/ulite6_real_driver.yaml):

```yaml
pid_kp: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]        # orden: joint1..joint6
pid_ki: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_kd: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_i_clamp: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]   # rad, anti-windup del termino integral
```

## Método de relé (Åström–Hägglund)

Dado que el método clásico de escalón (P puro, buscar `Ku` subiendo la
ganancia) choca con `max_joint_step` antes de mostrar una oscilación
sostenida (ver mas abajo), se implementó tambien el método de relé: en vez
de subir la ganancia hasta la inestabilidad real, se reemplaza el PID por
un controlador de rele con histéresis para ESA articulación (las demás
quedan quietas):

```
error = centro - posicion_real
si error > histeresis:  estado = +1
si error < -histeresis: estado = -1
(si no, se mantiene el estado anterior -- banda muerta)
q_comando = centro + estado * amplitud
```

Esto genera un ciclo límite acotado por diseño (nunca diverge), del cual
se mide la amplitud `a` y el período `Tu` para calcular
`Ku = 4*amplitud / (pi*a)`. Parámetros en
`ulite6_real_driver.yaml`/`ros2 param set`:

```yaml
relay_joint_index: -1     # 0-5 = articulacion activa, -1 = desactivado
relay_amplitude_deg: 1.0  # grados; DEBE ser mayor a relay_hysteresis_deg
relay_hysteresis_deg: 2.0 # grados; banda muerta contra ruido/chattering
```

**Importante:** `2 * relay_amplitude` no puede violar `max_joint_step`
(cada conmutación es un salto de esa magnitud); el driver recorta la
amplitud automáticamente si eso pasa. Y `relay_amplitude` **debe ser mayor**
que `relay_hysteresis_deg` -- si la histéresis es mayor, el relé se
"atasca" en un lado apenas se mueve y nunca oscila.

### Resultado en joint1: sin oscilación limpia, ni con más resolución

- Con `amplitud=1° / histéresis=2°` (histéresis > amplitud): se atascó,
  cero oscilación
  ([`relay_histeresis_mayor_amplitud_atascado.png`](PID_TUNING_graficas/joint1/relay_histeresis_mayor_amplitud_atascado.png)).
- Con `amplitud=1° / histéresis=0°` (sin histéresis): conmuta en **cada
  muestra** (~20 ms) -- el joint sigue el comando casi instantáneamente,
  esto es el propio lazo a 100 Hz cruzando cero cada tick, no el período
  mecánico real
  ([`relay_sin_histeresis_chattering.png`](PID_TUNING_graficas/joint1/relay_sin_histeresis_chattering.png)).
- Se relajó `max_joint_step` a `0.15` (temporalmente, solo en
  `ros2 param set`, nunca en el yaml) para poder usar `amplitud=5°`, y se
  subió `joint_state_rate` a `200 Hz` (permanente, en el yaml) para medir
  con más resolución. Resultado: sigue siendo irregular -- período entre
  picos con media `50 ms`, desvío estándar `36 ms` (casi tan grande como
  la media), rango de `9 ms` a `100 ms`
  ([`relay_amplitud5deg_200hz_irregular.png`](PID_TUNING_graficas/joint1/relay_amplitud5deg_200hz_irregular.png)).
  No es ruido de muestreo (ya se midió a 200 Hz) -- es una oscilación
  genuinamente caótica, no el ciclo límite limpio y periódico que asume el
  método. Más probable: no-linealidades mecánicas reales (backlash,
  fricción estática/stiction) en el reductor de la articulación, tipicas
  de brazos con reductor armónico, que rompen el supuesto de dinámica casi
  lineal detrás de Ziegler-Nichols (clásico o de relé).

**Conclusión:** ni el método de escalón ni el de relé lograron medir un
`Ku`/`Tu` confiable en este hardware. Ver la sección "Resultados por
articulación" para el criterio final adoptado (`kp=0.5` para las
articulaciones ya probadas, elegido por ser el mayor valor sin ambigüedad
en vez de una estimación de Z-N).

Por defecto las cuatro están en `0.0`: **sin corrección**, streaming en
lazo abierto igual que antes de agregar este lazo. Si se usa `pid_ki > 0`
para alguna articulación, hay que poner también `pid_i_clamp > 0` para esa
articulación (si queda en `0.0` el anti-windup anula el término integral).

El límite de seguridad existente `max_joint_step` se sigue aplicando sobre
el comando **ya corregido**: si el PID pide un salto mayor al permitido
entre dos ticks, la trayectoria se aborta en vez de mover el brazo de
forma brusca.

### Fix necesario: `report_type='real'`

Al probar sobre hardware se encontró que `self.arm.angles` (la posición
real usada como retroalimentación del PID) no se actualizaba cada tick:
quedaba "congelada" ~150-200 ms y saltaba de golpe, disparando abortos de
`max_joint_step` espurios incluso con ganancias bajas. La causa: `XArmAPI`
usa por defecto `report_type='rich'` (reporte con info extra de
colisión/FT/CGPIO, que se actualiza mucho más lento). Se cambió a
`report_type='real'` (canal liviano de alta frecuencia, pensado para
streaming en tiempo real) en la conexión:

```python
self.arm = XArmAPI(ip, is_radian=True, do_not_open=True, report_type='real')
```

Esto es imprescindible para que el lazo PID a 100 Hz tenga una
retroalimentación real a esa frecuencia; sin este fix, cualquier ganancia
distinta de 0 puede abortar de forma espuria.

## Herramientas de diagnóstico: saturar en vez de abortar, y filtro

Aun con el fix de `report_type`, al subir `pid_kp` (≥1.5) aparecía un
patrón repetido: subida casi monótona con **una sola** muestra fuera de
tendencia, seguida de un salto grande que disparaba `max_joint_step` y
abortaba la trayectoria -- antes de que una oscilación sostenida (si
existía) tuviera tiempo de manifestarse. Se agregaron dos parámetros a
`ulite6_real_driver.py` para diagnosticar esto sin comprometer la
seguridad real del brazo:

```yaml
clamp_instead_of_abort: false   # true = saturar en vez de abortar
feedback_filter_window: 1       # >1 = promedio movil de N muestras
```

**`clamp_instead_of_abort`**: en vez de abortar toda la trayectoria cuando
un tick pide un salto mayor a `max_joint_step`, recorta ese comando al
máximo permitido y sigue corriendo. El límite de velocidad físico se
sigue respetando siempre (nunca se manda un salto mayor al permitido) --
solo cambia qué pasa cuando se pide más: en vez de frenar todo, se
satura ese tick y se continúa.

**`feedback_filter_window`**: promedio móvil de N muestras de
`self.arm.angles` antes de usarlo en el error del PID/relé (y en el
chequeo de salto). Suaviza el ruido puntual de una sola muestra sin
enmascarar una oscilación real (que persiste en varias muestras
seguidas). Agrega un retardo pequeño (~N/2 ticks) a la retroalimentación.

Con ambos activos en `joint3`, `kp=1.5` dejó de abortar y mostró una
respuesta limpia y amortiguada -- confirmando que los blips previos eran
ruido, no acercamiento real a la inestabilidad. Con `kp=3.0` sí apareció
una oscilación genuinamente sostenida (ver "Resultados por articulación",
sección joint3), lo que permitió por fin medir `Ku`/`Tu` de verdad.

**Importante:** `clamp_instead_of_abort=true` degrada la protección de
seguridad normal (una trayectoria realmente descontrolada quedaría
saturada en el límite de velocidad en vez de abortar) -- solo usarlo
durante una sesión de sintonización con el área despejada y el paro de
emergencia a mano, nunca en un trabajo real. `feedback_filter_window`,
en cambio, puede quedar activo permanentemente (mejora la robustez al
ruido); ver joint3 más abajo, donde `feedback_filter_window=3` terminó
siendo parte de la configuración final.

## Validación offline (ya realizada, antes de tocar hardware)

Antes de probar cualquier ganancia sobre el robot físico, se validó la
lógica del lazo con un harness sin ROS ni hardware
(`/tmp/.../scratchpad/pid_outer_loop_test.py`, no forma parte del paquete):
reproduce las mismas fórmulas contra un modelo aproximado de la dinámica
del brazo (primer orden con límite de velocidad) alimentado con una
trayectoria suave (igual que la spline real, no un salto instantáneo).

Resultado con ganancias bajas (`kp=0.5` y `kp=1.0`, `ki=kd=0`): el error de
seguimiento se reduce respecto al lazo abierto, converge a cero, y el
salto máximo por tick queda muy por debajo de `max_joint_step`. Sin `NaN`
ni divergencia en ningún caso probado (`kp` hasta `5.0`).

Esto confirma que la implementación en sí es correcta y segura con
ganancias bajas, pero es un modelo aproximado — **no reemplaza** la
sintonización sobre el brazo real, cuya dinámica (fricción, inercia,
respuesta real del servo interno) no se conoce con precisión.

## Procedimiento sobre el robot real

**Prerrequisito:** conectividad con el controlador (`ping 192.168.1.163` o
la IP configurada) y el brazo habilitado y sin errores en UFactory Studio
(`http://192.168.1.163:18333`). Área de trabajo despejada y paro de
emergencia a mano durante toda la prueba.

1. **Un joint a la vez.** Para la articulación a sintonizar, dejar
   `pid_ki`/`pid_kd` en `0` y solo variar `pid_kp` en
   `ulite6_real_driver.yaml`.

2. **Escalón de posición.** Mandar un solo punto de trayectoria a esa
   articulación (trayectoria de un punto, mismo patrón que
   `ulite6_move_to_p0.py`) y registrar `/joint_states` (posición vs.
   tiempo) con `ros2 topic echo --csv` o `ros2 bag record`.

3. **Buscar `Ku`.** Subir `pid_kp` de a poco, repitiendo el escalón, hasta
   que la respuesta oscile de forma sostenida y con amplitud constante
   (ni crece ni decae). Esa ganancia es `Ku`. Medir el período de esa
   oscilación en el registro: `Tu`.

   **Limitación estructural encontrada:** `max_joint_step` (el límite de
   seguridad) puede abortar la trayectoria justo cuando la oscilación
   empieza a crecer, antes de completar ni un ciclo — en la práctica nunca
   se llega a ver una oscilación *sostenida* con amplitud constante, el
   propio mecanismo de seguridad la corta. Si esto pasa (varios `kp`
   seguidos abortan con "salto de X rad en un tick" apenas empieza a subir
   la ganancia, sin llegar a una oscilación limpia y medible), no forzar
   más intentos cerca del límite: tomar el último `kp` estable como cota
   inferior y el primero que abortó como cota superior de `Ku`, y seguir
   con la fila **P** de la tabla del paso 4 (`Kp=0.5·Ku`, sin `Ti`/`Td`) en
   vez de PI/PID completo — no tiene sentido calcular `Ti`/`Td` a partir de
   un `Tu` no medido o medido con 1-2 muestras (no es confiable, y ROS2
   generalmente muestrea /joint_states mucho más lento que el lazo interno
   a 100 Hz). Aplicar ademas el margen de seguridad del paso 6 sobre ese
   resultado antes de darlo por final.

   **Protocolo importante:** todos los resets a la posicion base deben
   hacerse con `pid_kp=0` (unico valor probado sin abortos en ningun
   sentido), y todos los escalones de prueba deben ir siempre en el
   **mismo sentido** (p. ej. siempre creciente). Mezclar sentidos entre
   pruebas de distinto `kp` invalida la comparacion: la dinamica real del
   joint puede no ser simetrica (backlash, friccion direccional), y un
   aborto en un sentido no necesariamente predice lo que pasa en el otro.

4. **Aplicar la tabla de Ziegler-Nichols** (ganancia última, lazo cerrado):

   | Controlador | Kp | Ti | Td |
   |---|---|---|---|
   | P | 0.5·Ku | — | — |
   | PI | 0.45·Ku | Tu/1.2 | — |
   | PID | 0.6·Ku | Tu/2 | Tu/8 |

   Convertir a las ganancias del driver: `ki = kp/Ti`, `kd = kp*Td`.
   Actualizar `pid_kp`/`pid_ki`/`pid_kd` (y `pid_i_clamp` si `ki > 0`) para
   esa articulación en `ulite6_real_driver.yaml`.

5. **Repetir por articulación.** joint2/joint3 cargan gravedad y
   joint4-6 no, así que cada una da `Ku`/`Tu` distintos. Hacer la prueba
   cerca de la postura real de trabajo (altura de dibujo/home), porque la
   dinámica cambia con la configuración del brazo.

6. **Afinar y validar en conjunto.** Z-N clásico suele dar sobreimpulso
   alto (~25%); si hay demasiada oscilación en las esquinas del trazo,
   bajar `pid_kp` un 10-20% desde el valor de la tabla. Validar con el
   cuadrado de trabajo (`ulite6_real_verify_work_square.launch.py`) y
   luego con un trabajo real completo
   (`ulite6_real_run_trajectory.launch.py`) a velocidad reducida antes de
   usarlo a velocidad normal.

## Resultados por articulación

### joint1

Gráficas (posición angular vs. tiempo, con su CSV) en
[`PID_TUNING_graficas/joint1/`](PID_TUNING_graficas/joint1/).

Escalón de +15° (0° → ~15.12°), rampa 0.3 s + hold 4 s, todos los resets
con `pid_kp=0`, siempre en el mismo sentido:

| `kp` | Resultado | Gráfica |
|---|---|---|
| 0.5 (antes del fix `report_type`) | Retroalimentación "congelada" ~150-200 ms, salto de golpe -- el bug que motivó el fix. | [`step_kp0.5_bug_report_type.png`](PID_TUNING_graficas/joint1/step_kp0.5_bug_report_type.png) |
| 0.5 | Limpio, sobreamortiguado, overshoot ~0.02°, sin oscilación. | [`step_kp0.5.png`](PID_TUNING_graficas/joint1/step_kp0.5.png) |
| 1.0 | Limpio, con "dither" de alta frecuencia (~25 Hz, ~0.27°) — ruido de cuantización del encoder amplificado, no oscilación mecánica real. | [`step_kp1.0.png`](PID_TUNING_graficas/joint1/step_kp1.0.png) |
| 1.5 | **Abortó** por `max_joint_step`. En el registro se ve una subida limpia y monótona hasta 0.220 rad, **una sola** muestra fuera de tendencia (0.192 rad, un tick de 20 ms), y despues aborta y queda plano. Una sola muestra no es evidencia de oscilación (haría falta ver al menos 2 ciclos completos) -- es mas consistente con una muestra de retroalimentación con ruido/glitch puntual que, a esta ganancia, ya alcanza para disparar el limite de seguridad. No es evidencia confiable de cercania a `Ku`. | [`step_kp1.5_abort.png`](PID_TUNING_graficas/joint1/step_kp1.5_abort.png) |
| 2.0 | También abortó (en el sentido de retorno; no comparable, ver nota de protocolo en el paso 3). | — |

**No se pudo determinar `Ku`/`Tu` con confianza** en este primer intento
(ver limitación estructural del paso 3, y la nota sobre la muestra única
en `kp=1.5` arriba). Se eligió `kp=0.5` como ganancia provisional. Esto se
**revisó más adelante** con las herramientas de diagnóstico (ver abajo).

#### Revisitado con `clamp_instead_of_abort` + `feedback_filter_window=3`

Igual que en joint3, con las herramientas de diagnóstico activas se pudo
completar la búsqueda de verdad:

| `kp` | Resultado | Gráfica |
|---|---|---|
| 1.5 | Ya no aborta: limpio, sin oscilación. | [`step_kp1.5_clamp_filtro_limpio.png`](PID_TUNING_graficas/joint1/step_kp1.5_clamp_filtro_limpio.png) |
| 3.0 | Oscilación sostenida durante todo el streaming (~4s). `Tu≈0.081s` (media de 46 picos suavizados, mediana 0.0797s, desvío 0.015s). Amplitud pico-a-pico entre `0.10` y `0.15 rad`, sin decaer. | [`step_kp3.0_clamp_filtro_sostenida.png`](PID_TUNING_graficas/joint1/step_kp3.0_clamp_filtro_sostenida.png) |

`Ku≈3.0` (igual que joint3). Fila P de Z-N: `Kp=0.6·Ku=1.8`.

| Config | Resultado | Gráfica |
|---|---|---|
| `kp=1.8`, con clamp+filtro | Amortigua solo, overshoot `5.4%`, asienta perfectamente plano (rango=0.0). | [`step_kp1.8_ZN_P_only_clamp.png`](PID_TUNING_graficas/joint1/step_kp1.8_ZN_P_only_clamp.png) |
| **`kp=1.8`, solo filtro (modo producción, sin clamp)** | Sin abortar. Overshoot **`0.36%`**, asienta perfectamente plano. | [`step_kp1.8_FINAL_filtro3.png`](PID_TUNING_graficas/joint1/step_kp1.8_FINAL_filtro3.png) |

**Ganancia final: `kp=1.8`, `ki=kd=0`, con `feedback_filter_window=3`
permanente.** Reemplaza el `kp=0.5` conservador anterior.

```yaml
pid_kp: [1.8, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_ki: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_kd: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_i_clamp: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
feedback_filter_window: 3
```

### joint2

Gráficas en [`PID_TUNING_graficas/joint2/`](PID_TUNING_graficas/joint2/).

Escalón de +15° (0.688° → ~15.69°), mismo protocolo que joint1 (reset con
`pid_kp=0`, siempre en el mismo sentido, `joint1` ya fijo en `kp=0.5`
durante estas pruebas):

| `kp` | Resultado | Gráfica |
|---|---|---|
| 0.5 | Limpio, sin overshoot (asienta exacto en el objetivo), sin oscilación. | [`step_kp0.5.png`](PID_TUNING_graficas/joint2/step_kp0.5.png) |
| 1.0 | Limpio, overshoot leve (~0.68°), con el mismo "dither" de cuantización al asentarse (~25 Hz, ~0.24°). | [`step_kp1.0.png`](PID_TUNING_graficas/joint2/step_kp1.0.png) |
| 1.5 | **Abortó** por `max_joint_step`, mismo patrón que joint1: subida limpia y monótona hasta 0.112 rad, **una sola** muestra fuera de tendencia (0.106 rad), salta a 0.157 rad y ahí aborta. Igual que en joint1, una sola muestra no alcanza para confirmar oscilación real -- mas probable que sea una muestra de retroalimentación con ruido puntual. | [`step_kp1.5_abort.png`](PID_TUNING_graficas/joint2/step_kp1.5_abort.png) |

Mismo resultado que `joint1`: tampoco se pudo confirmar `Ku`/`Tu` en el
primer intento (a pesar de que joint2 carga gravedad y se esperaba una
dinámica distinta). `kp=0.5` provisional, **revisado más adelante**.

#### Revisitado con `clamp_instead_of_abort` + `feedback_filter_window=3`

| `kp` | Resultado | Gráfica |
|---|---|---|
| 1.5 | Limpio, sin oscilación. | [`step_kp1.5_clamp_filtro_limpio.png`](PID_TUNING_graficas/joint2/step_kp1.5_clamp_filtro_limpio.png) |
| 3.0 | Oscilación sostenida durante todo el streaming. `Tu≈0.084s` (media de 46 picos suavizados, mediana 0.0814s). | [`step_kp3.0_clamp_filtro_sostenida.png`](PID_TUNING_graficas/joint2/step_kp3.0_clamp_filtro_sostenida.png) |
| 2.75 | También sostenida, muy similar a `kp=3.0` -- `Ku` no baja de ahí. | [`step_kp2.75_clamp_filtro_sostenida.png`](PID_TUNING_graficas/joint2/step_kp2.75_clamp_filtro_sostenida.png) |

`Ku≈3.0` (igual que joint1/joint3). Fila P de Z-N: `Kp=0.6·Ku=1.8`.

| Config | Resultado | Gráfica |
|---|---|---|
| `kp=1.8`, con clamp+filtro | Amortigua solo, asienta plano. | [`step_kp1.8_ZN_P_only_clamp.png`](PID_TUNING_graficas/joint2/step_kp1.8_ZN_P_only_clamp.png) |
| **`kp=1.8`, solo filtro (modo producción, sin clamp)** | Sin abortar. Overshoot **`4.93%`**, asienta perfectamente plano (rango=0.0). | [`step_kp1.8_FINAL_filtro3.png`](PID_TUNING_graficas/joint2/step_kp1.8_FINAL_filtro3.png) |

**Ganancia final: `kp=1.8`, `ki=kd=0`, con `feedback_filter_window=3`
permanente.** Reemplaza el `kp=0.5` conservador anterior. Los tres joints
probados hasta ahora (1, 2, 3) convergieron al mismo `Ku≈3.0` y a la misma
ganancia final `kp=1.8`.

```yaml
pid_kp: [1.8, 1.8, 0.0, 0.0, 0.0, 0.0]
pid_ki: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_kd: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_i_clamp: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
feedback_filter_window: 3
```

### joint3

Gráfica en [`PID_TUNING_graficas/joint3/`](PID_TUNING_graficas/joint3/).

Escalón de +15° (4.399° → ~19.4°), mismo protocolo (reset con `pid_kp=0`,
`joint1`/`joint2` ya fijos en `kp=0.5`), pero con captura mas larga (12s,
antes 6s) y a `joint_state_rate=200Hz` (antes 50Hz) para poder ver
cualquier oscilación residual con claridad -- no solo el "dither" de
cuantización de alta frecuencia que se veía en `kp=1.0` de joint1/joint2:

| `kp` | Resultado | Gráfica |
|---|---|---|
| 0.5 | Limpio: en los 1851 muestras de la zona asentada (`t>=3s` de 12s totales) la posición es **perfectamente constante** (rango = 0.0 rad, ni un solo tick de dither), asienta casi exacto en el objetivo (`0.338617` vs `0.338576` rad). Igual de limpio que joint1/joint2 a esta ganancia. | [`step_kp0.5.png`](PID_TUNING_graficas/joint3/step_kp0.5.png) |
| 1.5 | **Abortó** (0.32s), mismo patrón que joint1/joint2: subida casi monótona con **un solo** blip (0.180→0.171 rad) antes de seguir subiendo al pico (0.244 rad) y abortar en 0.218 rad. | [`step_kp1.5_abort.png`](PID_TUNING_graficas/joint3/step_kp1.5_abort.png) |
| 3.0 | **Abortó** aún mas rapido (0.23s, con menos recorrido que kp=1.5): subida con un blip (0.0959→0.0939 rad) y pico de sobreimpulso (0.1597 rad) antes de abortar en 0.1346 rad -- muy lejos del objetivo (0.339 rad). | [`step_kp3.0_abort.png`](PID_TUNING_graficas/joint3/step_kp3.0_abort.png) |

Con `kp=0.5` como criterio provisional (igual que joint1/joint2), pero
antes de cerrar se retomó la búsqueda de `Ku`/`Tu` en joint3 con dos
herramientas nuevas en `ulite6_real_driver.py` (ver "Herramientas de
diagnóstico" abajo): **saturar en vez de abortar** y **filtrar la
retroalimentación**. El resultado cambió la conclusión completa.

#### Con `clamp_instead_of_abort=true` + `feedback_filter_window=3`

| `kp` | Resultado | Gráfica |
|---|---|---|
| 1.5 | Ya **no aborta**. Sube limpio (sin ningún blip), overshoot chico (`0.342` vs asentado `0.3386`, ≈0.2°), amortigua y se asienta **perfectamente plano** (rango=0.0 en 1811 muestras). Confirma que los blips que abortaban antes eran ruido puntual, no acercamiento real a la inestabilidad. | [`step_kp1.5_clamp_filtro_limpio.png`](PID_TUNING_graficas/joint3/step_kp1.5_clamp_filtro_limpio.png) |
| 3.0 | **Oscilación sostenida real** durante los ~4.2s completos del streaming (no se amortigua sola -- se corta porque termina la trayectoria). Con suavizado (media móvil de 45ms) y detección de picos: `Tu≈0.087s` (media de 41 picos, mediana 0.085s, desvío 0.016s). Amplitud pico-a-pico crece levemente con el tiempo (`0.126→0.150 rad` en 4s) → `kp=3.0` está en o apenas por encima de `Ku`. | [`step_kp3.0_clamp_filtro_sostenida.png`](PID_TUNING_graficas/joint3/step_kp3.0_clamp_filtro_sostenida.png) / [zoom](PID_TUNING_graficas/joint3/step_kp3.0_clamp_filtro_sostenida_zoom.png) |

Con `Ku≈3.0`, `Tu≈0.087s`, tabla de Z-N (PID completo):
`Kp=0.6·Ku=1.8`, `Ti=Tu/2=0.0435s → ki=Kp/Ti≈41.4`, `Td=Tu/8≈0.0109s → kd=Kp·Td≈0.0196`.

- **Solo `kp=1.8` (`ki=kd=0`)**: converge solo, overshoot `≈18.7%` (típico de la
  fila P de Z-N), asienta casi exacto (`0.338584` vs `0.338576`).
  [`step_kp1.8_ZN_P_only.png`](PID_TUNING_graficas/joint3/step_kp1.8_ZN_P_only.png)
- **PID completo** (`kp=1.8, ki=41.4, kd=0.0196, i_clamp=0.005`): **empeora** --
  oscila sin amortiguar durante todo el streaming, igual que `kp=3.0` puro.
  El término integral, combinado con el retardo de fase que agrega el
  filtro de retroalimentación, empuja el lazo hacia la inestabilidad en
  vez de mejorarlo. Se descartó.
  [`step_ZN_PID_completo_oscila.png`](PID_TUNING_graficas/joint3/step_ZN_PID_completo_oscila.png)

#### Validación en modo de producción (sin clamp, con y sin filtro)

`kp=1.8` con `ki=kd=0` se volvió a probar SIN las herramientas de
diagnóstico, para confirmar que sea seguro en el modo real (abort activo):

| Configuración | Resultado | Gráfica |
|---|---|---|
| Sin filtro (`feedback_filter_window=1`), abort normal | **Abortó** -- confirma que `kp=1.8` solo funcionaba gracias al filtro/clamp, no porque sea intrínsecamente seguro con la configuración original. | [`step_kp1.8_sin_filtro_abort.png`](PID_TUNING_graficas/joint3/step_kp1.8_sin_filtro_abort.png) |
| **Con filtro (`feedback_filter_window=3`), abort normal (sin clamp)** | Sin abortar. Overshoot **`1.66%`** (mejor que con clamp+filtro juntos), asienta **perfectamente plano** (rango=0.0 en 1610 muestras). Mejor resultado de toda la sesión. | [`step_kp1.8_FINAL_filtro3.png`](PID_TUNING_graficas/joint3/step_kp1.8_FINAL_filtro3.png) |

**Ganancia final: `kp=1.8`, `ki=kd=0`, con `feedback_filter_window=3`
permanente** (ya no solo de diagnóstico -- pasa a ser parte de la
configuración normal) y `clamp_instead_of_abort=false` (el abort de
seguridad se mantiene activo). Mucho mejor desempeño que el `kp=0.5`
conservador de joint1/joint2, alcanzado gracias a medir `Ku`/`Tu` de
verdad en vez de conformarse con una cota conservadora.

```yaml
pid_kp: [0.5, 0.5, 1.8, 0.0, 0.0, 0.0]
pid_ki: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_kd: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_i_clamp: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
feedback_filter_window: 3
clamp_instead_of_abort: false
```

```yaml
pid_kp: [0.5, 0.5, 0.5, 0.0, 0.0, 0.0]
pid_ki: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_kd: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_i_clamp: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
```

### joint4

Gráficas en [`PID_TUNING_graficas/joint4/`](PID_TUNING_graficas/joint4/).
Escalón de +15° (2.747° → ~17.75°), protocolo completo con
`clamp_instead_of_abort` + `feedback_filter_window=3` directamente (sin
pasar por la etapa "sin herramientas" de joint1-3):

| `kp` | Resultado | Gráfica |
|---|---|---|
| 1.5 | Limpio, sin oscilación. | [`step_kp1.5_clamp_filtro_limpio.png`](PID_TUNING_graficas/joint4/step_kp1.5_clamp_filtro_limpio.png) |
| 3.0 | Oscilación sostenida durante todo el streaming. `Tu≈0.0845s` (media de 46 picos suavizados, mediana 0.0813s) -- consistente con joint1/2/3. | [`step_kp3.0_clamp_filtro_sostenida.png`](PID_TUNING_graficas/joint4/step_kp3.0_clamp_filtro_sostenida.png) |

`Ku≈3.0` (cuarto joint seguido con el mismo valor). Fila P de Z-N:
`Kp=0.6·Ku=1.8`.

| Config | Resultado | Gráfica |
|---|---|---|
| `kp=1.8`, con clamp+filtro | Amortigua casi sin overshoot visible. | [`step_kp1.8_ZN_P_only_clamp.png`](PID_TUNING_graficas/joint4/step_kp1.8_ZN_P_only_clamp.png) |
| **`kp=1.8`, solo filtro (modo producción, sin clamp)** | Sin abortar. Overshoot **`1.41%`**, asienta perfectamente plano (rango=0.0). | [`step_kp1.8_FINAL_filtro3.png`](PID_TUNING_graficas/joint4/step_kp1.8_FINAL_filtro3.png) |

**Ganancia final: `kp=1.8`, `ki=kd=0`** (con `feedback_filter_window=3`
ya permanente). Cuarto joint seguido que converge a `Ku≈3.0` / `kp=1.8`.

```yaml
pid_kp: [1.8, 1.8, 1.8, 1.8, 0.0, 0.0]
pid_ki: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_kd: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_i_clamp: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
feedback_filter_window: 3
```

### joint5

Gráficas en [`PID_TUNING_graficas/joint5/`](PID_TUNING_graficas/joint5/).
Escalón de +15° (-82.66° → ~-67.66°):

| `kp` | Resultado | Gráfica |
|---|---|---|
| 1.5 | Converge, pero con algo más de "dither" cerca del pico que joint1-4 (no llega a abortar). | [`step_kp1.5_clamp_filtro.png`](PID_TUNING_graficas/joint5/step_kp1.5_clamp_filtro.png) |
| 3.0 | Oscilación sostenida durante todo el streaming. `Tu≈0.088s` (media de 44 picos suavizados, mediana 0.0854s) -- consistente con joint1-4. | [`step_kp3.0_clamp_filtro_sostenida.png`](PID_TUNING_graficas/joint5/step_kp3.0_clamp_filtro_sostenida.png) |

`Ku≈3.0` (quinto joint seguido con el mismo valor). Fila P de Z-N:
`Kp=0.6·Ku=1.8`.

| Config | Resultado | Gráfica |
|---|---|---|
| `kp=1.8`, con clamp+filtro | Amortigua sin overshoot visible. | [`step_kp1.8_ZN_P_only_clamp.png`](PID_TUNING_graficas/joint5/step_kp1.8_ZN_P_only_clamp.png) |
| **`kp=1.8`, solo filtro (modo producción, sin clamp)** | Sin abortar. Overshoot **`12.5%`** (mayor que joint1-4: hay un breve tren de oscilación amortiguada visible antes de asentar), pero se asienta perfectamente plano (rango=0.0). | [`step_kp1.8_FINAL_filtro3.png`](PID_TUNING_graficas/joint5/step_kp1.8_FINAL_filtro3.png) |

**Ganancia final: `kp=1.8`, `ki=kd=0`.** Mismo `Ku` que los demás joints,
pero el overshoot en modo producción es notablemente mayor (`12.5%` vs
`0.36-4.93%` en joint1-4) -- si en el trazo real se ve demasiada
oscilación en las esquinas, este es el primer candidato para bajar un
poco la ganancia (p. ej. `kp≈1.4-1.5`).

```yaml
pid_kp: [1.8, 1.8, 1.8, 1.8, 1.8, 0.0]
pid_ki: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_kd: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_i_clamp: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
feedback_filter_window: 3
```

### joint6

Se intentó el mismo protocolo: `kp=1.5` limpio, `kp=3.0` con oscilación
sostenida (`Tu≈0.082s`, `Ku≈3.0`, sexto joint consistente con el resto),
pero al validar `kp=1.8` en modo producción (solo filtro, sin clamp)
**abortó** de forma reproducible (dos intentos, "salto de 0.050 rad" --
justo en el límite, a diferencia de joint1-5 que sí pasaron esta
validación). No se investigó más a fondo ni se bajó la ganancia para
buscar un valor que sí pase, porque **joint6 no se usa en la práctica**
(la muñeca de rotación final no participa en los trabajos de dibujo
actuales) -- no vale la pena el riesgo/tiempo de seguir ajustando algo
que no se ejercita.

**Se dejó sin sintonizar**: `kp=0.0` (comportamiento original, streaming
en lazo abierto sin corrección). Si en el futuro joint6 pasa a usarse
(por ejemplo, agregando rotación de muñeca al trazo), retomar el
protocolo desde acá -- probar `kp` más bajo que 1.8 (p. ej. 1.5) o
investigar por qué el margen de este joint es más ajustado que el resto.

```yaml
pid_kp: [1.8, 1.8, 1.8, 1.8, 1.8, 0.0]
pid_ki: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_kd: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_i_clamp: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
```

## Validación con un trabajo real (`ulite6_verify_work_square.py`)

Con `kp=1.8` en 5 joints simultáneos y `feedback_filter_window=3`,
`ulite6_verify_work_square.launch.py` (53 puntos, 57s, recorriendo el
perímetro completo del cuadrado de trabajo) **abortó** a los ~30s con el
mismo error de siempre ("salto de X rad en un tick"). Esto no apareció en
ninguna de las pruebas de sintonización porque esas fueron de **un joint a
la vez, unos pocos segundos** -- con 5 lazos activos en paralelo durante
mucho más tiempo, la exposición acumulada al mismo evento raro de ruido
puntual aumenta bastante.

**Se descartó agregar `kd`** (sugerido inicialmente) porque el término
derivativo es matemáticamente el más sensible a un salto de una sola
muestra (`kd × Δerror / periodo`, con `periodo=0.01s` eso amplifica ×100
cualquier salto puntual) -- ya vimos en joint3 que sumar `ki`/`kd`
empeora la respuesta en vez de mejorarla.

**Fix aplicado: `feedback_filter_window` de 3 a 5.** Con este cambio,
`ulite6_verify_work_square.py` completó las 53 posiciones / 57s sin
abortar (`"Trayectoria completada"`), con el robot terminando sano
(`error_code=0`) en p1, como se espera de ese nodo.

```yaml
feedback_filter_window: 5   # antes 3
```

**Importante:** este es el primer trabajo con motion coordinado en 5
joints validado con las ganancias finales. Antes de correr un trabajo de
dibujo real completo (`ulite6_real_run_trajectory.launch.py`, con más
contornos y más tiempo total que el cuadrado de verificación), conviene
probarlo primero en simulación y despues sobre el robot real con
cuidado, dado que un trabajo de dibujo tipico puede correr bastante mas
tiempo que estos 57s.

## Reducción final a `kp=1.5` por oscilación observada en movimiento real

Con `kp=1.8` funcionando (sin abortar, tras subir el filtro a 5), se
observó oscilación visible en el movimiento real del brazo. `kp=1.8`
corresponde a `0.6·Ku` (fila "PID" de Z-N, la más agresiva); durante la
búsqueda de `Ku` ya se había probado `kp=1.5` (`0.5·Ku`, fila "P") en los
5 joints y en todos dio limpio, sin oscilación (ver secciones por
articulación arriba) -- no hizo falta un valor nuevo, solo bajar al que
ya se sabía que funcionaba mejor.

**Ganancia final definitiva: `kp=1.5` en los 5 joints (`ki=kd=0`).**
Validado de nuevo con `ulite6_verify_work_square.py` completo (57s, 5
joints simultáneos): completó sin abortar, robot sano.

### Experimento aislado: ¿ayuda `kd` solo (sin `ki`)?

Antes de descartar `kd` del todo, se probó aislado de `ki` (que en
joint3 se sospechaba el mayor responsable de la inestabilidad): `joint1`
con `kp=1.5, kd=0.0196, ki=0`. Comparando la zona ya asentada
(`t=1.8-3.0s`) contra el mismo joint sin `kd`:

| Config | Rango de variación en la zona asentada |
|---|---|
| `kp=1.5`, sin `kd` | `0.00011 rad` (practicamente cero) |
| `kp=1.5` + `kd=0.0196` | `0.0897 rad` (~800x mas) |

`kd` empeora la respuesta de forma dramática incluso aislado de `ki` --
confirma que el término derivativo es fundamentalmente incompatible con
el ruido de retroalimentación de este sistema (amplifica cualquier salto
de una sola muestra ×100, ver más arriba).

Se probó una tercera combinación para descartar del todo: `kp=2.4`
(entre `1.5` y `Ku=3.0`) `+ kd=0.0196`. Tampoco funcionó -- oscilación
sostenida con patrón de "batido" (la amplitud sube y baja) durante
**más de 3 segundos** (`rango≈0.126 rad` entre `t=1.8` y `4.8s`) antes de
recién asentarse cerca de `t=8s`. Mucho peor que `kp=1.8` puro (sin
`kd`), que se asienta en menos de 1 segundo.
([`step_kp2.4_kd0.0196_empeora.png`](PID_TUNING_graficas/joint1/step_kp2.4_kd0.0196_empeora.png))

**Se descarta `kd` por completo, en cualquier combinación probada
(`kp=1.5`, `kp=2.4`, y el PID completo de joint3 con `kp=1.8`), para
este robot.**

```yaml
pid_kp: [1.5, 1.5, 1.5, 1.5, 1.5, 0.0]
pid_ki: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_kd: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_i_clamp: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
feedback_filter_window: 5
clamp_instead_of_abort: false
```

## Ganancia final definitiva: PI (`kp=1.35`, `ki=22.43`)

A diferencia de `kd`, el término integral **sí ayudó**. Se probó
`kp=1.35, ki=22.43` (fila "PI" de Z-N: `Kp=0.45·Ku`, `Ti=Tu/1.2`,
`ki=Kp/Ti`), sin `kd`, en `joint1`:

| Config | Overshoot | Rango en zona asentada |
|---|---|---|
| Con clamp+filtro | `6.0%` | `0.0001-0.0007 rad` (estable) |
| **Solo filtro (modo producción)** | `5.3%` | `0.00017 rad` (practicamente cero) |

([`step_kp1.35_ki22.43_clamp.png`](PID_TUNING_graficas/joint1/step_kp1.35_ki22.43_clamp.png) /
[`step_kp1.35_ki22.43_FINAL.png`](PID_TUNING_graficas/joint1/step_kp1.35_ki22.43_FINAL.png))

Se aplicó a los 5 joints (`pid_i_clamp=0.005` para evitar windup del
integrador) y se validó con `ulite6_verify_work_square.py` completo (53
puntos, 57s, 5 joints simultáneos): **completó sin abortar**, robot sano.

**Esta es la ganancia final definitiva**, mejor que el `kp=1.5` puro
(P-only) porque el término integral elimina el error de estado
estacionario sin reintroducir el ruido/inestabilidad que sí causaba
`kd`.

```yaml
pid_kp: [1.35, 1.35, 1.35, 1.35, 1.35, 0.0]
pid_ki: [22.43, 22.43, 22.43, 22.43, 22.43, 0.0]
pid_kd: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
pid_i_clamp: [0.005, 0.005, 0.005, 0.005, 0.005, 0.0]
feedback_filter_window: 5
clamp_instead_of_abort: false
```

## Estado actual

- [x] Lazo PID externo implementado en `ulite6_real_driver.py`, desactivado
      por defecto (`pid_kp=pid_ki=pid_kd=0.0`).
- [x] Fix `report_type='real'` aplicado (necesario para que la
      retroalimentación sea compatible con el lazo a 100 Hz).
- [x] Validación offline de la lógica (sin hardware) con ganancias bajas.
- [x] `joint1` sintonizado sobre el robot real: `kp=0.5` (mayor valor sin
      ambigüedad; no se pudo confirmar `Ku`/`Tu`, ver arriba).
- [x] `joint2` sintonizado sobre el robot real: `kp=0.5` (mismo resultado
      que joint1).
- [x] Método de relé implementado y probado en `joint1` (`relay_joint_index`,
      `relay_amplitude_deg`, `relay_hysteresis_deg`) -- tampoco dio una
      oscilación limpia (ver sección "Método de relé"): oscilación
      irregular/caótica, probablemente por backlash/fricción real del
      reductor, no por ruido de medición.
- [x] Herramientas `clamp_instead_of_abort` y `feedback_filter_window`
      implementadas -- permitieron confirmar que los abortos tempranos
      con `pid_kp` alto eran por ruido puntual, no por acercarse a `Ku`.
- [x] `joint3` sintonizado sobre el robot real con `Ku`/`Tu` medidos de
      verdad (`Ku≈3.0`, `Tu≈0.087s`): ganancia final **`kp=1.8`**
      (`ki=kd=0`, fila P de Z-N; el PID completo con `ki≈41` empeoró la
      respuesta), con `feedback_filter_window=3` permanente. Mucho mejor
      desempeño que el `kp=0.5` conservador de joint1/joint2.
- [x] `joint1` revisitado con `Ku`/`Tu` medidos (`Ku≈3.0`, `Tu≈0.081s`):
      ganancia final **`kp=1.8`**, overshoot `0.36%` en modo producción
      (solo filtro, sin clamp).
- [x] `joint2` revisitado con `Ku`/`Tu` medidos (`Ku≈3.0`, confirmado
      también con `kp=2.75`; `Tu≈0.084s`): ganancia final **`kp=1.8`**,
      overshoot `4.93%` en modo producción.
- [x] `joint4` sintonizado con `Ku`/`Tu` medidos (`Ku≈3.0`, `Tu≈0.0845s`):
      ganancia final **`kp=1.8`**, overshoot `1.41%` en modo producción.
- [x] `joint5` sintonizado con `Ku`/`Tu` medidos (`Ku≈3.0`, `Tu≈0.088s`):
      ganancia final **`kp=1.8`**, overshoot `12.5%` en modo producción
      (mayor que joint1-4 -- candidato a bajar la ganancia si el trazo
      real muestra demasiada oscilación en las esquinas).
- [x] Los cinco joints probados (1-5) convergieron al mismo `Ku≈3.0`, con
      `feedback_filter_window=3` permanente en `ulite6_real_driver.yaml`.
- [x] `joint6`: `Ku≈3.0` también medido, pero `kp=1.8` abortó de forma
      reproducible en modo producción (a diferencia de joint1-5). Se dejó
      **sin sintonizar** (`kp=0.0`) porque no se usa en la práctica --
      ver nota en la sección "joint6" si en el futuro hace falta.
- [x] Validado con un trabajo real coordinado (`ulite6_verify_work_square.py`,
      5 joints simultáneos, 57s) con `kp=1.8`: abortó con
      `feedback_filter_window=3`, completó sin problemas tras subirlo a `5`.
- [x] **Reducido a `kp=1.5`** (`0.5·Ku`, fila P de Z-N) tras observar
      oscilación visible en movimiento real con `kp=1.8` (`0.6·Ku`) --
      ya se sabía que `1.5` daba limpio en los 5 joints. Validado de
      nuevo con `verify_work_square` completo: sin abortar, robot sano.
- [x] `kd` probado en tres combinaciones (`kp=1.5+kd`, `kp=2.4+kd`, PID
      completo de joint3): siempre empeoró la respuesta. **Descartado por
      completo** para este robot.
- [x] **`ki` sí ayudó**: `kp=1.35, ki=22.43` (fila PI de Z-N, sin `kd`)
      probado en joint1 (overshoot `5.3%` en modo producción, variación
      residual `~0`) y aplicado a los 5 joints. Validado con
      `verify_work_square` completo (57s, 5 joints simultáneos): sin
      abortar, robot sano.
- [x] **Ganancia final definitiva**: aplicada tanto en vivo
      (`ros2 param set`) como guardada permanentemente en
      `ulite6_real_driver.yaml`: `pid_kp: [1.35]*5 + [0.0]`,
      `pid_ki: [22.43]*5 + [0.0]`, `pid_kd=0` en todos,
      `pid_i_clamp: [0.005]*5 + [0.0]`, `feedback_filter_window: 5`,
      `clamp_instead_of_abort: false`.
- [ ] Validar con un trabajo de dibujo completo
      (`ulite6_real_run_trajectory.launch.py`, más contornos y más tiempo
      que el cuadrado de verificación).
