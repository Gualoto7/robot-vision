# Robot-Vision · Parte 1: vehículo autónomo guiado solo por cámara (ROS 2 Humble + Gazebo + OpenCV)

Proyecto integrador de Visión por Computador (E-CT-ICO-153), UPS. Equipo: **Gualoto · Macas · Cantos**.

El vehículo sigue una pista negra delimitada por líneas blancas, detecta un obstáculo estático
(caja roja de 10 cm), lo rebasa sin salir de la pista y se reincorpora. La **cámara es el único
sensor de navegación**: `/verdad/odometria` se usa solo en el nodo `metricas` para medir.

```
/camera/image_raw ─► [percepcion] ─► /rv/percepcion ─┬─► [decision] ─► /rv/referencia ─► [control] ─► /cmd_vel
   (Gazebo)            OpenCV                         └──────────────────────────────────►    PID
                                     /rv/imagen_depuracion (anotada)      /rv/estado (FSM)
/verdad/odometria ─► [metricas] ─► resultados/gazebo/*.csv   (solo medición)
```

**Video de evidencia:** https://youtu.be/Xv2Jn38mwrM

## Estructura

Este repositorio es la carpeta completa del **entorno base** (`robot-vision-entorno`) con el trabajo del equipo encima, como pide la guía.

| Ruta | Contenido |
|---|---|
| `docker/`, `LEEME.md`, `Guia-Entorno-Base.pdf` | Entorno base de los docentes (sin cambios) |
| `ros2_ws/src/rv_description/` | Vehículo del entorno base con la **cámara del diseño**: 25 cm de altura, 25° hacia abajo, HFOV 90° (`models/rv_vehiculo/model.sdf`) |
| `ros2_ws/src/rv_gazebo/` | Pista, obstáculo, mundos (luz normal, baja, alta) y puente a ROS 2 del entorno base (sin cambios) |
| `ros2_ws/src/rv_perception/` | `camera_model.py`, `lane_detector.py`, `obstacle_detector.py`, `percepcion_node.py`, `interfaz.py`, `config/percepcion.yaml` (+ ejemplo `visor_camara`) |
| `ros2_ws/src/rv_control/` | `fsm_rebase.py`, `pid.py`, `decision_node.py`, `control_node.py`, `metricas_node.py`, `launch/robot_vision.launch.py`, `config/control.yaml` (+ ejemplo `avance_constante`) |
| `herramientas/` | Imágenes sintéticas, banco de pruebas, simulación de lazo cerrado sin Gazebo, analizador de métricas, figuras, video |
| `config/pista.yaml` | Geometría de la pista y del obstáculo **para medir** (igual al mundo de Gazebo) |
| `resultados/` | CSV, resúmenes y videos de las pruebas |
| `docs/articulo/` | Artículo IEEE (LaTeX y PDF) |

## Cómo ejecutarlo

**A) Laboratorio, WSL2 o máquina virtual** (ver `Proyecto-01_Guia-Maquina-Virtual.pdf` del AVAC):
```bash
rv-git-identidad "Nombre Apellido" usuario@est.ups.edu.ec
rv-recuperar https://github.com/Gualoto7/robot-vision.git     # trae el repo a /rv y compila
ros2 launch rv_control robot_vision.launch.py escenario:=E2 gui:=true
```

**B) Linux con Docker:**
```bash
git clone https://github.com/Gualoto7/robot-vision.git && cd robot-vision/docker
./construir.sh                                   # una vez
./ejecutar.sh --gui
# dentro del contenedor:
cd /rv/ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch rv_control robot_vision.launch.py escenario:=E2 gui:=true
```

El lanzador arranca la simulación **y** los nodos del equipo. Opciones:
`gui:=true|false` · `mundo:=pista_ovalada.sdf | pista_ovalada_luz_baja.sdf | pista_ovalada_luz_alta.sdf` ·
`metricas:=true|false` · `escenario:=E1..E6` (nombre del CSV) · `con_simulacion:=false` si Gazebo ya corre aparte.

Ver lo que «ve» el robot y la vista cenital (otra terminal):
```bash
ros2 run rqt_image_view rqt_image_view /rv/imagen_depuracion
ros2 run rqt_image_view rqt_image_view /camara_cenital/image_raw
```

Ruido para la prueba de robustez, sin tocar el código: `ros2 param set /percepcion prueba.ruido_sigma 10.0`

## Plan de pruebas en Gazebo

| Esc. | Orden | Repeticiones |
|---|---|---|
| E1 | `escenario:=E1_sin_obst` y quitar el obstáculo del mundo (o ignorar su tramo) | 5 |
| E2 | `escenario:=E2` | 10 |
| E3 | `escenario:=E3` con el obstáculo movido 8 cm (`<pose>` del mundo) | 5 |
| E4 | `escenario:=E4 mundo:=pista_ovalada_luz_baja.sdf` + `prueba.ruido_sigma 10.0` | 5 |
| E5 | `escenario:=E5 mundo:=pista_ovalada_luz_alta.sdf` | 5 |
| E6 | `escenario:=E6` + `prueba.ruido_sigma 25.0` | 5 |

Cada corrida (una vuelta, luego Ctrl+C) deja `resultados/gazebo/<escenario>_<hora>.csv`. Luego:
```bash
python3 herramientas/analizar_corridas.py resultados/gazebo/*.csv --prefijo gazebo
```
genera `resultados/gazebo_resumen.csv` y `docs/articulo/tablas/gazebo.tex`. Si mueve el obstáculo, cree junto al CSV un
`.json` con `{"obstaculo": {"x": .., "y": .., "lado_m": 0.1}}`.

## Verlo funcionar sin Gazebo (cualquier PC: Windows, Linux o Mac)

```bash
pip install -r herramientas/requisitos.txt
python herramientas/ver_en_vivo.py                      # E2: obstáculo en el eje
python herramientas/ver_en_vivo.py E4_baja_ruido_obst   # poca luz + ruido
```
Abre una ventana con la cámara del robot (líneas, eje, obstáculo y estado) y el mapa de la pista. `q` para salir.

## Pruebas sin Gazebo (se pueden repetir en cualquier PC con Python 3, OpenCV y NumPy)

```bash
python3 -m pytest -q ros2_ws/src                         # 15 pruebas unitarias
python3 herramientas/banco_pruebas.py --n 15             # comparación de técnicas (Unidad 2)
python3 herramientas/sim_lazo_cerrado.py --repeticiones 5 --video
python3 herramientas/analizar_corridas.py resultados/lazo_cerrado/*.csv --prefijo lazo_cerrado
```

## Parámetros principales

| Parámetro | Valor | Dónde |
|---|---|---|
| Método de segmentación de líneas | `adaptativo` (umbral adaptativo por media, bloque 31, C = −12) | `pista.metodo` |
| Distancia de anticipación | 0,45 m | `pista.x_anticipacion_m` |
| Obstáculo | HSV, rojo H∈[0,10]∪[170,180], S ≥ 100, V ≥ 20, área ≥ 40 px | `obstaculo.*` |
| Inicio del rebase | 0,70 m, 3 cuadros de confirmación | `fsm.d_inicio_m`, `fsm.n_confirmacion` |
| PID | Kp 2,2 · Ki 0,10 · Kd 0,12 · ω máx 1,5 rad/s | `pid.*` |
| Velocidades | 0,18 m/s (seguir) · 0,12 m/s (rebase) | `fsm.v_nominal`, `fsm.v_rebase` |

Los YAML se regeneran desde el código con `python3 herramientas/generar_yaml.py`.

## Integridad académica
Se usaron herramientas de IA (Claude, Anthropic) como apoyo en la redacción y en la
programación; se declara en las referencias del artículo. Cada integrante debe poder explicar
cada línea y cada decisión.
