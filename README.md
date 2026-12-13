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

## Estructura

| Ruta | Contenido |
|---|---|
| `ros2_ws/src/rv_perception/` | `camera_model.py` (modelo pinhole, píxel↔suelo), `lane_detector.py` (líneas y eje), `obstacle_detector.py` (HSV + contornos), `percepcion_node.py`, `interfaz.py` (contrato de mensajes), `config/percepcion.yaml` |
| `ros2_ws/src/rv_control/` | `fsm_rebase.py` (máquina de estados), `pid.py`, `decision_node.py`, `control_node.py`, `metricas_node.py`, `launch/robot_vision.launch.py`, `config/control.yaml` |
| `herramientas/` | `sintetico.py` (imágenes sintéticas con verdad de terreno), `banco_pruebas.py` (comparación de técnicas de la Unidad 2), `sim_lazo_cerrado.py` (lazo cerrado sin Gazebo), `analizar_corridas.py` (métricas), `generar_yaml.py` |
| `config/pista.yaml` | Geometría de la pista y del obstáculo **para medir** (verifique con el mundo de `rv_gazebo`) |
| `resultados/` | CSV y resúmenes de las pruebas |
| `docs/articulo/` | Documento IEEE (LaTeX) y tablas generadas |

## Instalación sobre el entorno base

1. Construya y verifique el entorno base de los docentes (`robot-vision-entorno.zip`):
   ```bash
   cd robot-vision-entorno/docker && ./construir.sh
   ./ejecutar.sh bash /rv/docker/verificar.sh      # debe decir «entorno verificado»
   ```
2. Copie `ros2_ws/src/rv_perception` y `ros2_ws/src/rv_control` de este repositorio sobre los
   paquetes del mismo nombre del entorno base. **Si el `setup.py` del entorno trae nodos de
   ejemplo (`visor_camara`, `avance_constante`), conserve sus líneas en `entry_points`.**
3. Ajuste la cámara del URDF (`rv_description`) a la del diseño, o el YAML a la del URDF:
   altura 0,25 m, inclinación 25° hacia abajo, HFOV 90°, 320×240 (sección `camara` de
   `config/percepcion.yaml`). Ambos deben coincidir: el modelo de cámara convierte píxeles en metros.
4. Compile:
   ```bash
   ./ejecutar.sh --gui
   cd /rv/ros2_ws && colcon build --symlink-install && source install/setup.bash
   ```

## Ejecución

```bash
# Terminal 1: simulación del entorno base
ros2 launch rv_gazebo simulacion.launch.py gui:=true
# Terminal 2: solución del equipo (percepción + decisión + control + métricas)
ros2 launch rv_control robot_vision.launch.py escenario:=E2 metricas:=true
# Terminal 3 (opcional): ver lo que «ve» el robot
ros2 run rqt_image_view rqt_image_view /rv/imagen_depuracion
```

Pruebas de robustez sin tocar el código:
```bash
ros2 param set /percepcion prueba.ruido_sigma 10.0   # ruido gaussiano
ros2 param set /percepcion prueba.ganancia 0.4       # imagen más oscura
```
Para iluminación baja/alta use las variantes del mundo del entorno base.

## Plan de pruebas en Gazebo (Hito 3)

| Esc. | Condición | Repeticiones |
|---|---|---|
| E1 | Iluminación normal, sin obstáculo (1 vuelta) | 5 |
| E2 | Normal, obstáculo en el eje de una recta | 10 |
| E3 | Normal, obstáculo desplazado 8 cm | 5 |
| E4 | Iluminación baja + `ruido_sigma 10` | 5 |
| E5 | Iluminación alta | 5 |
| E6 | Normal + `ruido_sigma 25` | 5 |

Cada corrida genera `resultados/gazebo/<escenario>_<hora>.csv`. Luego:
```bash
python3 herramientas/analizar_corridas.py resultados/gazebo/*.csv --prefijo gazebo
```
Esto produce `resultados/gazebo_resumen.csv` y `docs/articulo/tablas/gazebo.tex`, que el
artículo incluye automáticamente. Si mueve el obstáculo entre corridas, cree junto al CSV un
`.json` con `{"obstaculo": {"x": .., "y": .., "lado_m": 0.1}}`.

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
