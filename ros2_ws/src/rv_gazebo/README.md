# rv_gazebo · pista, obstáculo y lanzador

| Ruta | Contenido |
|---|---|
| `launch/simulacion.launch.py` | `ros2 launch rv_gazebo simulacion.launch.py [gui:=true] [mundo:=pista_ovalada_luz_baja.sdf]` |
| `worlds/` | Pista ovalada con iluminación normal, baja y alta; obstáculo en (0,8; −1,0); vehículo `rv` en (−1,2; −1,0) mirando a +x; cámara cenital |
| `models/pista/` | Plano texturizado: rectas de 3 m, curvas de 1 m de radio en el eje, líneas de 2,5 cm a 60 cm |
| `models/obstaculo/` | Caja roja de 10 cm |
| `config/puente.yaml` | Puente Gazebo ↔ ROS2 |
| `config/pista.yaml` | Medidas de la pista y distancia con signo al eje del carril (útil para medir el error lateral) |
| `scripts/generar_pista.py`, `scripts/generar_mundos.py` | Regeneran la pista con otras medidas y las variantes de iluminación |

Las medidas son de **referencia**; las de la pista física se publican en el AVAC. `/verdad/odometria` es la pose real del simulador: sirve **solo para medir**, nunca para navegar.
