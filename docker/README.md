# docker · entorno base

| Archivo | Para qué |
|---|---|
| `Dockerfile`, `entrypoint.sh` | Imagen `robot-vision:humble`: Ubuntu 22.04, ROS2 Humble, Gazebo Fortress, OpenCV y cv_bridge |
| `construir.sh` | Construye la imagen con su UID/GID |
| `ejecutar.sh [--gui] [orden]` | Abre el contenedor con la raíz del entorno en `/rv` |
| `verificar.sh` | Verificación completa (dentro del contenedor: `./ejecutar.sh bash /rv/docker/verificar.sh`) |
| `captura.py`, `mover.py` | Guardan un cuadro de la cámara y mueven el vehículo (los usa `verificar.sh`) |

Instrucciones: `../Guia-Entorno-Base.pdf`.
