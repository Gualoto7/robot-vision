#!/bin/bash
# Abre un contenedor del entorno base Robot-Vision con esta carpeta (la raíz del entorno) montada en /rv.
# Uso: ./ejecutar.sh [--gui] [orden ...]
#   --gui   comparte la pantalla X11 del anfitrión (Gazebo con interfaz, rqt_image_view)
#   sin orden abre una terminal bash; con orden, la ejecuta y sale
set -e
cd "$(dirname "$0")"
RAIZ="$(cd .. && pwd)"                      # raíz del entorno: docker/ y ros2_ws/
OPCIONES=(--rm -v "$RAIZ":/rv --network host --ipc host -e ROS_DOMAIN_ID=42)

if [ "$1" == "--gui" ]; then
    shift
    xhost +local:docker >/dev/null 2>&1 || true
    OPCIONES+=(-e DISPLAY="$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix:rw)
fi
if [ -d /dev/dri ]; then                    # aceleración gráfica si el anfitrión la tiene
    OPCIONES+=(--device /dev/dri)
    for f in /dev/dri/renderD* /dev/dri/card*; do   # grupos del anfitrión (render, video) para poder abrirla
        [ -e "$f" ] && OPCIONES+=(--group-add "$(stat -c %g "$f")")
    done
fi
if [ -t 0 ]; then
    OPCIONES+=(-it)
fi
docker run "${OPCIONES[@]}" robot-vision:humble "${@:-bash}"
