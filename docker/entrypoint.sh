#!/bin/bash
# Prepara el entorno de ROS2 (y el espacio de trabajo, si está compilado) y ejecuta la orden recibida.
set -e
source /opt/ros/humble/setup.bash
if [ -f /rv/ros2_ws/install/setup.bash ]; then
    source /rv/ros2_ws/install/setup.bash
fi
exec "$@"
