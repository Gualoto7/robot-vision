# Entorno base del Proyecto Integrador Robot-Vision (Parte 1) · entorno base para los equipos
# Ubuntu 22.04 (jammy) + ROS2 Humble + Gazebo (versión emparejada con Humble mediante ros_gz) + OpenCV + cv_bridge
#
# Construcción:  ./construir.sh            (crea la imagen robot-vision:humble con su usuario y UID)
# Ejecución:     ./ejecutar.sh             (sin interfaz)   |   ./ejecutar.sh --gui   (con ventanas X11)
FROM ros:humble-ros-base-jammy

ARG USUARIO=rv
ARG UID=1000
ARG GID=1000
ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    ROS_DOMAIN_ID=42

# Gazebo + puente ROS2, visión (cv_bridge, image_transport), modelado del robot, herramientas y render por software
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-ros-gz \
        ros-humble-cv-bridge \
        ros-humble-image-transport \
        ros-humble-vision-opencv \
        ros-humble-rqt-image-view \
        ros-humble-xacro \
        ros-humble-robot-state-publisher \
        ros-humble-joint-state-publisher \
        ros-humble-teleop-twist-keyboard \
        ros-humble-rosbag2-storage-mcap \
        python3-opencv \
        python3-numpy \
        python3-pip \
        python3-colcon-common-extensions \
        mesa-utils \
        libgl1-mesa-dri \
        libegl1 \
        xvfb \
        ffmpeg \
        sudo \
    && rm -rf /var/lib/apt/lists/*

# Usuario con el mismo UID/GID que el anfitrión, para que los archivos del volumen no queden como root
RUN groupadd -g ${GID} ${USUARIO} 2>/dev/null || true \
    && useradd -m -u ${UID} -g ${GID} -s /bin/bash ${USUARIO} \
    && usermod -aG video ${USUARIO} \
    && echo "${USUARIO} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USUARIO}

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh \
    && echo "source /opt/ros/humble/setup.bash" >> /home/${USUARIO}/.bashrc \
    && echo "[ -f /rv/ros2_ws/install/setup.bash ] && source /rv/ros2_ws/install/setup.bash" >> /home/${USUARIO}/.bashrc

USER ${USUARIO}
WORKDIR /rv
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
