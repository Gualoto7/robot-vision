#!/bin/bash
# Verificación del entorno base Robot-Vision. Se ejecuta DENTRO del contenedor:
#   ./ejecutar.sh bash /rv/docker/verificar.sh
# Compila el espacio de trabajo, lanza la simulación sin interfaz, mide la cámara del vehículo, guarda un cuadro,
# mueve el vehículo con /cmd_vel, comprueba /odom y ejecuta el nodo de ejemplo de percepción.
# Resultado en /rv/docker/salida/verificacion.txt.
# (sin set -u: el setup.bash de ROS usa variables no definidas)
source /opt/ros/humble/setup.bash
DIR=/rv/docker
SAL=$DIR/salida
mkdir -p "$SAL"
exec > >(tee "$SAL/verificacion.txt") 2>&1
FALLOS=0
ok()    { echo "  [OK] $1"; }
falla() { echo "  [FALLA] $1"; FALLOS=$((FALLOS + 1)); }

echo "== Versiones"
grep PRETTY_NAME /etc/os-release
echo "ROS_DISTRO=$ROS_DISTRO"
ign gazebo --version 2>/dev/null | head -1
python3 -c "import cv2, cv_bridge; print('OpenCV', cv2.__version__, '· cv_bridge importado')" && ok "OpenCV y cv_bridge" || falla "OpenCV o cv_bridge"

echo "== Compilación del espacio de trabajo"
cd /rv/ros2_ws && colcon build --symlink-install 2>&1 | tail -3
source /rv/ros2_ws/install/setup.bash && ok "espacio de trabajo compilado" || falla "compilación"

echo "== Simulación sin interfaz"
ros2 launch rv_gazebo simulacion.launch.py > "$SAL/simulacion.log" 2>&1 &
LANZ=$!
sleep 15
ros2 topic list | sort
for t in /camera/image_raw /cmd_vel /odom; do
    ros2 topic list | grep -qx "$t" && ok "tópico $t" || falla "falta el tópico $t"
done

echo "== Frecuencia de la cámara del vehículo (8 s)"
HZ=$(timeout 8 ros2 topic hz /camera/image_raw 2>&1 | awk '/average rate/{r=$3} END{print r}')
echo "  frecuencia media: ${HZ:-0} Hz"
awk -v h="${HZ:-0}" 'BEGIN{exit !(h >= 10)}' && ok "cámara a ${HZ} Hz (≥ 10 Hz)" || falla "cámara por debajo de 10 Hz"

echo "== Captura de un cuadro de la cámara"
python3 $DIR/captura.py "$SAL/camara_vehiculo.png" 15 && ok "cuadro guardado en docker/salida/camara_vehiculo.png" || falla "no llegó un cuadro válido"

echo "== Movimiento con /cmd_vel (0,2 m/s durante 3 s)"
X0=$(timeout 5 ros2 topic echo --once /odom --field pose.pose.position.x 2>/dev/null | head -1)
python3 $DIR/mover.py 0.2 0 3
sleep 1
X1=$(timeout 5 ros2 topic echo --once /odom --field pose.pose.position.x 2>/dev/null | head -1)
echo "  x de /odom: ${X0:-?} → ${X1:-?} m"
awk -v a="${X0:-0}" -v b="${X1:-0}" 'BEGIN{exit !(b - a > 0.3)}' && ok "el vehículo avanzó" || falla "el vehículo no avanzó lo esperado (unos 0,6 m)"

echo "== Nodo de ejemplo rv_perception/visor_camara (5 s)"
timeout 5 ros2 run rv_perception visor_camara > "$SAL/visor_camara.log" 2>&1
grep -q "brillo medio" "$SAL/visor_camara.log" && ok "el nodo de ejemplo recibe la cámara" || falla "el nodo de ejemplo no recibió imágenes (ver docker/salida/visor_camara.log)"

kill -INT $LANZ 2>/dev/null; sleep 3; pkill -f "ign gazebo" 2>/dev/null; pkill -f parameter_bridge 2>/dev/null
wait $LANZ 2>/dev/null
if [ $FALLOS -eq 0 ]; then echo "RESULTADO: entorno verificado"; else echo "RESULTADO: $FALLOS comprobaciones fallaron (ver docker/salida/)"; fi
exit $FALLOS
