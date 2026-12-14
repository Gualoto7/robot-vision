"""Nodo de EJEMPLO: recibe la cámara del vehículo, la convierte a OpenCV con cv_bridge y publica una imagen de depuración.

No resuelve nada del proyecto: muestra el patrón que su nodo de percepción puede seguir
(suscripción → cv_bridge → OpenCV → publicación de resultados), con los parámetros fuera del código.

Uso:  ros2 run rv_perception visor_camara
      ros2 run rv_perception visor_camara --ros-args --params-file \
          $(ros2 pkg prefix rv_perception)/share/rv_perception/config/visor_camara.yaml
Ver la salida:  ros2 run rqt_image_view rqt_image_view /percepcion/depuracion   (requiere ./ejecutar.sh --gui)
"""
import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image


class VisorCamara(Node):
    def __init__(self):
        super().__init__("visor_camara")
        # Parámetros: configurables sin tocar el código (archivo config/visor_camara.yaml o --ros-args -p)
        self.declare_parameter("topico_camara", "/camera/image_raw")
        self.declare_parameter("topico_depuracion", "/percepcion/depuracion")
        self.declare_parameter("periodo_informe", 1.0)      # s entre mensajes en la consola

        self.puente = CvBridge()
        self.cuadros = 0
        self.ultimo_brillo = None
        entrada = self.get_parameter("topico_camara").value
        self.pub = self.create_publisher(Image, self.get_parameter("topico_depuracion").value, 10)
        self.create_subscription(Image, entrada, self.al_recibir, 10)
        self.create_timer(self.get_parameter("periodo_informe").value, self.informar)
        self.get_logger().info(f"Escuchando {entrada}")

    def al_recibir(self, msg):
        bgr = self.puente.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        gris = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        self.cuadros += 1
        self.ultimo_brillo = float(gris.mean())
        # Aquí iría el procesamiento de su equipo (preprocesamiento, segmentación, regiones de interés, ...).
        salida = self.puente.cv2_to_imgmsg(gris, encoding="mono8")
        salida.header = msg.header
        self.pub.publish(salida)

    def informar(self):
        if self.ultimo_brillo is None:
            self.get_logger().warn("Aún no llegan imágenes: ¿está corriendo la simulación?")
        else:
            self.get_logger().info(f"{self.cuadros} cuadros recibidos · brillo medio {self.ultimo_brillo:.1f}")


def main():
    rclpy.init()
    nodo = VisorCamara()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
